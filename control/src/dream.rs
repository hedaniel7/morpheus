//! Learning between attempts: understand what went wrong, then practise in
//! imagined worlds until a grasp works in all of them.
//!
//! - [`understand`]: replays the real attempt in imagined worlds with
//!   different masses and frictions and keeps those whose servo readings
//!   look most like the real ones. One failed grasp cannot tell "heavy" from
//!   "slippery", so several explanations survive.
//! - [`dream`]: tries variations of the grasp in all surviving worlds and
//!   keeps those that lift highest on average (cross-entropy method).
//!
//! The imagined worlds come from a function the caller passes in, so this
//! module does not depend on the simulation.

use crate::signals::{Baseline, ForceModel};
use crate::skill::{self, Attempt, PickParams};
use crate::{Hand, channel};

/// One explanation of the object: what it might weigh and how slippery it
/// might be.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hypothesis {
    /// Mass, in kg.
    pub mass: f64,
    /// Sliding friction coefficient.
    pub friction: f64,
}

/// What an attempt felt like, in a few numbers: where each finger ended up
/// and how far the object came up.
fn summary(attempt: &Attempt) -> [f64; 5] {
    let last = attempt.samples.last().expect("an attempt has samples");
    let fingers = channel::FINGERS.map(|c| f64::from(last.positions[c]) / 65535.0);
    // The lift in cm weighs about as much as a finger's position.
    let lifted = attempt.lifted * 10.0;
    [fingers[0], fingers[1], fingers[2], fingers[3], lifted]
}

fn distance(a: &[f64; 5], b: &[f64; 5]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// Replays `real` with the same parameters in an imagined world per
/// candidate and returns the `keep` candidates that explain it best, best
/// first.
pub fn understand<H: Hand>(
    imagine: &(dyn Fn(Hypothesis) -> H + Sync),
    real: &Attempt,
    params: &PickParams,
    baseline: &Baseline,
    candidates: &[Hypothesis],
    keep: usize,
) -> Vec<Hypothesis> {
    let target = summary(real);
    let mut scored: Vec<(f64, Hypothesis)> = in_parallel(candidates, |&hypothesis| {
        let replay = skill::pick(
            &mut imagine(hypothesis),
            params,
            baseline,
            &ForceModel::default(),
        );
        (distance(&summary(&replay), &target), hypothesis)
    });
    scored.sort_by(|a, b| a.0.total_cmp(&b.0));
    scored.into_iter().take(keep).map(|(_, h)| h).collect()
}

/// The grasp settings the dream varies, and how far each may go. Height and
/// reach are shifts of the wrist from where the starting grasp puts it.
const KNOBS: [Knob; 4] = [
    Knob {
        name: "current limit",
        low: 300.0,
        high: 1000.0,
    },
    Knob {
        name: "higher by (m)",
        low: -0.02,
        high: 0.03,
    },
    Knob {
        name: "closer by (m)",
        low: -0.01,
        high: 0.02,
    },
    Knob {
        name: "thumb delay (s)",
        low: 0.0,
        high: 0.6,
    },
];

struct Knob {
    name: &'static str,
    low: f64,
    high: f64,
}

fn knobs_from(params: &PickParams) -> [f64; 4] {
    [
        f64::from(params.current_limit),
        0.0,
        0.0,
        params.thumb_delay,
    ]
}

fn params_from(start: &PickParams, knobs: [f64; 4]) -> PickParams {
    let mut params = *start;
    params.current_limit = knobs[0].round() as u16;
    params.grasp_offset[2] += knobs[1];
    params.grasp_offset[0] += knobs[2];
    params.thumb_delay = knobs[3];
    params
}

/// How one dream round went.
#[derive(Debug, Clone)]
pub struct Round {
    /// The best grasp so far.
    pub params: PickParams,
    /// How high it lifts the object, averaged over the imagined worlds, in m.
    pub average_lift: f64,
    /// Every grasp this round tried, for replaying or filming the dream.
    pub tried: Vec<PickParams>,
}

/// Practises in the imagined worlds of `hypotheses`, starting around
/// `start`, and returns one [`Round`] per round, the last being the best.
///
/// Each round tries [`DREAMS_PER_ROUND`] grasps around the current best
/// guess, keeps the [`KEEP`] best and narrows the search around them. A
/// grasp is scored by its average lift over all worlds. (Its worst world
/// would be more cautious, but some explanations are mugs no grasp can
/// lift, and then every grasp scores zero and the dream learns nothing.)
pub fn dream<H: Hand>(
    imagine: &(dyn Fn(Hypothesis) -> H + Sync),
    hypotheses: &[Hypothesis],
    start: &PickParams,
    baseline: &Baseline,
    rounds: usize,
    seed: u64,
) -> Vec<Round> {
    let mut random = Random(seed);
    let mut mean = knobs_from(start);
    let mut spread = KNOBS.map(|k| (k.high - k.low) / 4.0);
    let mut history = Vec::new();
    let mut best = Round {
        params: *start,
        average_lift: f64::NEG_INFINITY,
        tried: Vec::new(),
    };

    for _ in 0..rounds {
        let tries: Vec<[f64; 4]> = (0..DREAMS_PER_ROUND)
            .map(|_| {
                std::array::from_fn(|i| {
                    (mean[i] + spread[i] * random.normal()).clamp(KNOBS[i].low, KNOBS[i].high)
                })
            })
            .collect();
        let mut scored: Vec<(f64, [f64; 4])> = in_parallel(&tries, |&knobs| {
            let params = params_from(start, knobs);
            let total: f64 = hypotheses
                .iter()
                .map(|&h| {
                    skill::pick(&mut imagine(h), &params, baseline, &ForceModel::default()).lifted
                })
                .sum();
            (total / hypotheses.len() as f64, knobs)
        });
        scored.sort_by(|a, b| b.0.total_cmp(&a.0));

        let elite = &scored[..KEEP];
        for i in 0..4 {
            let values: Vec<f64> = elite.iter().map(|(_, k)| k[i]).collect();
            mean[i] = values.iter().sum::<f64>() / KEEP as f64;
            let variance = values.iter().map(|v| (v - mean[i]).powi(2)).sum::<f64>() / KEEP as f64;
            // Keep a little spread, so the search does not freeze too early.
            spread[i] = variance.sqrt().max((KNOBS[i].high - KNOBS[i].low) / 40.0);
        }
        if elite[0].0 > best.average_lift {
            best.params = params_from(start, elite[0].1);
            best.average_lift = elite[0].0;
        }
        best.tried = tries.iter().map(|&knobs| params_from(start, knobs)).collect();
        history.push(best.clone());
    }
    history
}

/// Grasps tried per dream round.
pub const DREAMS_PER_ROUND: usize = 16;

/// Best grasps a round keeps to aim the next one.
pub const KEEP: usize = 4;

/// The dreamed settings in words, e.g. for printing.
pub fn describe(params: &PickParams) -> String {
    let start = PickParams::default();
    let knobs = [
        f64::from(params.current_limit),
        params.grasp_offset[2] - start.grasp_offset[2],
        params.grasp_offset[0] - start.grasp_offset[0],
        params.thumb_delay,
    ];
    KNOBS
        .iter()
        .zip(knobs)
        .map(|(k, v)| format!("{} {v:.3}", k.name))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Runs `work` on every item, spread over the CPU cores.
fn in_parallel<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    let chunk = items.len().div_ceil(threads).max(1);
    std::thread::scope(|scope| {
        let handles: Vec<_> = items
            .chunks(chunk)
            .map(|part| scope.spawn(|| part.iter().map(&work).collect::<Vec<_>>()))
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().expect("a dream thread panicked"))
            .collect()
    })
}

/// A small random number generator (xorshift), so the dream needs no extra
/// library and is repeatable from its seed.
struct Random(u64);

impl Random {
    fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    /// A standard normal sample (Box-Muller).
    fn normal(&mut self) -> f64 {
        let u = self.uniform().max(1e-12);
        let v = self.uniform();
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}
