//! Picking up an object, sensed through the servos alone.
//!
//! The skill is a script with explicit parameters ([`PickParams`]). Every
//! reading is logged ([`Attempt`]), so that a later step can compare attempts
//! and tune the parameters.

use crate::signals::{Baseline, ForceModel, SLIP_DISTANCE, STALL_TICKS};
use crate::{CHANNELS, CLOSED, Hand, TICK, channel};

/// The choices the skill makes. These are what a learner would tune.
#[derive(Debug, Clone, Copy)]
pub struct PickParams {
    /// Wrist position relative to the object when grasping, in m.
    pub grasp_offset: [f64; 3],
    /// Current limit while grasping and lifting (0..1000).
    pub current_limit: u16,
    /// How far the thumb flexes toward the fingers, 0 (open) to 65535.
    pub thumb_flexion: u16,
    /// How far the thumb tip curls (its tendon), 0 (open) to 65535.
    pub thumb_tip: u16,
    /// How long after the fingers the thumb starts flexing, in s.
    pub thumb_delay: f64,
    /// Turn the thumb across the palm already while approaching, instead of
    /// at the object. Large objects need it, or the thumb swings into them.
    pub thumb_across_early: bool,
    /// Time to move the wrist to the grasp position, in s.
    pub approach_time: f64,
    /// Longest wait for contact after the fingers start closing, in s.
    pub contact_timeout: f64,
    /// Time to let the grip settle before lifting, in s.
    pub settle_time: f64,
    /// Lift height, in m.
    pub lift_height: f64,
    /// Time to lift, in s.
    pub lift_time: f64,
    /// Time to hold the object up, in s.
    pub hold_time: f64,
}

impl Default for PickParams {
    fn default() -> Self {
        Self {
            grasp_offset: [-0.105, -0.05, 0.017],
            current_limit: 700,
            // Fully: the thumb closes until it meets the object. It starts
            // after the fingers; at the same time it knocks the mug over.
            thumb_flexion: CLOSED,
            thumb_tip: 0,
            thumb_delay: 0.3,
            thumb_across_early: false,
            approach_time: 0.8,
            contact_timeout: 1.5,
            settle_time: 0.3,
            lift_height: 0.10,
            lift_time: 1.0,
            hold_time: 0.5,
        }
    }
}

/// One reading of everything the skill sees.
#[derive(Debug, Clone, Copy)]
pub struct Sample {
    /// Time since the attempt started, in s.
    pub time: f64,
    pub positions: [u16; CHANNELS],
    pub currents: [i16; CHANNELS],
    pub wrist: [f64; 3],
    pub object: [f64; 3],
}

/// What happened during one attempt.
#[derive(Debug, Clone, Default)]
pub struct Attempt {
    /// Every reading, one per [`TICK`].
    pub samples: Vec<Sample>,
    /// When each finger first felt the object, in s.
    pub contact: [Option<f64>; 4],
    /// Estimated cable tension of each finger once the grip settled, in N.
    pub grip_tension: [f64; 4],
    /// Whether a finger closed further while lifting and holding, sensed
    /// through the servos: the object slid out of the grip.
    pub slipped: bool,
    /// How far the object rose with the wrist, in m. From the object
    /// position (the camera stand-in), for checking the result only.
    pub lifted: f64,
}

impl Attempt {
    /// Number of fingers that felt the object.
    pub fn fingers_in_contact(&self) -> usize {
        self.contact.iter().filter(|c| c.is_some()).count()
    }

    /// Whether the fingers closed without feeling anything.
    pub fn missed(&self) -> bool {
        self.fingers_in_contact() == 0
    }

    /// Whether the hand holds the object, as far as the servos can tell.
    pub fn held(&self) -> bool {
        !self.missed() && !self.slipped
    }

    /// The samples as CSV, one row per tick.
    pub fn to_csv(&self) -> String {
        let mut csv = String::from("time,");
        for c in 0..CHANNELS {
            csv += &format!("pos{c},");
        }
        for c in 0..CHANNELS {
            csv += &format!("cur{c},");
        }
        csv += "wrist_x,wrist_y,wrist_z,object_x,object_y,object_z\n";
        for s in &self.samples {
            let mut row = vec![format!("{:.3}", s.time)];
            row.extend(s.positions.iter().map(|p| p.to_string()));
            row.extend(s.currents.iter().map(|c| c.to_string()));
            row.extend(s.wrist.iter().chain(&s.object).map(|v| format!("{v:.4}")));
            csv += &row.join(",");
            csv += "\n";
        }
        csv
    }
}

/// Closes and opens the empty hand to learn its idle current.
///
/// The wrist first moves by `away` from where it is, so that the fingers
/// close in free air, and returns afterwards.
pub fn calibrate(hand: &mut impl Hand, current_limit: u16, away: [f64; 3]) -> Baseline {
    let home = hand.wrist_position();
    let clear = add(home, away);
    move_wrist(hand, home, clear, 0.5);

    let mut baseline = Baseline::default();
    let mut goals = [0; CHANNELS];
    for c in channel::FINGERS {
        goals[c] = CLOSED;
    }
    hand.set_positions(goals, current_limit);
    for _ in 0..secs(1.5) {
        hand.tick();
        baseline.record(hand.positions(), hand.currents());
    }
    hand.set_positions([0; CHANNELS], current_limit);
    wait(hand, 1.0);

    move_wrist(hand, clear, home, 0.5);
    baseline
}

/// Approaches the object, grasps it, lifts it and holds it up.
pub fn pick<H: Hand>(
    hand: &mut H,
    params: &PickParams,
    baseline: &Baseline,
    force: &ForceModel,
) -> Attempt {
    let mut log = Log::default();

    // Approach with the hand open, the thumb turned across if asked.
    if params.thumb_across_early {
        let mut goals = [0; CHANNELS];
        goals[channel::THUMB_ABDUCTION] = CLOSED;
        hand.set_positions(goals, params.current_limit);
    }
    let start = hand.wrist_position();
    let grasp = add(hand.object_position(), params.grasp_offset);
    log.move_wrist(hand, start, grasp, params.approach_time);

    // Turn the thumb across and close until the fingers feel the object.
    let mut goals = [0; CHANNELS];
    goals[channel::THUMB_ABDUCTION] = CLOSED;
    for c in channel::FINGERS {
        goals[c] = CLOSED;
    }
    hand.set_positions(goals, params.current_limit);
    // The thumb flexes `thumb_delay` after the fingers start closing.
    let thumb_at = log.samples.len() + secs(params.thumb_delay);
    let flex_thumb = |hand: &mut H, goals: &mut [u16; CHANNELS]| {
        goals[channel::THUMB_FLEXION] = params.thumb_flexion;
        goals[channel::THUMB_TENDON] = params.thumb_tip;
        hand.set_positions(*goals, params.current_limit);
    };
    let mut thumb_sent = false;
    let mut contact = [None; 4];
    let closing_from = log.samples.len();
    let timeout = secs(params.contact_timeout);
    while log.samples.len() - closing_from < timeout && contact.iter().any(Option::is_none) {
        if !thumb_sent && log.samples.len() >= thumb_at {
            flex_thumb(hand, &mut goals);
            thumb_sent = true;
        }
        log.tick(hand);
        let now = log.samples.len() - 1;
        // Standing still can only be judged once there is a full window.
        let earlier = (now >= closing_from + STALL_TICKS).then(|| log.samples[now - STALL_TICKS]);
        let (positions, currents) = (hand.positions(), hand.currents());
        for (i, &c) in channel::FINGERS.iter().enumerate() {
            let blocked =
                earlier.is_some_and(|e| baseline.blocked(c, positions[c], e.positions[c]));
            let felt = baseline.pressing(c, positions[c], currents[c]) || blocked;
            if contact[i].is_none() && felt {
                contact[i] = Some(log.time);
            }
        }
    }
    if !thumb_sent {
        while log.samples.len() < thumb_at {
            log.tick(hand);
        }
        flex_thumb(hand, &mut goals);
    }
    log.wait(hand, params.settle_time);

    // How hard each finger pulls on its cable now.
    let currents = hand.currents();
    let grip_tension = channel::FINGERS.map(|c| force.tension(currents[c]));

    // Lift and hold. A finger that keeps closing means the object slips.
    let held = hand.positions();
    let object_before = hand.object_position();
    let up = add(grasp, [0.0, 0.0, params.lift_height]);
    log.move_wrist(hand, grasp, up, params.lift_time);
    log.wait(hand, params.hold_time);
    let now = hand.positions();
    let slipped = channel::FINGERS
        .iter()
        .any(|&c| now[c].saturating_sub(held[c]) > SLIP_DISTANCE);
    let lifted = hand.object_position()[2] - object_before[2];

    Attempt {
        samples: log.samples,
        contact,
        grip_tension,
        slipped,
        lifted,
    }
}

/// Puts the object down where it was lifted from, opens the hand and moves
/// the wrist up and away.
pub fn place(hand: &mut impl Hand, params: &PickParams) {
    let up = hand.wrist_position();
    let down = add(up, [0.0, 0.0, -params.lift_height]);
    move_wrist(hand, up, down, params.lift_time);
    hand.set_positions([0; CHANNELS], params.current_limit);
    wait(hand, 0.6);
    move_wrist(hand, down, add(down, [0.0, 0.0, 0.1]), 0.5);
}

/// Collects samples and keeps time.
#[derive(Default)]
struct Log {
    time: f64,
    samples: Vec<Sample>,
}

impl Log {
    fn tick(&mut self, hand: &mut impl Hand) {
        hand.tick();
        self.time += TICK;
        self.samples.push(Sample {
            time: self.time,
            positions: hand.positions(),
            currents: hand.currents(),
            wrist: hand.wrist_position(),
            object: hand.object_position(),
        });
    }

    fn wait(&mut self, hand: &mut impl Hand, seconds: f64) {
        for _ in 0..secs(seconds) {
            self.tick(hand);
        }
    }

    fn move_wrist(&mut self, hand: &mut impl Hand, from: [f64; 3], to: [f64; 3], seconds: f64) {
        let n = secs(seconds);
        for i in 1..=n {
            hand.move_wrist(smooth(from, to, i as f64 / n as f64));
            self.tick(hand);
        }
    }
}

fn wait(hand: &mut impl Hand, seconds: f64) {
    for _ in 0..secs(seconds) {
        hand.tick();
    }
}

fn move_wrist(hand: &mut impl Hand, from: [f64; 3], to: [f64; 3], seconds: f64) {
    let n = secs(seconds);
    for i in 1..=n {
        hand.move_wrist(smooth(from, to, i as f64 / n as f64));
        hand.tick();
    }
}

/// Number of ticks in `seconds`.
fn secs(seconds: f64) -> usize {
    (seconds / TICK).round() as usize
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + b[i])
}

/// Moves from `a` to `b` as `t` goes from 0 to 1, starting and stopping
/// gently.
fn smooth(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    let s = t * t * (3.0 - 2.0 * t);
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * s)
}

/// Whether the object came up with the wrist, by at least half the lift.
/// Not the full lift: the hand and the floating wrist give under load, so
/// even a held 0.2 kg mug comes up only 8.5 of 10 cm, and a heavier one less.
pub fn lifted(attempt: &Attempt, params: &PickParams) -> bool {
    attempt.lifted > 0.5 * params.lift_height
}

/// Tries the pick with a firmer grip until it no longer slips.
///
/// Each attempt starts from the same situation: `reset` gives a fresh hand
/// with the object back in place, as a person would put it back. The
/// baseline is recalibrated for every current limit, since the empty
/// fingers' current depends on it. Stops once the servos sense a hold, when
/// the fingers missed the object (a firmer grip does not help then), or once
/// the limit would pass 1000. Decides from the servos alone.
pub fn pick_firmer_until_held<H: Hand>(
    mut reset: impl FnMut() -> H,
    params: &PickParams,
    force: &ForceModel,
    step: u16,
) -> Vec<(PickParams, Attempt)> {
    let mut attempts = Vec::new();
    let mut params = *params;
    loop {
        let baseline = calibrate(&mut reset(), params.current_limit, [-0.1, 0.0, 0.0]);
        let attempt = pick(&mut reset(), &params, &baseline, force);
        let done = attempt.held() || attempt.missed() || params.current_limit + step > 1000;
        attempts.push((params, attempt));
        if done {
            return attempts;
        }
        params.current_limit += step;
    }
}
