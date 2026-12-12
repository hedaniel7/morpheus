//! 30-episode randomized generalization benchmark across 5 real 3D-scanned
//! household objects (random XY pose, random 360-deg yaw, random mass/friction).
//!
//! Compares three strategies head-to-head on the exact same seeded worlds:
//! 1. Gentle baseline (open-loop limit 400, side grasp)
//! 2. Wake-Sleep learned shape profiles (`profiles/learned_profiles.json`)
//! 3. Wake-Sleep geometry + gentle Test-Heft Slip Reflex (starts 420 on side grasps)
//!
//! ```sh
//! cargo run --release --example benchmark
//! ```

use std::path::Path;

use morpheus_simulation::depth::estimate_object;
use morpheus_simulation::objects::{KitchenConfig, ScannedObject, kitchen_hand};
use morpheus_simulation::wake_sleep::{ProfileStore, SkillParams, run_attempt};

const PROFILES_PATH: &str = "profiles/learned_profiles.json";
const TRIALS_PER_OBJECT: usize = 6;

struct Rng(u64);

impl Rng {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        let u = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
        lo + (hi - lo) * u
    }
}

#[derive(Clone, Copy)]
struct Trial {
    name: &'static str,
    cfg: KitchenConfig,
}

#[derive(Default)]
struct Stats {
    passes: usize,
    total: usize,
    sum_limit: usize,
    sum_reflex: usize,
}

fn eval_one(cfg: KitchenConfig, params_fn: impl FnOnce(Option<SkillParams>) -> SkillParams, store: &ProfileStore) -> (bool, u16, usize, f64) {
    let mut hand = kitchen_hand(cfg);
    for _ in 0..100 {
        hand.step();
    }
    let Some(est) = estimate_object(&mut hand, "kitchen") else {
        return (false, 0, 0, 0.0);
    };
    let matched = store.match_shape(est, 0.70).map(|(p, _)| p.params);
    let params = params_fn(matched);
    let r = run_attempt(&mut hand, est, params, None).report;
    let ok = r.eval_true_lift_m > 0.06 && !r.slipped;
    (ok, r.final_current_limit, r.reflex_triggers, r.eval_true_lift_m * 100.0)
}

fn main() {
    let store = ProfileStore::load(Path::new(PROFILES_PATH));
    assert!(
        store.profiles.len() >= 4,
        "expected learned profiles in {PROFILES_PATH}"
    );

    struct ObjectSpec {
        name: &'static str,
        object: ScannedObject,
        mass_range: (f64, f64),
        friction_range: (f64, f64),
    }

    let specs = [
        ObjectSpec { name: "A MugWhiteYellow", object: ScannedObject::MugWhiteYellow, mass_range: (0.35, 1.15), friction_range: (0.24, 0.75) },
        ObjectSpec { name: "B CoffeeJar", object: ScannedObject::CoffeeJar, mass_range: (0.30, 0.95), friction_range: (0.25, 0.75) },
        ObjectSpec { name: "C Cup", object: ScannedObject::Cup, mass_range: (0.15, 0.38), friction_range: (0.30, 0.75) },
        ObjectSpec { name: "D Ramekin", object: ScannedObject::Ramekin, mass_range: (0.14, 0.28), friction_range: (0.35, 0.75) },
        ObjectSpec { name: "E MugPorcelain*", object: ScannedObject::MugPorcelain, mass_range: (0.35, 0.85), friction_range: (0.28, 0.75) },
    ];

    let mut rng = Rng(2026_1212_0135);
    let mut trials = Vec::new();
    for spec in &specs {
        for _ in 0..TRIALS_PER_OBJECT {
            let mut cfg = KitchenConfig::for_object(spec.object);
            cfg.mass = rng.uniform(spec.mass_range.0, spec.mass_range.1);
            cfg.friction = rng.uniform(spec.friction_range.0, spec.friction_range.1);
            cfg.offset_xy = [rng.uniform(-0.035, 0.035), rng.uniform(-0.035, 0.035)];
            cfg.yaw_rad = Some(rng.uniform(0.0, std::f64::consts::TAU));
            cfg.with_tray = false;
            trials.push(Trial { name: spec.name, cfg });
        }
    }

    println!("Running {} randomized trials (random XY +-3.5 cm, 360 deg yaw, random mass/friction)...", trials.len());
    println!(
        "{:<18} {:>6} {:>6} {:>5} {:>5} {:>5} | {:<10} {:<10} {:<14}",
        "object", "dx_mm", "dy_mm", "yaw", "kg", "mu", "baseline", "memory", "mem+reflex"
    );
    println!("{}", "-".repeat(96));

    let mut s_base = [Stats::default(), Stats::default(), Stats::default(), Stats::default(), Stats::default()];
    let mut s_mem = [Stats::default(), Stats::default(), Stats::default(), Stats::default(), Stats::default()];
    let mut s_ref = [Stats::default(), Stats::default(), Stats::default(), Stats::default(), Stats::default()];

    for (idx, t) in trials.iter().enumerate() {
        let obj_idx = idx / TRIALS_PER_OBJECT;

        let (ok_b, lim_b, _, lift_b) = eval_one(t.cfg, |_| SkillParams::baseline(), &store);
        let (ok_m, lim_m, _, lift_m) = eval_one(t.cfg, |m| m.unwrap_or_else(SkillParams::baseline), &store);
        let (ok_r, lim_r, trig_r, lift_r) = eval_one(
            t.cfg,
            |m| {
                let mut p = m.unwrap_or_else(SkillParams::baseline);
                // On side grasps, start gentle and let the Test-Heft Reflex boost only if needed.
                if p.wrist_pitch_deg <= 20.0 && p.palm_tilt_deg <= 5.0 {
                    p.current_limit = 420;
                    p.slip_reflex = true;
                }
                p
            },
            &store,
        );

        for (st, ok, lim, tr) in [
            (&mut s_base[obj_idx], ok_b, lim_b, 0),
            (&mut s_mem[obj_idx], ok_m, lim_m, 0),
            (&mut s_ref[obj_idx], ok_r, lim_r, trig_r),
        ] {
            st.total += 1;
            st.passes += usize::from(ok);
            st.sum_limit += usize::from(lim);
            st.sum_reflex += tr;
        }

        println!(
            "{:<18} {:>+6.1} {:>+6.1} {:>4.0}d {:>5.2} {:>5.2} | {:<4} {:>4.1}c {:<4} {:>4.1}c {:<4} {:>4.1}c ({})",
            t.name,
            t.cfg.offset_xy[0] * 1000.0,
            t.cfg.offset_xy[1] * 1000.0,
            t.cfg.yaw_rad.unwrap().to_degrees(),
            t.cfg.mass,
            t.cfg.friction,
            if ok_b { "PASS" } else { "FAIL" },
            lift_b,
            if ok_m { "PASS" } else { "FAIL" },
            lift_m,
            if ok_r { "PASS" } else { "FAIL" },
            lift_r,
            lim_r
        );
    }

    println!("\n=== SUMMARY (30 randomized trials, * = unseen held-out object) ===");
    println!("{:<18} {:>12} {:>14} {:>22}", "object", "baseline", "memory", "mem+reflex (avg lim)");
    let mut tot = [(0usize, 0usize, 0usize); 3];
    for i in 0..5 {
        let name = specs[i].name;
        let b = &s_base[i];
        let m = &s_mem[i];
        let r = &s_ref[i];
        println!(
            "{:<18} {:>5}/{} ({:>3}%) {:>6}/{} ({:>3}%) {:>6}/{} ({:>3}%, avg {:>3})",
            name,
            b.passes, b.total, 100 * b.passes / b.total,
            m.passes, m.total, 100 * m.passes / m.total,
            r.passes, r.total, 100 * r.passes / r.total,
            r.sum_limit / r.total
        );
        tot[0].0 += b.passes; tot[0].1 += b.total; tot[0].2 += b.sum_limit;
        tot[1].0 += m.passes; tot[1].1 += m.total; tot[1].2 += m.sum_limit;
        tot[2].0 += r.passes; tot[2].1 += r.total; tot[2].2 += r.sum_limit;
    }
    println!("{}", "-".repeat(72));
    println!(
        "{:<18} {:>5}/{} ({:>3}%) {:>6}/{} ({:>3}%) {:>6}/{} ({:>3}%, avg {:>3})",
        "TOTAL",
        tot[0].0, tot[0].1, 100 * tot[0].0 / tot[0].1,
        tot[1].0, tot[1].1, 100 * tot[1].0 / tot[1].1,
        tot[2].0, tot[2].1, 100 * tot[2].0 / tot[2].1,
        tot[2].2 / tot[2].1
    );
}
