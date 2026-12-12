//! Integration tests for the Generaloid-style Wake-Sleep module:
//! safety clamping, non-forgetting profile memory, and end-to-end replay
//! (including zero-shot transfer to a held-out unseen scanned mug).

use std::path::PathBuf;

use morpheus_simulation::depth::{DepthEstimate, estimate_object};
use morpheus_simulation::objects::{KitchenConfig, ScannedObject, kitchen_hand};
use morpheus_simulation::wake_sleep::{
    HEIGHT_FRAC_RANGE, LIMIT_RANGE, LearnedProfile, PALM_TILT_RANGE, ProfileStore,
    RADIAL_OFFSET_RANGE, ShapeSignature, SkillParams, THUMB_DELAY_RANGE, WRIST_PITCH_RANGE,
    run_attempt,
};

#[test]
fn skill_params_enforce_hard_safety_bounds() {
    let wild = SkillParams {
        current_limit: 9999,
        height_frac: 5.0,
        radial_offset_m: -1.0,
        thumb_delay_s: 3.0,
        palm_tilt_deg: 180.0,
        wrist_pitch_deg: 180.0,
        slip_reflex: false,
    }
    .clamped();
    assert_eq!(wild.current_limit, LIMIT_RANGE.1);
    assert_eq!(wild.height_frac, HEIGHT_FRAC_RANGE.1);
    assert_eq!(wild.radial_offset_m, RADIAL_OFFSET_RANGE.0);
    assert_eq!(wild.thumb_delay_s, THUMB_DELAY_RANGE.1);
    assert_eq!(wild.palm_tilt_deg, PALM_TILT_RANGE.1);
    assert_eq!(wild.wrist_pitch_deg, WRIST_PITCH_RANGE.1);

    let low = SkillParams {
        current_limit: 0,
        height_frac: -2.0,
        radial_offset_m: 1.0,
        thumb_delay_s: -1.0,
        palm_tilt_deg: -90.0,
        wrist_pitch_deg: -45.0,
        slip_reflex: false,
    }
    .clamped();
    assert_eq!(low.current_limit, LIMIT_RANGE.0);
    assert_eq!(low.height_frac, HEIGHT_FRAC_RANGE.0);
    assert_eq!(low.radial_offset_m, RADIAL_OFFSET_RANGE.1);
    assert_eq!(low.thumb_delay_s, THUMB_DELAY_RANGE.0);
    assert_eq!(low.palm_tilt_deg, PALM_TILT_RANGE.0);
    assert_eq!(low.wrist_pitch_deg, WRIST_PITCH_RANGE.0);
}

#[test]
fn profile_store_preserves_old_profiles_and_matches_shapes() {
    let mut store = ProfileStore::default();
    let mug = LearnedProfile {
        name: "heavy_mug".into(),
        shape: ShapeSignature {
            radius_mm: 55.0,
            height_mm: 104.0,
        },
        params: SkillParams {
            current_limit: 850,
            ..SkillParams::baseline()
        },
        attempts: 2,
        lesson: "firm grip".into(),
    };
    let cup = LearnedProfile {
        name: "short_cup".into(),
        shape: ShapeSignature {
            radius_mm: 42.5,
            height_mm: 71.6,
        },
        params: SkillParams {
            current_limit: 800,
            palm_tilt_deg: 15.0,
            ..SkillParams::baseline()
        },
        attempts: 3,
        lesson: "tilt 15 deg".into(),
    };

    store.upsert(mug.clone());
    store.upsert(cup.clone());
    assert_eq!(store.profiles.len(), 2);

    // Round-trip through disk to verify the plain JSON serializer/parser.
    let tmp = std::env::temp_dir().join("morpheus_test_profiles.json");
    store.save(&tmp);
    let loaded = ProfileStore::load(&tmp);
    let _ = std::fs::remove_file(&tmp);

    assert_eq!(loaded.profiles.len(), 2);
    assert_eq!(loaded.profiles[0].name, "heavy_mug");
    assert_eq!(loaded.profiles[1].name, "short_cup");

    // Unseen porcelain mug shape should match heavy_mug, not short_cup.
    let unseen_mug = DepthEstimate {
        center: [0.15, 0.0, 0.057],
        radius: 0.047,
        height: 0.114,
        points: 500,
    };
    let (matched, dist) = loaded
        .match_shape(unseen_mug, 0.70)
        .expect("unseen mug should match heavy_mug");
    assert_eq!(matched.name, "heavy_mug");
    assert!(dist < 0.70);

    // A very short ramekin should not match either profile.
    let ramekin = DepthEstimate {
        center: [0.15, 0.0, 0.022],
        radius: 0.038,
        height: 0.043,
        points: 170,
    };
    assert!(loaded.match_shape(ramekin, 0.70).is_none());
}

#[test]
fn learned_profiles_succeed_without_forgetting_and_transfer_zero_shot() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let profiles_path = manifest_dir.join("../profiles/learned_profiles.json");
    let store = ProfileStore::load(&profiles_path);
    assert!(
        store.profiles.len() >= 3,
        "expected learned profiles at {}",
        profiles_path.display()
    );

    // Four learned objects (non-forgetting) + one held-out unseen mug (zero-shot).
    let cases = [
        ("A", ScannedObject::MugWhiteYellow, 1.15, 0.22, "heavy_mug"),
        ("B", ScannedObject::CoffeeJar, 0.85, 0.25, "tall_jar"),
        ("C", ScannedObject::Cup, 0.24, 0.35, "short_cup"),
        ("D", ScannedObject::Ramekin, 0.18, 0.48, "low_ramekin"),
        ("E", ScannedObject::MugPorcelain, 0.65, 0.35, "heavy_mug"),
    ];

    for (id, object, mass, friction, expected_profile) in cases {
        let mut cfg = KitchenConfig::for_object(object);
        cfg.mass = mass;
        cfg.friction = friction;
        cfg.with_tray = false;

        let mut hand = kitchen_hand(cfg);
        for _ in 0..100 {
            hand.step();
        }
        let est = estimate_object(&mut hand, "kitchen")
            .unwrap_or_else(|| panic!("depth camera missed object {id}"));
        let (profile, _dist) = store
            .match_shape(est, 0.70)
            .unwrap_or_else(|| panic!("object {id} failed to match any learned profile"));
        assert_eq!(
            profile.name, expected_profile,
            "object {id} matched wrong profile"
        );

        let rec = run_attempt(&mut hand, est, profile.params, None);
        let r = rec.report;
        assert!(
            r.sensory_success() && r.eval_true_lift_m > 0.08,
            "object {id} ({}) failed replay: slipped={} depth_lift={:.1}cm true_lift={:.1}cm",
            profile.name,
            r.slipped,
            r.depth_lift_m * 100.0,
            r.eval_true_lift_m * 100.0
        );
    }
}

#[test]
fn slip_reflex_catches_heavy_mug_and_stays_gentle_on_light_mug() {
    let base_params = SkillParams {
        current_limit: 400,
        height_frac: 0.48,
        radial_offset_m: 0.012,
        thumb_delay_s: 0.30,
        palm_tilt_deg: 0.0,
        wrist_pitch_deg: 0.0,
        slip_reflex: false,
    };

    // 1. Heavy slippery mug: open-loop gentle 400 drops it.
    let mut cfg = KitchenConfig::for_object(ScannedObject::MugPorcelain);
    cfg.mass = 0.65;
    cfg.friction = 0.35;
    cfg.with_tray = false;

    let mut open_hand = kitchen_hand(cfg);
    for _ in 0..100 {
        open_hand.step();
    }
    let est = estimate_object(&mut open_hand, "kitchen").unwrap();
    let open = run_attempt(&mut open_hand, est, base_params, None).report;
    assert!(
        !open.sensory_success() && open.eval_true_lift_m < 0.02,
        "expected gentle open-loop to drop heavy mug, got lift={:.1}cm",
        open.eval_true_lift_m * 100.0
    );

    // 2. Same gentle 400 with Test-Heft Reflex catches it live on Attempt 1.
    let mut reflex_hand = kitchen_hand(cfg);
    for _ in 0..100 {
        reflex_hand.step();
    }
    let est2 = estimate_object(&mut reflex_hand, "kitchen").unwrap();
    let reflex_params = SkillParams {
        slip_reflex: true,
        ..base_params
    };
    let caught = run_attempt(&mut reflex_hand, est2, reflex_params, None).report;
    assert_eq!(caught.reflex_triggers, 1, "reflex should fire once");
    assert_eq!(caught.final_current_limit, 850);
    assert!(
        caught.sensory_success() && caught.eval_true_lift_m > 0.08,
        "reflex failed to catch heavy mug: depth={:.1}cm true={:.1}cm",
        caught.depth_lift_m * 100.0,
        caught.eval_true_lift_m * 100.0
    );

    // 3. Grippy sculpted jar: exact same reflex stays gentle at 400 (0 triggers).
    let mut jar_cfg = KitchenConfig::for_object(ScannedObject::CoffeeJar);
    jar_cfg.mass = 0.42;
    jar_cfg.friction = 0.65;
    jar_cfg.with_tray = false;
    let mut light_hand = kitchen_hand(jar_cfg);
    for _ in 0..100 {
        light_hand.step();
    }
    let est3 = estimate_object(&mut light_hand, "kitchen").unwrap();
    let jar_reflex = SkillParams {
        slip_reflex: true,
        ..SkillParams::baseline()
    };
    let light = run_attempt(&mut light_hand, est3, jar_reflex, None).report;
    assert_eq!(light.reflex_triggers, 0, "grippy jar should not trigger boost");
    assert_eq!(light.final_current_limit, 400);
    assert!(
        light.sensory_success() && light.eval_true_lift_m > 0.10,
        "gentle reflex failed on grippy jar: true={:.1}cm",
        light.eval_true_lift_m * 100.0
    );
}
