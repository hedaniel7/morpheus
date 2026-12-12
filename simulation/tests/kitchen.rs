//! Integration tests for picking real 3D-scanned household objects onto the
//! porcelain serving tray. Requires `scripts/setup-objects.sh`.

use std::path::Path;

use morpheus_simulation::depth::segment_objects;
use morpheus_simulation::objects::{
    KITCHEN_DURATION, KitchenConfig, KitchenSequence, ScannedObject, cluttered_kitchen_hand,
    default_clutter, kitchen_hand, objects_available,
};
use morpheus_simulation::wake_sleep::{ProfileStore, pick_and_place_step};

struct KitchenOutcome {
    start: [f64; 3],
    lifted: [f64; 3],
    carried: [f64; 3],
    placed: [f64; 3],
    tilt_deg: f64,
    carry_pos: [i32; 4],
    carry_cur: [i16; 4],
}

fn run_kitchen(object: ScannedObject, limit: u16) -> KitchenOutcome {
    let config = KitchenConfig::for_object(object);
    let mut hand = kitchen_hand(config);
    let seq = KitchenSequence::from_hand(&hand, config);
    let dt = hand.timestep();
    let start = hand.object_position().unwrap();

    let mut lifted = start;
    let mut carried = start;
    let mut carry_pos = [0; 4];
    let mut carry_cur = [0; 4];

    for step in 0..(KITCHEN_DURATION / dt).round() as usize {
        seq.step(&mut hand, step, limit);
        if step == (3.1 / dt).round() as usize {
            lifted = hand.object_position().unwrap();
        } else if step == (4.3 / dt).round() as usize {
            carried = hand.object_position().unwrap();
            carry_pos = [3, 4, 5, 6].map(|c| hand.readings(c).position);
            carry_cur = [3, 4, 5, 6].map(|c| hand.readings(c).current);
        }
    }

    KitchenOutcome {
        start,
        lifted,
        carried,
        placed: hand.object_position().unwrap(),
        tilt_deg: hand.object_tilt_deg().unwrap(),
        carry_pos,
        carry_cur,
    }
}

#[test]
fn scanned_household_objects_lift_carry_and_place_on_tray() {
    if !objects_available() {
        eprintln!("skipping scanned-object tests: run scripts/setup-objects.sh first");
        return;
    }

    for object in [
        ScannedObject::CoffeeJar,
        ScannedObject::MugWhiteYellow,
        ScannedObject::MugPorcelain,
        ScannedObject::Cup,
    ] {
        let out = run_kitchen(object, 750);
        eprintln!(
            "{:?}: lift={:.1}cm carry_dy={:.1}cm placed_z={:.1}mm tilt={:.1}deg pos={:?} cur={:?}",
            object,
            (out.lifted[2] - out.start[2]) * 100.0,
            (out.carried[1] - out.start[1]) * 100.0,
            out.placed[2] * 1000.0,
            out.tilt_deg,
            out.carry_pos,
            out.carry_cur,
        );
        assert!(
            out.lifted[2] - out.start[2] > 0.08,
            "{object:?} did not lift: start={:?} lifted={:?}",
            out.start,
            out.lifted
        );
        assert!(
            out.carried[1] - out.start[1] > 0.14 && out.carried[2] - out.start[2] > 0.08,
            "{object:?} dropped during carry: carried={:?}",
            out.carried
        );
        assert!(
            out.placed[1] > 0.15 && out.tilt_deg < 15.0,
            "{object:?} tipped or missed tray: placed={:?} tilt={:.1} deg",
            out.placed,
            out.tilt_deg
        );
    }
}

#[test]
fn cluttered_counter_segments_and_tidies_all_three_objects_onto_tray() {
    if !objects_available() {
        eprintln!("skipping cluttered-counter test: run scripts/setup-objects.sh first");
        return;
    }

    let items = default_clutter();
    let mut hand = cluttered_kitchen_hand(&items);
    for _ in 0..100 {
        hand.step();
    }

    // Pure depth segmentation (zero ground truth) must find all 3 counter objects.
    let detected = segment_objects(&mut hand, "kitchen");
    assert_eq!(
        detected.len(),
        3,
        "expected depth camera to segment 3 distinct objects, got {}",
        detected.len()
    );

    let profiles_path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("profiles/learned_profiles.json");
    let store = ProfileStore::load(&profiles_path);
    let tray_slots = [[0.295, 0.255], [0.160, 0.250], [0.090, 0.172]];

    for (idx, &est) in detected.iter().enumerate() {
        let (profile, _) = store
            .match_shape(est, 0.40)
            .expect("each segmented counter object should match a learned profile");
        let mut params = profile.params;
        params.current_limit = params.current_limit.max(750);
        pick_and_place_step(&mut hand, est, params, tray_slots[idx], 0.014, |_, _| {});
    }

    for (i, item) in items.iter().enumerate() {
        let name = format!("object_{i}");
        let pos = hand.body_position(&name).unwrap();
        let tilt = hand.body_tilt_deg(&name).unwrap();
        assert!(
            pos[1] > 0.16 && pos[1] < 0.34 && pos[0] > 0.02 && pos[0] < 0.34 && tilt < 20.0,
            "{:?} ({name}) was not tidied upright onto the tray: pos={pos:?} tilt={tilt:.1} deg",
            item.object
        );
    }
}
