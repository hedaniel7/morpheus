//! Integration tests for single-view MuJoCo depth perception and dream-world
//! cylinder construction.
//!
//! Requires `.objects/` to be populated via `scripts/setup-objects.sh`.

use morpheus_simulation::depth::{dream_world, estimate_object};
use morpheus_simulation::objects::{
    KitchenConfig, ScannedObject, kitchen_hand, objects_available,
};
use morpheus_simulation::scene::{PickObject, pick_hand_with};

#[test]
fn depth_camera_estimates_table_mug_in_pick_scene() {
    let mut hand = pick_hand_with(PickObject::mug());
    for _ in 0..100 {
        hand.step();
    }
    let truth = hand.object_position().unwrap();
    let est = estimate_object(&mut hand, "pick").expect("pick depth camera saw mug");
    let err_xy =
        ((est.center[0] - truth[0]).powi(2) + (est.center[1] - truth[1]).powi(2)).sqrt();
    assert!(
        err_xy < 0.020,
        "pick mug XY error too large ({:.1} mm, est {:?}, truth {truth:?})",
        err_xy * 1000.0,
        est.center
    );
    assert!(
        (est.height - 0.10).abs() < 0.015,
        "pick mug height error too large (est {:.1} mm)",
        est.height * 1000.0
    );
}

#[test]
fn depth_camera_estimates_scanned_objects_without_ground_truth() {
    if !objects_available() {
        eprintln!("skipping depth test: run scripts/setup-objects.sh first");
        return;
    }

    for obj in [
        ScannedObject::CoffeeJar,
        ScannedObject::MugWhiteYellow,
        ScannedObject::MugPorcelain,
        ScannedObject::Cup,
    ] {
        let mut hand = kitchen_hand(KitchenConfig::for_object(obj));
        for _ in 0..100 {
            hand.step();
        }
        let truth = hand.object_position().unwrap();
        let est = estimate_object(&mut hand, "kitchen").expect("depth camera saw object");

        let err_xy =
            ((est.center[0] - truth[0]).powi(2) + (est.center[1] - truth[1]).powi(2)).sqrt();
        let err_h = (est.height - obj.height()).abs();
        let err_r = (est.radius - obj.body_radius()).abs();

        assert!(
            err_xy < 0.025,
            "{obj:?}: XY estimate too far off ({:.1} mm, est {:?}, truth {truth:?})",
            err_xy * 1000.0,
            est.center
        );
        assert!(
            err_h < 0.015,
            "{obj:?}: height estimate too far off (est {:.1} mm, true {:.1} mm)",
            est.height * 1000.0,
            obj.height() * 1000.0
        );
        assert!(
            err_r < 0.025,
            "{obj:?}: radius estimate too far off (est {:.1} mm, true {:.1} mm)",
            est.radius * 1000.0,
            obj.body_radius() * 1000.0
        );
    }
}

#[test]
fn dream_world_spawns_stable_coarse_cylinder_from_depth_estimate() {
    if !objects_available() {
        eprintln!("skipping depth test: run scripts/setup-objects.sh first");
        return;
    }

    let mut real = kitchen_hand(KitchenConfig::for_object(ScannedObject::MugWhiteYellow));
    for _ in 0..100 {
        real.step();
    }
    let est = estimate_object(&mut real, "kitchen").expect("depth camera saw mug");

    let mut dream = dream_world(est, 0.80, 0.30);
    for _ in 0..300 {
        dream.step();
    }
    let pos = dream.object_position().unwrap();
    let tilt = dream.object_tilt_deg().unwrap();
    assert!(tilt < 2.0, "dream cylinder tipped over (tilt {tilt:.1}°)");
    assert!(
        (pos[0] - est.center[0]).abs() < 0.005 && (pos[1] - est.center[1]).abs() < 0.005,
        "dream cylinder drifted (pos {pos:?}, est {:?})",
        est.center
    );
}
