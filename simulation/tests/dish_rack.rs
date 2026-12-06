//! Integration tests for picking a real 3D-scanned ceramic plate out of the
//! real RoboCasa wire dish rack (`DishRack037`) and placing it flat on the
//! wooden kitchen counter beside the rack.
//!
//! Requires `.objects/` to be populated via `scripts/setup-objects.sh`.

use morpheus_simulation::objects::{
    DISH_RACK_DURATION, DishRackConfig, DishRackSequence, dish_rack_available, dish_rack_hand,
};

const CURRENT_LIMIT: u16 = 850;

#[test]
fn plate_stands_stably_upright_in_wire_dish_rack() {
    if !dish_rack_available() {
        eprintln!("skipping dish-rack test: run scripts/setup-objects.sh first");
        return;
    }

    let mut hand = dish_rack_hand(DishRackConfig::default());
    let steps = (1.5 / hand.timestep()).round() as usize;
    for _ in 0..steps {
        hand.step();
    }

    let pos = hand.object_position().unwrap();
    let tilt = hand.object_tilt_deg().unwrap();
    assert!(
        (tilt - 90.0).abs() < 10.0,
        "plate fell over inside the wire dish rack (tilt {tilt:.1}°)"
    );
    assert!(
        pos[2] > 0.13 && pos[0].abs() < 0.03,
        "plate slipped out of its wire slot (pos {pos:?})"
    );
}

#[test]
fn plate_picks_from_dish_rack_and_places_flat_on_counter() {
    if !dish_rack_available() {
        eprintln!("skipping dish-rack test: run scripts/setup-objects.sh first");
        return;
    }

    let mut hand = dish_rack_hand(DishRackConfig::default());
    let sequence = DishRackSequence::from_hand(&hand);
    let dt = hand.timestep();

    let start_pos = hand.object_position().unwrap();
    let mut peak_z = start_pos[2];

    let total_steps = (DISH_RACK_DURATION / dt).round() as usize;
    for step in 0..total_steps {
        sequence.step(&mut hand, step, CURRENT_LIMIT);
        let z = hand.object_position().unwrap()[2];
        if z > peak_z {
            peak_z = z;
        }
    }

    let end_pos = hand.object_position().unwrap();
    let end_tilt = hand.object_tilt_deg().unwrap();
    let lift_clear = peak_z - start_pos[2];

    assert!(
        lift_clear > 0.10,
        "plate did not lift cleanly out of the dish rack (lift {lift_clear:.3} m)"
    );
    assert!(
        end_pos[0] > 0.30,
        "plate was not carried clear of the dish rack onto the counter (end x {:.3} m)",
        end_pos[0]
    );
    assert!(
        end_pos[2] < 0.02,
        "plate did not settle flat onto the counter (end z {:.3} m)",
        end_pos[2]
    );
    assert!(
        end_tilt < 5.0,
        "plate did not land flat right-side up (end tilt {end_tilt:.1}°)"
    );
}
