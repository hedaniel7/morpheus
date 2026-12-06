//! The control code against the simulation: contact and grip from servo
//! current alone.

use morpheus_control::Hand as _;
use morpheus_control::signals::{Baseline, ForceModel};
use morpheus_control::skill::{self, PickParams};
use morpheus_simulation::scene::{PickObject, pick_hand_with};
use morpheus_simulation::sim_hand::SimHand;

/// Calibrates in its own simulation: in the model, empty fingers stay
/// closed after the servo opens again.
fn baseline(params: &PickParams) -> Baseline {
    let mut hand = SimHand::new(pick_hand_with(PickObject::mug()));
    skill::calibrate(&mut hand, params.current_limit, [-0.1, 0.0, 0.0])
}

#[test]
fn picks_the_mug_and_senses_contact_and_grip() {
    let params = PickParams::default();
    let force = ForceModel::default();
    let baseline = baseline(&params);
    let mut hand = SimHand::new(pick_hand_with(PickObject::mug()));
    let start = hand.object_position();

    let attempt = skill::pick(&mut hand, &params, &baseline, &force);

    // Every finger felt the mug, and only after it started closing.
    for (i, contact) in attempt.contact.iter().enumerate() {
        let t = contact.unwrap_or_else(|| panic!("finger {i} felt nothing"));
        assert!(t > params.approach_time, "finger {i} at {t} s");
    }
    // The tension the simulation knows lies within the sensed range.
    for (i, sensed) in attempt.grip_tension.into_iter().enumerate() {
        let truth = hand.sim().tension(3 + i).unwrap();
        assert!(
            (truth - sensed).abs() <= force.uncertainty(),
            "finger {i}: sensed {sensed:.1} N, true {truth:.1} N"
        );
    }
    assert!(attempt.lifted > 0.07, "lifted {:.3} m", attempt.lifted);

    skill::place(&mut hand, &params);
    let placed = hand.object_position();
    assert!(
        (placed[2] - start[2]).abs() < 0.005,
        "not upright: {placed:?}"
    );
}

#[test]
fn an_empty_close_is_not_contact() {
    let params = PickParams::default();
    let baseline = baseline(&params);
    // The same calibration close again, in a fresh simulation: nothing to feel.
    let mut hand = SimHand::new(pick_hand_with(PickObject::mug()));
    let other = skill::calibrate(&mut hand, params.current_limit, [-0.1, 0.0, 0.0]);
    for c in morpheus_control::channel::FINGERS {
        for position in (0..=65535u16).step_by(1024) {
            let current = other.current(c, position);
            assert!(
                !baseline.contact(c, position, current as i16),
                "channel {c} at {position}: {current}"
            );
        }
    }
}
