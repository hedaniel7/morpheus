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
    // The tension the simulation knows lies within the sensed range. A finger
    // that was still being pulled sits right at its lower edge, so allow 1 N
    // for the 10 ms sampling.
    for (i, sensed) in attempt.grip_tension.into_iter().enumerate() {
        let truth = hand.sim().tension(3 + i).unwrap();
        assert!(
            (truth - sensed).abs() <= force.uncertainty() + 1.0,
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
                !baseline.pressing(c, position, current as i16),
                "channel {c} at {position}: {current}"
            );
        }
    }
}

/// The servos alone tell a slipping grip from a holding one, and the camera
/// stand-in agrees.
#[test]
fn grips_firmer_until_the_servos_stop_sensing_slip() {
    // Heavy enough to slip at a light grip. The mug's friction does not
    // matter: MuJoCo takes the larger of the two sides, the hand's 0.8.
    let mug = PickObject::Mug {
        mass: 3.0,
        friction: 0.8,
    };
    let params = PickParams {
        current_limit: 500,
        ..PickParams::default()
    };
    let attempts = skill::pick_firmer_until_held(
        || SimHand::new(pick_hand_with(mug)),
        &params,
        &ForceModel::default(),
        150,
    );

    let (first, slipping) = &attempts[0];
    assert!(slipping.slipped, "a light grip should slip");
    let (last, holding) = attempts.last().unwrap();
    assert!(holding.held(), "never stopped slipping");
    assert!(holding.lifted > slipping.lifted);
    assert!(
        skill::lifted(holding, last),
        "lifted only {:.3} m",
        holding.lifted
    );
    assert!(last.current_limit > first.current_limit);
}
