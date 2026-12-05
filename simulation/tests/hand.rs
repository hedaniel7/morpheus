//! Tests of the hand driven through its servos.

use morpheus_servo::{Command, Params};
use morpheus_simulation::{Hand, RIGHT_HAND, SPOOL_RADIUS};
use mujoco_rs::prelude::MjtObjBase;

const INDEX: usize = 3;

fn position(goal: i32) -> Command {
    Command::Position {
        goal,
        speed: 0,
        acceleration: 0,
        current_limit: 700,
    }
}

fn run(hand: &mut Hand, seconds: f64) {
    for _ in 0..(seconds / hand.timestep()).round() as usize {
        hand.step();
    }
}

#[test]
fn spools_carry_the_servo_inertia_and_friction() {
    let hand = Hand::new();
    let params = Params::default();
    let model = hand.data().model();
    let spool = model
        .name_to_id(MjtObjBase::mjOBJ_JOINT, "index_spool")
        .unwrap();
    let dof = model.jnt_dofadr()[spool] as usize;

    let inertia = model.dof_armature()[dof] * SPOOL_RADIUS.powi(2);
    let friction = model.dof_frictionloss()[dof] * SPOOL_RADIUS;
    assert!((inertia - params.rotor_inertia).abs() < 1e-5, "{inertia}");
    assert!(
        (friction - params.friction_torque()).abs() < 1e-5,
        "{friction}"
    );
}

#[test]
fn open_hand_rests_at_the_extend_positions() {
    let mut hand = Hand::new();
    run(&mut hand, 0.5);

    for (channel, info) in RIGHT_HAND.iter().enumerate() {
        let readings = hand.readings(channel);
        assert!(
            (readings.position - info.extend).abs() <= 2,
            "{}: {readings:?}",
            info.name
        );
        assert_eq!(readings.current, 0, "{}", info.name);
    }
}

#[test]
fn finger_closes_and_opens_again() {
    let mut hand = Hand::new();
    let info = RIGHT_HAND[INDEX];

    hand.command(INDEX, position(info.grasp));
    let mut steps = 0;
    while (hand.readings(INDEX).position - info.grasp).abs() > 30 {
        hand.step();
        steps += 1;
        assert!(steps < 2000, "did not close: {:?}", hand.readings(INDEX));
    }
    // The real hand is quoted at about 0.4 s. See PLAN.md.
    let seconds = f64::from(steps) * hand.timestep();
    assert!((0.4..1.0).contains(&seconds), "closed in {seconds} s");

    hand.command(INDEX, position(info.extend));
    run(&mut hand, 1.0);
    assert!((hand.readings(INDEX).position - info.extend).abs() <= 6);
}

#[test]
fn cables_only_pull() {
    let mut hand = Hand::new();
    let mut strongest: f64 = 0.0;
    for closed in [true, false, true, false] {
        for (channel, info) in RIGHT_HAND.iter().enumerate() {
            let goal = if closed { info.grasp } else { info.extend };
            hand.command(channel, position(goal));
        }
        for _ in 0..700 {
            hand.step();
            for (channel, info) in RIGHT_HAND.iter().enumerate().skip(1) {
                let tension = hand.tension(channel).unwrap();
                let name = info.name;
                assert!(tension >= 0.0, "{name} pushes with {tension} N");
                strongest = strongest.max(tension);
            }
        }
    }
    // A servo at its limit of 700 pulls with about 52 N. When a joint hits
    // its end stop the spool's momentum adds a short peak, which has to stay
    // below the cable's strength of 680 N.
    assert!((40.0..680.0).contains(&strongest), "{strongest} N");
}

#[test]
fn cable_goes_slack_when_the_spool_outruns_the_finger() {
    let mut hand = Hand::new();
    let info = RIGHT_HAND[INDEX];
    hand.command(INDEX, position(info.grasp));
    run(&mut hand, 1.0);
    assert!(hand.tension(INDEX).unwrap() > 5.0);

    // The servo lets out cable at full speed. The finger's springs follow
    // more slowly.
    hand.command(INDEX, position(info.extend));
    run(&mut hand, 0.1);
    assert_eq!(hand.tension(INDEX).unwrap(), 0.0);
}

#[test]
fn stalled_finger_draws_the_current_limit() {
    let mut hand = Hand::new();
    // Further than the finger can close, so it stalls against its joints.
    hand.command(INDEX, position(RIGHT_HAND[INDEX].grasp - 600));
    run(&mut hand, 1.5);

    let readings = hand.readings(INDEX);
    assert_eq!(readings.current, -700);
    assert_eq!(readings.velocity, 0);

    let params = Params::default();
    let pull = 700.0 * params.torque_constant() / SPOOL_RADIUS;
    let friction = params.friction_torque() / SPOOL_RADIUS;
    let tension = hand.tension(INDEX).unwrap();
    assert!(
        (tension - pull).abs() <= friction,
        "{tension} N against {pull} N"
    );
}
