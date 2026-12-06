//! Integration tests for the floating-hand pick-and-lift scene (Milestone 2).

use morpheus_simulation::scene::{PICK_DURATION, PickObject, PickSequence, pick_hand_with};

struct PickOutcome {
    start: [f64; 3],
    lifted: [f64; 3],
    carried: [f64; 3],
    placed: [f64; 3],
    contacts: Vec<String>,
    carry_pos: [i32; 4],
    carry_cur: [i16; 4],
}

fn run_pick(object: PickObject, limit: u16) -> PickOutcome {
    let mut hand = pick_hand_with(object);
    let sequence = PickSequence::from_hand(&hand);
    let dt = hand.timestep();
    let start = hand.object_position().unwrap();

    let mut lifted = [0.0; 3];
    let mut carried = [0.0; 3];
    let mut carry_pos = [0; 4];
    let mut carry_cur = [0; 4];

    for step in 0..(PICK_DURATION / dt).round() as usize {
        sequence.step(&mut hand, step, limit);
        if step == (3.0 / dt).round() as usize {
            lifted = hand.object_position().unwrap();
        } else if step == (4.0 / dt).round() as usize {
            carried = hand.object_position().unwrap();
            carry_pos = [3, 4, 5, 6].map(|c| hand.readings(c).position);
            carry_cur = [3, 4, 5, 6].map(|c| hand.readings(c).current);
        }
    }

    PickOutcome {
        start,
        lifted,
        carried,
        placed: hand.object_position().unwrap(),
        contacts: hand.object_contacts().into_iter().map(|c| c.body).collect(),
        carry_pos,
        carry_cur,
    }
}

#[test]
fn floating_hand_picks_lifts_carries_and_places_cylinder() {
    let out = run_pick(PickObject::Can, 700);

    // Lifted at least 10 cm off the table under normal gravity.
    assert!(
        out.lifted[2] - out.start[2] > 0.10,
        "did not lift: start={:?} lifted={:?}",
        out.start,
        out.lifted
    );
    // Stayed held through the sideways carry (+10 cm in y).
    assert!(
        out.carried[2] - out.start[2] > 0.10 && out.carried[1] - out.start[1] > 0.09,
        "dropped during carry: carried={:?}",
        out.carried
    );
    // Placed upright back on the table and left behind after retracting.
    assert!(
        (out.placed[2] - out.start[2]).abs() < 0.01 && out.placed[1] - out.start[1] > 0.09,
        "not placed cleanly: placed={:?}",
        out.placed
    );
    assert!(
        out.contacts.iter().all(|b| b == "world"),
        "hand still touching object after release: {:?}",
        out.contacts
    );
}

#[test]
fn floating_hand_picks_lifts_carries_and_places_mug() {
    let out = run_pick(PickObject::mug(), 700);

    assert!(
        out.lifted[2] - out.start[2] > 0.10,
        "mug did not lift: start={:?} lifted={:?}",
        out.start,
        out.lifted
    );
    assert!(
        out.carried[2] - out.start[2] > 0.10 && out.carried[1] - out.start[1] > 0.09,
        "mug dropped during carry: carried={:?}",
        out.carried
    );
    assert!(
        (out.placed[2] - out.start[2]).abs() < 0.01 && out.placed[1] - out.start[1] > 0.09,
        "mug tipped or dragged on place: placed={:?}",
        out.placed
    );
    assert!(
        out.contacts.iter().all(|b| b == "world"),
        "hand still touching mug after release: {:?}",
        out.contacts
    );
    // While carrying the mug, all four fingers stall against it at the limit.
    assert!(out.carry_cur.iter().all(|&c| c == -700), "{:?}", out.carry_cur);
    assert!(out.carry_pos.iter().all(|&p| p > 500), "{:?}", out.carry_pos);
}

#[test]
fn too_heavy_mug_slips_out_and_shows_up_in_servo_readings() {
    let out = run_pick(
        PickObject::Mug {
            mass: 3.0,
            friction: 0.8,
        },
        700,
    );
    // The 3 kg mug exceeds the grasp's holding capacity and stays on the table.
    assert!(
        out.carried[2] - out.start[2] < 0.03,
        "unexpectedly lifted 3 kg mug: carried={:?}",
        out.carried
    );
    // Once the hand lifts off the slipped mug, fingers snap closed to `grasp`
    // and current drops far below the 700 holding limit — a clear drop signal.
    assert!(
        out.carry_pos.iter().all(|&p| p < 50),
        "positions: {:?}",
        out.carry_pos
    );
    assert!(
        out.carry_cur.iter().all(|&c| c.abs() < 250),
        "currents: {:?}",
        out.carry_cur
    );
}
