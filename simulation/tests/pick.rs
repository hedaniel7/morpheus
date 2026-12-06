//! Integration test for the floating-hand pick-and-lift scene (Milestone 2).

use morpheus_simulation::scene::{PICK_DURATION, PickSequence, pick_hand};

#[test]
fn floating_hand_picks_lifts_carries_and_places_cylinder() {
    let mut hand = pick_hand();
    let sequence = PickSequence::from_hand(&hand);
    let dt = hand.timestep();
    let start = hand.object_position().unwrap();

    let mut lifted = [0.0; 3];
    let mut carried = [0.0; 3];

    for step in 0..(PICK_DURATION / dt).round() as usize {
        sequence.step(&mut hand, step, 700);
        if step == (3.0 / dt).round() as usize {
            lifted = hand.object_position().unwrap();
        } else if step == (4.0 / dt).round() as usize {
            carried = hand.object_position().unwrap();
        }
    }

    let placed = hand.object_position().unwrap();

    // Lifted at least 10 cm off the table under normal gravity.
    assert!(
        lifted[2] - start[2] > 0.10,
        "did not lift: start={start:?} lifted={lifted:?}"
    );
    // Stayed held through the sideways carry (+10 cm in y).
    assert!(
        carried[2] - start[2] > 0.10 && carried[1] - start[1] > 0.09,
        "dropped during carry: carried={carried:?}"
    );
    // Placed upright back on the table and left behind after retracting.
    assert!(
        (placed[2] - start[2]).abs() < 0.01 && placed[1] - start[1] > 0.09,
        "not placed cleanly: placed={placed:?}"
    );
    assert!(
        hand.object_contacts().iter().all(|c| c.body == "world"),
        "hand still touching object after release: {:?}",
        hand.object_contacts()
    );
}
