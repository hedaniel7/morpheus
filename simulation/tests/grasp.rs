//! Tests of the grasp scene: an object in the palm, gravity into the palm.

use morpheus_simulation::scene::{Grasp, Object, Shape};
use morpheus_simulation::{Hand, RIGHT_HAND};

const FINGERS: [usize; 4] = [3, 4, 5, 6];

fn run(hand: &mut Hand, seconds: f64) {
    for _ in 0..(seconds / hand.timestep()).round() as usize {
        hand.step();
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

/// Force between the object and every body of one finger, in N.
fn finger_force(hand: &Hand, channel: usize) -> f64 {
    body_force(hand, &format!("right_{}_", RIGHT_HAND[channel].name))
}

/// Force between the object and the bodies whose names start with
/// `prefix`, in N.
fn body_force(hand: &Hand, prefix: &str) -> f64 {
    hand.object_contacts()
        .iter()
        .filter(|contact| contact.body.starts_with(prefix))
        .map(|contact| contact.force)
        .sum()
}

/// Grasps at limit 300, raises the limit to 700, and returns how far each
/// finger closes further, in counts.
fn squeeze(object: Object) -> [i32; 4] {
    let mut hand = object.hand();
    run(&mut hand, 0.5);
    hand.grasp(Grasp::Power, 300, 1.5);
    let before = FINGERS.map(|c| hand.readings(c).position);
    hand.set_current_limit(Grasp::Power, 700);
    run(&mut hand, 0.5);
    std::array::from_fn(|i| (hand.readings(FINGERS[i]).position - before[i]).abs())
}

fn mean(values: [i32; 4]) -> f64 {
    f64::from(values.iter().sum::<i32>()) / 4.0
}

#[test]
fn object_rests_on_the_palm() {
    let object = Object::cylinder();
    let mut hand = object.hand();
    run(&mut hand, 0.5);
    let start = hand.object_position().unwrap();
    run(&mut hand, 0.5);
    // The palm is not flat, so the cylinder slowly rolls toward the wrist,
    // by well under a millimetre before the fingers reach it.
    assert!(distance(start, hand.object_position().unwrap()) < 1e-3);

    let contacts = hand.object_contacts();
    assert_eq!(contacts.len(), 1, "{contacts:?}");
    assert_eq!(contacts[0].body, "palm");
    let weight = object.mass * 9.81;
    assert!(
        (contacts[0].force - weight).abs() < 0.02 * weight,
        "{contacts:?}"
    );
}

#[test]
fn power_grasp_holds_the_cylinder_at_the_current_limit() {
    let mut hand = Object::cylinder().hand();
    run(&mut hand, 0.5);
    let start = hand.object_position().unwrap();
    hand.grasp(Grasp::Power, 700, 1.5);

    assert!(distance(start, hand.object_position().unwrap()) < 0.01);
    for c in FINGERS {
        let readings = hand.readings(c);
        let name = RIGHT_HAND[c].name;
        assert!(finger_force(&hand, c) > 5.0, "{name} does not hold");
        assert_eq!(readings.current, -700, "{name}");
        // Stopped by the object, well short of `grasp`.
        assert!(readings.position > 800, "{name}: {readings:?}");
    }
}

#[test]
fn empty_fingers_close_fully_below_the_current_limit() {
    let mut hand = Hand::new();
    run(&mut hand, 0.5);
    hand.grasp(Grasp::Power, 700, 1.5);
    for c in FINGERS {
        let readings = hand.readings(c);
        assert!(readings.position < 20, "{readings:?}");
        assert!(readings.current.abs() < 250, "{readings:?}");
    }
}

#[test]
fn thumb_opposes_the_fingers_on_the_ball() {
    for radius in [0.022, 0.025, 0.028, 0.030] {
        let ball = Object {
            shape: Shape::Sphere { radius },
            ..Object::ball()
        };
        let mut hand = ball.hand();
        let initial = hand.object_position().unwrap();
        run(&mut hand, 0.5);
        hand.grasp(Grasp::Opposed, 700, 2.0);
        let settled = hand.object_position().unwrap();
        // Hold for three more seconds so slow slip-out under the thumb is caught.
        run(&mut hand, 3.0);
        let held = hand.object_position().unwrap();

        assert!(
            distance(initial, held) < 0.025,
            "r={radius}: ball shifted {:.1} mm from initial pose",
            distance(initial, held) * 1e3
        );
        assert!(
            distance(settled, held) < 0.002,
            "r={radius}: ball drifted {:.1} mm while held",
            distance(settled, held) * 1e3
        );
        let thumb = body_force(&hand, "right_thumb_");
        assert!(thumb > 5.0, "r={radius}: thumb {thumb} N");
        for c in [4, 5] {
            let force = finger_force(&hand, c);
            assert!(force > 5.0, "r={radius}: {} {force} N", RIGHT_HAND[c].name);
        }
    }
}

/// The real hand is quoted at about 12 N. The simulated fingers reach that
/// at the highest current limit, assuming the servo stalls at a reading of
/// 1000 (see SERVO.md).
#[test]
fn fingertip_force_is_near_the_published_figure() {
    for (limit, range) in [(700, 5.0..12.0), (1000, 10.0..18.0)] {
        let mut hand = Object::cylinder().hand();
        run(&mut hand, 0.5);
        hand.grasp(Grasp::Power, limit, 1.5);
        for c in FINGERS {
            let force = finger_force(&hand, c);
            assert!(range.contains(&force), "limit {limit}: {force} N");
        }
    }
}

/// With size and place fixed, raising the current limit closes the fingers
/// further on a softer object.
#[test]
fn softer_objects_give_more_under_a_squeeze() {
    let rigid = mean(squeeze(Object::cylinder()));
    let stiff = mean(squeeze(Object::cylinder().with_contact_time(0.01)));
    let softer = mean(squeeze(Object::cylinder().with_contact_time(0.02)));
    assert!(
        rigid + 20.0 < stiff && stiff + 20.0 < softer,
        "{rigid} {stiff} {softer}"
    );
}

/// Most of the squeeze is the finger itself curling further, not the object
/// giving. So the object's size changes it as much as its stiffness does,
/// and the squeeze alone cannot tell the two apart.
#[test]
fn squeeze_depends_on_size_as_much_as_on_stiffness() {
    let cylinder = |radius| Object {
        shape: Shape::Cylinder {
            radius,
            half_length: 0.045,
        },
        ..Object::cylinder()
    };
    let rigid = mean(squeeze(Object::cylinder()));
    let softer = mean(squeeze(Object::cylinder().with_contact_time(0.02)));
    let rigid_small = mean(squeeze(cylinder(0.016).at(0.02)));
    // The finger's own give dominates: a rigid object still takes most of
    // the softer object's squeeze.
    assert!(rigid > 0.75 * softer, "{rigid} {softer}");
    // A smaller rigid object takes more squeeze than a softer one of the
    // usual size.
    assert!(rigid_small > softer, "{rigid_small} {softer}");
}
