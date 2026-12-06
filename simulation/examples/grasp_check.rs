//! Grasps objects of different stiffness and prints what the servos report.
//! This is plan step 2: can the readings tell rigid from stiff objects?
//! Takes about ten seconds.
//!
//! ```sh
//! cargo run --release --example grasp_check
//! ```

use morpheus_simulation::scene::{Grasp, Object, Shape};
use morpheus_simulation::{Hand, RIGHT_HAND};

const FINGERS: [usize; 4] = [3, 4, 5, 6];
const SETTLE: f64 = 0.5;

fn run(hand: &mut Hand, seconds: f64) {
    for _ in 0..(seconds / hand.timestep()).round() as usize {
        hand.step();
    }
}

fn positions(hand: &Hand) -> [i32; 4] {
    FINGERS.map(|c| hand.readings(c).position)
}

fn distal(channel: usize) -> String {
    format!("right_{}_distal_link", RIGHT_HAND[channel].name)
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

fn empty_hand() {
    println!("Empty hand, power grasp at limit 700, then the thumb flexes too");
    let mut hand = Hand::new();
    run(&mut hand, SETTLE);
    hand.grasp(Grasp::Power, 700, 1.5);
    for c in FINGERS {
        let r = hand.readings(c);
        let (position, current) = (r.position, r.current);
        println!(
            "  {:<7} position {position:>5}  current {current:>5}",
            RIGHT_HAND[c].name
        );
    }
    for c in 1..3 {
        hand.command(c, morpheus_simulation::scene::closing(c, 700));
    }
    run(&mut hand, 1.5);
    for (c, info) in RIGHT_HAND.iter().enumerate().take(3).skip(1) {
        let r = hand.readings(c);
        println!(
            "  {:<12} position {:>5} (grasp {:>5})  current {:>5}",
            info.name, r.position, info.grasp, r.current
        );
    }
}

fn stiffness(object: Object, grasp: Grasp) {
    let label = match object.shape {
        Shape::Sphere { radius } => format!("ball r {:.0} mm", radius * 1e3),
        Shape::Cylinder { radius, .. } => format!("cylinder r {:.0} mm", radius * 1e3),
    };
    println!(
        "\n{label} at {:.0} mm, {grasp:?} grasp, limit 700",
        object.offset * 1e3
    );
    println!(
        "  {:<8} {:<7} {:>8} {:>8} {:>8} {:>8} {:>8} {:>9}",
        "contact", "finger", "position", "current", "force N", "depth mm", "kN/m", "squeeze"
    );
    for time in [Object::RIGID, 0.01, 0.02] {
        let object = object.with_contact_time(time);

        let mut hand = object.hand();
        run(&mut hand, SETTLE);
        let start = hand.object_position().unwrap();
        hand.grasp(grasp, 700, 1.5);
        let moved = distance(start, hand.object_position().unwrap());
        let contacts = hand.object_contacts();

        let squeezed = squeeze(object, grasp);

        for (i, &c) in FINGERS.iter().enumerate() {
            let r = hand.readings(c);
            let (position, current) = (r.position, r.current);
            let squeeze = squeezed.map_or("dropped".into(), |s| s[i].to_string());
            let tip = contacts.iter().find(|k| k.body == distal(c));
            let (force, depth, k) = match tip {
                Some(tip) if tip.depth > 0.0 => (
                    format!("{:.1}", tip.force),
                    format!("{:.2}", tip.depth * 1e3),
                    format!("{:.0}", tip.force / tip.depth / 1e3),
                ),
                _ => ("-".into(), "-".into(), "-".into()),
            };
            let tag = if i == 0 {
                format!("{time}")
            } else {
                String::new()
            };
            println!(
                "  {tag:<8} {:<7} {position:>8} {current:>8} {force:>8} {depth:>8} {k:>8} {squeeze:>9}",
                RIGHT_HAND[c].name
            );
        }
        let others: Vec<_> = contacts
            .iter()
            .filter(|k| !FINGERS.iter().any(|&c| k.body == distal(c)))
            .map(|k| format!("{} {:.1} N", k.body.trim_start_matches("right_"), k.force))
            .collect();
        println!(
            "           object moved {:.1} mm; also touching: {}",
            moved * 1e3,
            others.join(", ")
        );
    }
}

/// Raises the limit from 300 to 700 once the hand holds the object and
/// returns how far each finger moves, in counts. `None` if the object falls
/// out.
fn squeeze(object: Object, grasp: Grasp) -> Option<[i32; 4]> {
    let mut hand = object.hand();
    run(&mut hand, SETTLE);
    let start = hand.object_position().unwrap();
    hand.grasp(grasp, 300, 1.5);
    let before = positions(&hand);
    hand.set_current_limit(grasp, 700);
    run(&mut hand, 0.5);
    if distance(start, hand.object_position().unwrap()) > 0.02 {
        return None;
    }
    let after = positions(&hand);
    Some(std::array::from_fn(|i| (after[i] - before[i]).abs()))
}

fn geometry() {
    println!("\nSqueeze travel from limit 300 to 700, power grasp on cylinders, in counts");
    println!(
        "  {:<10} {:<10} {:>20} {:>20} {:>20}",
        "radius mm", "offset mm", "rigid", "0.01", "0.02"
    );
    for radius in [0.016, 0.018, 0.02, 0.022, 0.024] {
        for offset in [0.01, 0.015, 0.02] {
            let row: Vec<_> = [Object::RIGID, 0.01, 0.02]
                .map(|time| {
                    let object = Object {
                        shape: Shape::Cylinder {
                            radius,
                            half_length: 0.045,
                        },
                        ..Object::cylinder()
                    }
                    .at(offset)
                    .with_contact_time(time);
                    squeeze(object, Grasp::Power)
                        .map_or("dropped".into(), |t| t.map(|t| format!("{t:>4}")).join(" "))
                })
                .into();
            println!(
                "  {:<10.0} {:<10.0} {:>20} {:>20} {:>20}",
                radius * 1e3,
                offset * 1e3,
                row[0],
                row[1],
                row[2]
            );
        }
    }
}

fn fingertip_force() {
    println!("\nFingertip force on the rigid cylinder, power grasp");
    for limit in [700, 1000] {
        let mut hand = Object::cylinder().hand();
        run(&mut hand, SETTLE);
        hand.grasp(Grasp::Power, limit, 1.5);
        let contacts = hand.object_contacts();
        let forces: Vec<_> = FINGERS
            .iter()
            .map(|&c| {
                let force = contacts
                    .iter()
                    .filter(|k| {
                        k.body
                            .starts_with(&format!("right_{}_", RIGHT_HAND[c].name))
                    })
                    .map(|k| k.force)
                    .sum::<f64>();
                format!("{} {force:.1}", RIGHT_HAND[c].name)
            })
            .collect();
        let tension: Vec<_> = FINGERS
            .iter()
            .map(|&c| format!("{:.0}", hand.tension(c).unwrap()))
            .collect();
        println!(
            "  limit {limit:>4}: N per finger {}; cable tension {} N",
            forces.join(", "),
            tension.join(" ")
        );
    }
}

fn main() {
    empty_hand();
    stiffness(Object::cylinder(), Grasp::Power);
    stiffness(Object::ball(), Grasp::Opposed);
    geometry();
    fingertip_force();
}
