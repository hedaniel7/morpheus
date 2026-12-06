//! A heavy mug: the skill starts with a light grip and grips firmer after
//! every slip it senses. (The mug's friction has no effect yet: MuJoCo takes
//! the larger of the two sides, the hand's 0.8.)
//!
//! ```sh
//! cargo run --release --example firmer_grip
//! cargo run --release --example firmer_grip -- 1.8 0.8    # mass in kg, friction
//! ```

use morpheus_control::signals::ForceModel;
use morpheus_control::skill::{self, PickParams};
use morpheus_simulation::scene::{PickObject, pick_hand_with};
use morpheus_simulation::sim_hand::SimHand;

fn main() {
    let mut args = std::env::args().skip(1).map(|a| a.parse::<f64>().unwrap());
    let mass = args.next().unwrap_or(3.0);
    let friction = args.next().unwrap_or(0.8);
    let mug = PickObject::Mug { mass, friction };

    let params = PickParams {
        current_limit: 500,
        ..PickParams::default()
    };
    let force = ForceModel::default();
    let attempts =
        skill::pick_firmer_until_held(|| SimHand::new(pick_hand_with(mug)), &params, &force, 150);

    println!("mug {mass} kg, friction {friction}");
    println!("limit   fingers in contact   grip per finger   slipped (servos)   lifted (camera)");
    for (params, attempt) in &attempts {
        println!(
            "{:>5}   {:>17}   {:>8.0} ± {:.0} N   {:>16}   {:>12.1} cm",
            params.current_limit,
            attempt.fingers_in_contact(),
            attempt.grip_tension.iter().sum::<f64>() / 4.0,
            force.uncertainty(),
            attempt.slipped,
            attempt.lifted * 100.0
        );
    }
}
