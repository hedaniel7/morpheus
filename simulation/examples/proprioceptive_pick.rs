//! The control code picks up a mug, sensing contact and grip only through
//! servo position and current. Prints what it sensed next to what the
//! simulation knows.
//!
//! ```sh
//! cargo run --release --example proprioceptive_pick
//! cargo run --release --example proprioceptive_pick -- --view
//! cargo run --release --example proprioceptive_pick -- --csv attempt.csv
//! ```

use morpheus_control::Hand as _;
use morpheus_control::signals::ForceModel;
use morpheus_control::skill::{self, PickParams};
use morpheus_simulation::scene::{PickObject, pick_hand_with};
use morpheus_simulation::sim_hand::SimHand;

fn main() {
    let csv = std::env::args().skip_while(|a| a != "--csv").nth(1);

    let params = PickParams::default();
    let force = ForceModel::default();

    // Calibrate in a separate simulation: in the model, empty fingers do not
    // open again after closing (see control/README.md), so the attempt needs a fresh
    // hand.
    let mut calibration = SimHand::new(pick_hand_with(PickObject::mug()));
    let baseline = skill::calibrate(&mut calibration, params.current_limit, [-0.1, 0.0, 0.0]);

    let mut hand = SimHand::new(pick_hand_with(PickObject::mug()));
    if std::env::args().any(|a| a == "--view") {
        hand = hand.with_viewer();
    }
    let attempt = skill::pick(&mut hand, &params, &baseline, &force);

    let band = force.uncertainty();
    println!("finger   contact at   tension sensed   tension in the sim");
    for (i, name) in ["index", "middle", "ring", "pinky"].iter().enumerate() {
        let contact = attempt.contact[i].map_or("none".into(), |t| format!("{t:.2} s"));
        let truth = hand.sim().tension(3 + i).unwrap();
        println!(
            "{name:<8} {contact:>10}   {:>5.0} ± {band:.0} N   {truth:>14.1} N",
            attempt.grip_tension[i]
        );
    }
    println!("object lifted by {:.1} cm", attempt.lifted * 100.0);

    skill::place(&mut hand, &params);
    let object = hand.object_position();
    println!("placed at z = {:.3} m", object[2]);

    // Keep the window open until it is closed.
    while hand.viewer_open() {
        hand.tick();
    }

    if let Some(path) = csv {
        std::fs::write(&path, attempt.to_csv()).expect("could not write the CSV");
        println!("wrote {} samples to {path}", attempt.samples.len());
    }
}
