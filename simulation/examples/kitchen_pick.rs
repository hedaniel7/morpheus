//! The proprioceptive pick on real 3D-scanned kitchen objects.
//!
//! ```sh
//! sh scripts/setup-objects.sh          # once
//! cargo run --release --example kitchen_pick
//! cargo run --release --example kitchen_pick -- --view CoffeeJar
//! ```

use morpheus_control::Hand as _;
use morpheus_control::signals::ForceModel;
use morpheus_control::skill::{self, PickParams};
use morpheus_simulation::objects::{KitchenConfig, ScannedObject, kitchen_hand};
use morpheus_simulation::sim_hand::SimHand;

/// Wrist position relative to the object for a grasp: the same rule as
/// `KitchenSequence`, palm 26 mm behind the object at half its height.
fn grasp_offset(object: ScannedObject, at: [f64; 3]) -> [f64; 3] {
    let wrist = [
        0.050,
        -(object.body_radius() + 0.026),
        (0.5 * object.height() + 0.015).clamp(0.056, 0.105),
    ];
    std::array::from_fn(|i| wrist[i] - at[i])
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let view = args
        .iter()
        .position(|a| a == "--view")
        .map(|i| &args[i + 1]);
    let objects = [
        ScannedObject::MugWhiteYellow,
        ScannedObject::MugPorcelain,
        ScannedObject::CoffeeJar,
        ScannedObject::Cup,
        ScannedObject::Ramekin,
    ];
    let force = ForceModel::default();

    println!("object            contact  grip/finger    held   lifted   tilt");
    for object in objects {
        let name = format!("{object:?}");
        if view.is_some_and(|v| *v != name) {
            continue;
        }
        let config = KitchenConfig {
            with_tray: false,
            ..KitchenConfig::for_object(object)
        };
        let baseline = skill::calibrate(
            &mut SimHand::new(kitchen_hand(config)),
            700,
            [-0.1, 0.0, 0.0],
        );
        let mut hand = SimHand::new(kitchen_hand(config));
        if view.is_some() {
            hand = hand.with_viewer();
        }
        let params = PickParams {
            grasp_offset: grasp_offset(object, hand.object_position()),
            thumb_across_early: true,
            ..PickParams::default()
        };
        let attempt = skill::pick(&mut hand, &params, &baseline, &force);
        println!(
            "{name:<16}  {:>5}/4   {:>5.0} ± {:.0} N  {:>5}  {:>5.1} cm  {:>4.1}°",
            attempt.fingers_in_contact(),
            attempt.grip_tension.iter().sum::<f64>() / 4.0,
            force.uncertainty(),
            attempt.held(),
            attempt.lifted * 100.0,
            hand.sim().object_tilt_deg().unwrap_or(f64::NAN),
        );
        while hand.viewer_open() {
            hand.tick();
        }
    }
}
