//! Estimates the position and coarse cylinder shape of real 3D-scanned kitchen
//! objects purely from MuJoCo's simulated depth camera (no ground-truth pose).
//!
//! ```sh
//! cargo run --release --example depth_fit            # compare depth fit vs truth
//! cargo run --release --example depth_fit -- --view  # inspect the dream cylinder
//! ```

use morpheus_simulation::depth::{dream_world, estimate_object};
use morpheus_simulation::objects::{KitchenConfig, ScannedObject, kitchen_hand};
use mujoco_rs::viewer::MjViewer;

fn main() {
    let view = std::env::args().any(|a| a == "--view");

    println!(
        "{:<16} {:>6}  {:>21}  {:>9}  {:>11}  {:>11}",
        "object", "pts", "est center (mm)", "err_xy", "est r/h mm", "true r/h mm"
    );
    println!("{}", "-".repeat(86));

    let objects = [
        ScannedObject::CoffeeJar,
        ScannedObject::MugWhiteYellow,
        ScannedObject::MugPorcelain,
        ScannedObject::Cup,
        ScannedObject::Ramekin,
    ];

    let mut preview = None;
    for obj in objects {
        let mut hand = kitchen_hand(KitchenConfig::for_object(obj));
        // Let the scanned object settle onto the counter for 0.1 s.
        for _ in 0..100 {
            hand.step();
        }
        let truth = hand.object_position().unwrap();
        let est = estimate_object(&mut hand, "kitchen")
            .unwrap_or_else(|| panic!("depth camera saw no points for {obj:?}"));

        let err_xy = ((est.center[0] - truth[0]).powi(2) + (est.center[1] - truth[1]).powi(2))
            .sqrt()
            * 1000.0;
        println!(
            "{:<16} {:>6}  ({:+5.1}, {:+5.1}, {:+5.1})  {:>6.1} mm  {:>4.1} / {:>5.1}  {:>4.1} / {:>5.1}",
            format!("{obj:?}"),
            est.points,
            est.center[0] * 1000.0,
            est.center[1] * 1000.0,
            est.center[2] * 1000.0,
            err_xy,
            est.radius * 1000.0,
            est.height * 1000.0,
            obj.body_radius() * 1000.0,
            obj.height() * 1000.0,
        );
        if obj == ScannedObject::MugWhiteYellow {
            preview = Some(est);
        }
    }

    if view {
        let est = preview.expect("mug estimate available");
        let mut dream = dream_world(est, 0.30, 0.50);
        let mut viewer = MjViewer::builder()
            .max_user_geoms(0)
            .build_passive(dream.data().model())
            .expect("could not open viewer window");
        println!("\nShowing coarse dream-world cylinder fitted from depth camera.");
        while viewer.running() {
            dream.step();
            viewer.sync_data(dream.data_mut());
            viewer.render().expect("viewer render failed");
        }
    }
}
