//! Plan step 1.2: check that Rust can drive MuJoCo.
//!
//! Loads the upstream Aero Hand Open model, closes and reopens the hand with
//! the upstream actuators, and prints tendon lengths and actuator forces.
//!
//! ```sh
//! cargo run --release --example hand_check
//! ```
//!
//! Pass a path to load another model instead of `simulation/model/`.

use std::time::Instant;

use mujoco_rs::prelude::*;

fn main() {
    let path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| concat!(env!("CARGO_MANIFEST_DIR"), "/model/scene_right.xml").into());

    let model = MjModel::from_xml(&path).expect("could not load the model");
    let mut data = MjData::new(&model);

    let ffi = model.ffi();
    let dt = ffi.opt.timestep;
    println!("MuJoCo {}", mujoco_rs::mujoco_version());
    println!(
        "model: {} bodies, {} joints, {} tendons, {} actuators, timestep {} s",
        ffi.nbody, ffi.njnt, ffi.ntendon, ffi.nu, dt
    );

    let nu = ffi.nu as usize;
    let names: Vec<String> = (0..nu)
        .map(|i| {
            model
                .id_to_name(MjtObjBase::mjOBJ_ACTUATOR, i)
                .unwrap_or("?")
                .to_string()
        })
        .collect();
    let ranges: Vec<[f64; 2]> = model.actuator_ctrlrange().to_vec();

    // Upstream actuators command tendon length (or joint angle for the thumb
    // abduction), so the upper end of the range is "open" for the tendons.
    let phases = [("open", 1usize, 1.0), ("closed", 0usize, 1.0), ("open again", 1usize, 1.0)];

    let mut steps = 0u64;
    let started = Instant::now();
    for (label, end, seconds) in phases {
        for (ctrl, range) in data.ctrl_mut().iter_mut().zip(&ranges) {
            *ctrl = range[end];
        }
        let n = (seconds / dt).round() as u64;
        for _ in 0..n {
            data.step();
        }
        steps += n;

        println!("\nafter {seconds} s commanding {label} (sim time {:.2} s):", data.time());
        println!("  {:<24} {:>10} {:>12} {:>12}", "actuator", "ctrl", "length", "force [N]");
        for i in 0..nu {
            println!(
                "  {:<24} {:>10.5} {:>12.5} {:>12.3}",
                names[i],
                data.ctrl()[i],
                data.actuator_length()[i],
                data.actuator_force()[i],
            );
        }
    }
    let elapsed = started.elapsed().as_secs_f64();
    println!(
        "\n{steps} steps in {:.1} ms: {:.1} us/step, {:.0}x real time",
        elapsed * 1e3,
        elapsed / steps as f64 * 1e6,
        steps as f64 * dt / elapsed
    );

    let finite = data
        .ten_length()
        .iter()
        .chain(data.actuator_force())
        .all(|v| v.is_finite());
    assert!(finite, "simulation produced non-finite values");
}
