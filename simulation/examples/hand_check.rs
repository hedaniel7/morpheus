//! Closes and reopens the simulated hand and prints what each servo reports.
//!
//! ```sh
//! cargo run --release --example hand_check
//! ```

use std::time::Instant;

use morpheus_servo::Command;
use morpheus_simulation::{Hand, RIGHT_HAND};

fn main() {
    let mut hand = Hand::new();
    let dt = hand.timestep();

    let mut steps = 0u64;
    let started = Instant::now();
    for (label, closed) in [("open", false), ("closed", true), ("open again", false)] {
        for (channel, info) in RIGHT_HAND.iter().enumerate() {
            hand.command(
                channel,
                Command::Position {
                    goal: if closed { info.grasp } else { info.extend },
                    speed: 0,
                    acceleration: 0,
                    current_limit: 700,
                },
            );
        }
        let n = (1.0 / dt).round() as u64;
        for _ in 0..n {
            hand.step();
        }
        steps += n;

        println!("\nafter 1 s commanding {label}:");
        println!(
            "  {:<14} {:>8} {:>8} {:>8} {:>6} {:>12}",
            "servo", "position", "velocity", "current", "temp", "tension [N]"
        );
        for (channel, info) in RIGHT_HAND.iter().enumerate() {
            let readings = hand.readings(channel);
            let tension = hand
                .tension(channel)
                .map_or("-".to_string(), |tension| format!("{tension:.1}"));
            println!(
                "  {:<14} {:>8} {:>8} {:>8} {:>6} {:>12}",
                info.name,
                readings.position,
                readings.velocity,
                readings.current,
                readings.temperature,
                tension,
            );
        }
    }
    let elapsed = started.elapsed().as_secs_f64();
    println!(
        "\n{steps} steps in {:.1} ms: {:.1} us/step, {:.1}x real time",
        elapsed * 1e3,
        elapsed / steps as f64 * 1e6,
        steps as f64 * dt / elapsed
    );
}
