//! Live viewer and MP4 recorder for picking real 3D-scanned household objects
//! (Google Scanned Objects) onto a porcelain serving tray.
//!
//! Run `scripts/setup-objects.sh` once first.
//!
//! ```sh
//! cargo run --release --example kitchen_demo                        # coffee jar
//! cargo run --release --example kitchen_demo -- --object mug        # white/yellow ceramic mug
//! cargo run --release --example kitchen_demo -- --object porcelain  # porcelain coffee mug
//! cargo run --release --example kitchen_demo -- --object cup        # modern cup
//! cargo run --release --example kitchen_demo -- --object ramekin    # porcelain ramekin
//! cargo run --release --example kitchen_demo -- --record demo.mp4   # save 50 fps MP4
//! ```

use std::io::Write;
use std::process::{Command as Process, Stdio};
use std::time::{Duration, Instant};

use morpheus_simulation::Hand;
use morpheus_simulation::objects::{
    KITCHEN_DURATION, KitchenConfig, KitchenSequence, ScannedObject, kitchen_hand,
};
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;
use mujoco_rs::viewer::MjViewer;

const CURRENT_LIMIT: u16 = 750;
const FPS: usize = 50;
const WIDTH: u32 = 1280;
const HEIGHT: u32 = 720;

fn main() {
    let mut object = ScannedObject::CoffeeJar;
    let mut mass: Option<f64> = None;
    let mut friction = 0.85;
    let mut with_tray = true;
    let mut record: Option<String> = None;

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--object" => {
                let name = args.next().expect("--object needs a name");
                object = ScannedObject::parse(&name).unwrap_or_else(|| {
                    panic!("unknown object '{name}' (use: coffee, mug, porcelain, cup, ramekin)")
                });
            }
            "--mass" => mass = Some(args.next().expect("--mass needs kg").parse().unwrap()),
            "--friction" => {
                friction = args.next().expect("--friction needs a value").parse().unwrap()
            }
            "--no-tray" => with_tray = false,
            "--record" => record = Some(args.next().expect("--record needs a path")),
            other => panic!(
                "unknown argument: {other}\nusage: kitchen_demo [--object coffee|mug|porcelain|cup|ramekin] [--mass kg] [--friction mu] [--no-tray] [--record path.mp4]"
            ),
        }
    }

    let mut config = KitchenConfig::for_object(object);
    if let Some(m) = mass {
        config.mass = m;
    }
    config.friction = friction;
    config.with_tray = with_tray;

    let mut hand = kitchen_hand(config);
    let sequence = KitchenSequence::from_hand(&hand, config);
    match record {
        Some(path) => record_video(&mut hand, &sequence, &path),
        None => run_viewer(&mut hand, &sequence),
    }
}

fn step_and_log(hand: &mut Hand, sequence: &KitchenSequence, step: usize) {
    sequence.step(hand, step, CURRENT_LIMIT);
    if step.is_multiple_of(500) {
        let t = step as f64 * hand.timestep();
        let p = hand.object_position().unwrap();
        let currents: Vec<_> = (3..7)
            .map(|c| format!("{:>4}", hand.readings(c).current))
            .collect();
        println!(
            "t = {t:4.2} s  obj ({:+.3}, {:+.3}, {:+.3})  finger cur [{}]",
            p[0],
            p[1],
            p[2],
            currents.join(" ")
        );
    }
}

fn run_viewer(hand: &mut Hand, sequence: &KitchenSequence) {
    let mut viewer = MjViewer::builder()
        .max_user_geoms(0)
        .build_passive(hand.data().model())
        .expect("could not open viewer window");

    let dt = hand.timestep();
    let steps_per_frame = ((1.0 / FPS as f64) / dt).round() as usize;
    let frame_time = Duration::from_secs_f64(steps_per_frame as f64 * dt);
    let mut step = 0usize;

    while viewer.running() {
        let start = Instant::now();
        for _ in 0..steps_per_frame {
            step_and_log(hand, sequence, step);
            step += 1;
        }
        viewer.sync_data(hand.data_mut());
        viewer.render().expect("viewer render failed");

        if let Some(remaining) = frame_time.checked_sub(start.elapsed()) {
            std::thread::sleep(remaining);
        }
    }
}

fn record_video(hand: &mut Hand, sequence: &KitchenSequence, path: &str) {
    let camera = hand
        .data()
        .model()
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, "kitchen")
        .map(MjvCamera::new_fixed)
        .unwrap_or_default();

    let mut renderer = MjRenderer::builder()
        .width(WIDTH)
        .height(HEIGHT)
        .num_visual_internal_geom(500)
        .rgb(true)
        .depth(false)
        .camera(camera)
        .build(hand.data().model())
        .expect("could not initialize offscreen renderer");

    let mut ffmpeg = Process::new("ffmpeg")
        .args([
            "-y",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pixel_format",
            "rgb24",
            "-video_size",
            &format!("{WIDTH}x{HEIGHT}"),
            "-framerate",
            &FPS.to_string(),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            path,
        ])
        .stdin(Stdio::piped())
        .spawn()
        .expect("could not start ffmpeg");
    let mut stdin = ffmpeg.stdin.take().unwrap();

    let dt = hand.timestep();
    let total_steps = (KITCHEN_DURATION / dt).round() as usize;
    let steps_per_frame = ((1.0 / FPS as f64) / dt).round() as usize;

    for step in 0..total_steps {
        step_and_log(hand, sequence, step);
        if step.is_multiple_of(steps_per_frame) {
            renderer.sync_data(hand.data_mut()).unwrap();
            renderer.render().unwrap();
            stdin
                .write_all(renderer.rgb_flat().unwrap())
                .expect("ffmpeg pipe closed");
        }
    }
    drop(stdin);
    let status = ffmpeg.wait().expect("ffmpeg failed");
    assert!(status.success(), "ffmpeg exited with {status}");
    println!("\nSaved {path}");
}
