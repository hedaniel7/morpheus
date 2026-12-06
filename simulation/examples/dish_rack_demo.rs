//! Live viewer and MP4 recorder for picking a real 3D-scanned ceramic plate
//! out of the real RoboCasa wire dish rack (`DishRack037`) and placing it flat
//! on the wooden kitchen counter beside it.
//!
//! Run `scripts/setup-objects.sh` once first.
//!
//! ```sh
//! cargo run --release --example dish_rack_demo                    # live viewer
//! cargo run --release --example dish_rack_demo -- --no-mug        # without drying mug
//! cargo run --release --example dish_rack_demo -- --record out.mp4
//! ```

use std::io::Write;
use std::process::{Command as Process, Stdio};
use std::time::{Duration, Instant};

use morpheus_simulation::Hand;
use morpheus_simulation::objects::{
    DISH_RACK_DURATION, DishRackConfig, DishRackSequence, dish_rack_hand,
};
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;
use mujoco_rs::viewer::MjViewer;

const CURRENT_LIMIT: u16 = 850;
const FPS: usize = 50;
const WIDTH: u32 = 1280;
const HEIGHT: u32 = 720;

fn main() {
    let mut config = DishRackConfig::default();
    let mut record: Option<String> = None;

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--mass" => config.mass = args.next().expect("--mass needs kg").parse().unwrap(),
            "--friction" => {
                config.friction = args.next().expect("--friction needs a value").parse().unwrap()
            }
            "--no-mug" => config.with_mug = false,
            "--record" => record = Some(args.next().expect("--record needs a path")),
            other => panic!(
                "unknown argument: {other}\nusage: dish_rack_demo [--mass kg] [--friction mu] [--no-mug] [--record path.mp4]"
            ),
        }
    }

    let mut hand = dish_rack_hand(config);
    let sequence = DishRackSequence::from_hand(&hand);
    match record {
        Some(path) => record_video(&mut hand, &sequence, &path),
        None => run_viewer(&mut hand, &sequence),
    }
}

fn step_and_log(hand: &mut Hand, sequence: &DishRackSequence, step: usize) {
    sequence.step(hand, step, CURRENT_LIMIT);
    if step.is_multiple_of(500) {
        let t = step as f64 * hand.timestep();
        let p = hand.object_position().unwrap();
        let tilt = hand.object_tilt_deg().unwrap();
        let currents: Vec<_> = (3..7)
            .map(|c| format!("{:>4}", hand.readings(c).current))
            .collect();
        println!(
            "t = {t:4.2} s  plate ({:+.3}, {:+.3}, {:+.3})  tilt {tilt:5.1}°  cur [{}]",
            p[0],
            p[1],
            p[2],
            currents.join(" ")
        );
    }
}

fn run_viewer(hand: &mut Hand, sequence: &DishRackSequence) {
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

fn record_video(hand: &mut Hand, sequence: &DishRackSequence, path: &str) {
    let camera = hand
        .data()
        .model()
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, "dish_rack")
        .map(MjvCamera::new_fixed)
        .unwrap_or_default();

    let mut renderer = MjRenderer::builder()
        .width(WIDTH)
        .height(HEIGHT)
        .num_visual_internal_geom(800)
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
    let total_steps = (DISH_RACK_DURATION / dt).round() as usize;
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
