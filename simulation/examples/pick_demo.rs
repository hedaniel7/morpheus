//! Live viewer and MP4 recorder for the floating-hand pick-and-lift scene.
//!
//! ```sh
//! cargo run --release --example pick_demo                     # can, live window
//! cargo run --release --example pick_demo -- --mug            # mug, live window
//! cargo run --release --example pick_demo -- --mug --mass 0.8 --friction 0.25
//! cargo run --release --example pick_demo -- --record out.mp4 # save 50 fps MP4
//! ```

use std::io::Write;
use std::process::{Command as Process, Stdio};
use std::time::{Duration, Instant};

use morpheus_simulation::Hand;
use morpheus_simulation::scene::{
    PICK_DURATION, PickObject, PickSequence, pick_hand_with,
};
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;
use mujoco_rs::viewer::MjViewer;

const CURRENT_LIMIT: u16 = 700;
const FPS: usize = 50;
const WIDTH: u32 = 1280;
const HEIGHT: u32 = 720;

fn main() {
    let mut use_mug = false;
    let mut mass = 0.22;
    let mut friction = 0.8;
    let mut record: Option<String> = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--mug" => use_mug = true,
            "--mass" => mass = args.next().expect("--mass needs kg").parse().unwrap(),
            "--friction" => friction = args.next().expect("--friction needs a value").parse().unwrap(),
            "--record" => record = Some(args.next().expect("--record needs a path")),
            other => panic!(
                "unknown argument: {other}\nusage: pick_demo [--mug] [--mass kg] [--friction mu] [--record path.mp4]"
            ),
        }
    }

    let object = if use_mug {
        PickObject::Mug { mass, friction }
    } else {
        PickObject::Can
    };
    let mut hand = pick_hand_with(object);
    let sequence = PickSequence::from_hand(&hand);
    match record {
        Some(path) => record_video(&mut hand, &sequence, &path),
        None => run_viewer(&mut hand, &sequence),
    }
}

fn step_and_log(hand: &mut Hand, sequence: &PickSequence, step: usize) {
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

fn run_viewer(hand: &mut Hand, sequence: &PickSequence) {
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

fn record_video(hand: &mut Hand, sequence: &PickSequence, path: &str) {
    let camera = hand
        .data()
        .model()
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, "pick")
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
    let total_steps = (PICK_DURATION / dt).round() as usize;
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
