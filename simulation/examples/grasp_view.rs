//! Live viewer and MP4 recorder for the grasp scene.
//!
//! ```sh
//! cargo run --release --example grasp_view                     # cylinder, live window
//! cargo run --release --example grasp_view -- --ball           # ball, live window
//! cargo run --release --example grasp_view -- --record out.mp4 # save 50 fps MP4
//! ```

use std::io::Write;
use std::process::{Command as Process, Stdio};
use std::time::{Duration, Instant};

use morpheus_simulation::scene::{Grasp, Object, closing};
use morpheus_simulation::{Hand, RIGHT_HAND};
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;
use mujoco_rs::viewer::MjViewer;

const SETTLE_S: f64 = 0.5;
const RECORD_S: f64 = 2.5;
const CURRENT_LIMIT: u16 = 700;
const FPS: usize = 50;
const WIDTH: u32 = 1280;
const HEIGHT: u32 = 720;

fn main() {
    let mut use_ball = false;
    let mut record: Option<String> = None;

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--ball" => use_ball = true,
            "--record" => record = Some(args.next().expect("--record needs a path")),
            other => panic!("unknown argument: {other}\nusage: grasp_view [--ball] [--record path.mp4]"),
        }
    }

    let (object, grasp) = if use_ball {
        (Object::ball(), Grasp::Opposed)
    } else {
        (Object::cylinder(), Grasp::Power)
    };
    let mut hand = object.hand();

    match record {
        Some(path) => record_video(&mut hand, grasp, &path),
        None => run_viewer(&mut hand, grasp),
    }
}

fn step_grasp(hand: &mut Hand, grasp: Grasp, step: usize) {
    let dt = hand.timestep();
    let settle_steps = (SETTLE_S / dt).round() as usize;
    if step >= settle_steps {
        let grasp_step = step - settle_steps;
        for &(at, channel) in grasp.schedule() {
            if (at / dt).round() as usize == grasp_step {
                hand.command(channel, closing(channel, CURRENT_LIMIT));
            }
        }
    }
    hand.step();
    if step.is_multiple_of(250) {
        print_status(hand, step as f64 * dt);
    }
}

fn print_status(hand: &Hand, time: f64) {
    println!("\nt = {time:.2} s");
    for (channel, info) in RIGHT_HAND.iter().enumerate() {
        let r = hand.readings(channel);
        let tension = hand
            .tension(channel)
            .map_or("-".into(), |t| format!("{t:5.1} N"));
        println!(
            "  {:<12} pos {:>5}  cur {:>5}  tension {:>7}",
            info.name, r.position, r.current, tension
        );
    }
}

fn run_viewer(hand: &mut Hand, grasp: Grasp) {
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
            step_grasp(hand, grasp, step);
            step += 1;
        }
        viewer.sync_data(hand.data_mut());
        viewer.render().expect("viewer render failed");

        if let Some(remaining) = frame_time.checked_sub(start.elapsed()) {
            std::thread::sleep(remaining);
        }
    }
}

fn record_video(hand: &mut Hand, grasp: Grasp, path: &str) {
    let camera = hand
        .data()
        .model()
        .name_to_id(MjtObjBase::mjOBJ_CAMERA, "side")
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
    let total_steps = (RECORD_S / dt).round() as usize;
    let steps_per_frame = ((1.0 / FPS as f64) / dt).round() as usize;

    for step in 0..total_steps {
        step_grasp(hand, grasp, step);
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
