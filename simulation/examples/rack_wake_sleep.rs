//! Wake-Sleep mug extraction from the real RoboCasa wire dish rack (`DishRack037`).
//!
//! - Wake 1 (`RackMugPlan::naive_table`): flat-table approach snags on the 98 mm wire rail.
//! - Wake 2 (`RackMugPlan::over_rail_arc`): arcs +18 cm over the rail, lifts clear of
//!   the wire deck and upright plate, and sets the mug upright on the wooden counter.
//!
//! ```sh
//! cargo run --release --example rack_wake_sleep -- --record-dir /tmp/v2_clips
//! ```

use std::path::Path;

use morpheus_simulation::film::{hstack_frames, save_mp4, save_png, stamp_hud};
use morpheus_simulation::objects::{
    RACK_MUG_DURATION, RackMugPlan, RackMugSequence, dish_rack_mug_hand,
};
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;

const FILM_W: u32 = 640;
const FILM_H: u32 = 480;
const VIDEO_FPS: usize = 20;

fn run_attempt(
    label: &str,
    plan: RackMugPlan,
    out_mp4: Option<&Path>,
    out_strip: Option<&Path>,
) {
    let mut hand = dish_rack_mug_hand(0.35, 0.65);
    for _ in 0..100 {
        hand.step();
    }
    let dt = hand.timestep();
    let mug_start = hand.object_position().unwrap();
    let seq = RackMugSequence::from_hand(&hand, plan);

    let want_film = out_mp4.is_some() || out_strip.is_some();
    let mut renderer = want_film.then(|| {
        let model = hand.data().model();
        let cam_id = model
            .name_to_id(MjtObjBase::mjOBJ_CAMERA, "dish_rack")
            .expect("scene has no dish_rack camera");
        MjRenderer::builder()
            .width(FILM_W)
            .height(FILM_H)
            .num_visual_internal_geom(800)
            .rgb(true)
            .depth(false)
            .camera(MjvCamera::new_fixed(cam_id))
            .build(model)
            .expect("could not build dish_rack renderer")
    });

    let total_steps = (RACK_MUG_DURATION / dt).round() as usize;
    let frame_stride = (0.10 / dt).round() as usize;
    let mut frames = Vec::new();
    let mut keys = [Vec::new(), Vec::new(), Vec::new()];
    let mut max_z = mug_start[2];

    for step in 0..total_steps {
        seq.step(&mut hand, step);
        if let Some(p) = hand.object_position() {
            max_z = max_z.max(p[2]);
        }
        if let Some(r) = renderer.as_mut()
            && step.is_multiple_of(frame_stride)
        {
            r.sync_data(hand.data_mut()).unwrap();
            r.render().unwrap();
            let rgb = r.rgb_flat().unwrap().to_vec();
            if step == (1.8 / dt).round() as usize {
                keys[0] = rgb.clone();
            } else if step == (3.4 / dt).round() as usize {
                keys[1] = rgb.clone();
            } else if step == (6.9 / dt).round() as usize {
                keys[2] = rgb.clone();
            }
            frames.push(rgb);
        }
    }

    let mug_end = hand.object_position().unwrap();
    let tilt_end = hand.object_tilt_deg().unwrap_or(90.0);
    let peak_lift = max_z - mug_start[2];
    let outside_rack = mug_end[0] > 0.21 || mug_end[1] < -0.18;
    let ok = peak_lift > 0.12 && outside_rack && tilt_end < 20.0;

    let stripe = if ok { [50, 200, 95] } else { [225, 65, 65] };
    let title = format!("DISH RACK: {label}");
    let sub = format!(
        "{} | ARC {:.0}CM | PEAK +{:.1}CM | TILT {:.0}DEG",
        if ok { "EXTRACTED" } else { "WIRE SNAG" },
        plan.approach_arc_z * 100.0,
        peak_lift * 100.0,
        tilt_end
    );
    for f in &mut frames {
        stamp_hud(f, FILM_W as usize, FILM_H as usize, stripe, &title, &sub);
    }
    for k in &mut keys {
        if !k.is_empty() {
            stamp_hud(k, FILM_W as usize, FILM_H as usize, stripe, &title, &sub);
        }
    }

    println!(
        "{label:<24} -> {:<9} | peak_lift={:+5.1}cm | end=({:+.3},{:+.3},{:+.3}) tilt={:4.1}deg",
        if ok { "EXTRACTED" } else { "WIRE SNAG" },
        peak_lift * 100.0,
        mug_end[0],
        mug_end[1],
        mug_end[2],
        tilt_end,
    );

    if let Some(p) = out_strip
        && keys.iter().all(|k| !k.is_empty())
    {
        let strip = hstack_frames(&[&keys[0], &keys[1], &keys[2]], FILM_W as usize, FILM_H as usize);
        save_png(&strip, FILM_W * 3, FILM_H, p);
    }
    if let Some(p) = out_mp4 {
        save_mp4(&frames, FILM_W, FILM_H, VIDEO_FPS, p);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let rec_dir = args
        .iter()
        .position(|a| a == "--record-dir")
        .and_then(|i| args.get(i + 1))
        .map(String::as_str);

    let (w1_mp4, w1_strip, w2_mp4, w2_strip) = match rec_dir {
        Some(d) => (
            Some(format!("{d}/rack_wake1.mp4")),
            Some(format!("{d}/rack_wake1_strip.png")),
            Some(format!("{d}/rack_wake2.mp4")),
            Some(format!("{d}/rack_wake2_strip.png")),
        ),
        None => (None, None, None, None),
    };

    run_attempt(
        "WAKE 1 (NAIVE TABLE)",
        RackMugPlan::naive_table(),
        w1_mp4.as_deref().map(Path::new),
        w1_strip.as_deref().map(Path::new),
    );
    run_attempt(
        "WAKE 2 (OVER-RAIL ARC)",
        RackMugPlan::over_rail_arc(),
        w2_mp4.as_deref().map(Path::new),
        w2_strip.as_deref().map(Path::new),
    );
}
