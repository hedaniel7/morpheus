//! Continuous multi-object kitchen counter tidying demo.
//!
//! In ONE uninterrupted MuJoCo simulation:
//! 1. Depth camera scans the cluttered counter (`segment_objects` — zero ground truth).
//! 2. Each detected object is matched against `profiles/learned_profiles.json`
//!    (`short_cup`, `tall_jar`, `heavy_mug`).
//! 3. The hand clears all 3 real 3D-scanned objects sequentially onto distinct
//!    slots on the porcelain serving tray (filling right-to-left so the wrist
//!    never knocks already-placed items).
//!
//! ```sh
//! cargo run --release --example tidy_counter -- --record-dir /tmp/v2_clips
//! ```

use std::path::Path;

use morpheus_simulation::depth::segment_objects;
use morpheus_simulation::film::{hstack_frames, save_mp4, save_png, stamp_hud};
use morpheus_simulation::objects::{cluttered_kitchen_hand, default_clutter};
use morpheus_simulation::wake_sleep::{ProfileStore, SkillParams, pick_and_place_step};
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;

const FILM_W: u32 = 640;
const FILM_H: u32 = 480;
const VIDEO_FPS: usize = 20;
const TRAY_FLOOR_Z: f64 = 0.014;

/// Non-overlapping serving tray slots, ordered right-to-left (+X -> -X) with
/// >= 10 cm spacing so open fingertips never clip the previously placed item.
const TRAY_SLOTS: [[f64; 2]; 3] = [[0.295, 0.255], [0.160, 0.250], [0.090, 0.172]];

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let rec_dir = args
        .iter()
        .position(|a| a == "--record-dir")
        .and_then(|i| args.get(i + 1))
        .map(String::as_str);

    let items = default_clutter();
    let mut hand = cluttered_kitchen_hand(&items);
    for _ in 0..100 {
        hand.step();
    }

    // Step 1: Pure depth perception — segment all counter objects (zero ground truth).
    let detected = segment_objects(&mut hand, "kitchen");
    println!("Depth camera segmented {} objects on cluttered counter:", detected.len());
    let store = ProfileStore::load(Path::new("profiles/learned_profiles.json"));

    let mut renderer = rec_dir.map(|_| {
        let model = hand.data().model();
        let cam_id = model
            .name_to_id(MjtObjBase::mjOBJ_CAMERA, "kitchen")
            .expect("scene has no kitchen camera");
        MjRenderer::builder()
            .width(FILM_W)
            .height(FILM_H)
            .num_visual_internal_geom(800)
            .rgb(true)
            .depth(false)
            .camera(MjvCamera::new_fixed(cam_id))
            .build(model)
            .expect("could not build kitchen renderer")
    });

    let dt = hand.timestep();
    let frame_stride = (0.10 / dt).round() as usize;
    let mut frames: Vec<Vec<u8>> = Vec::new();
    let mut snapshots: Vec<Vec<u8>> = Vec::new();

    // Capture initial cluttered counter frame.
    if let Some(r) = renderer.as_mut() {
        r.sync_data(hand.data_mut()).unwrap();
        r.render().unwrap();
        let mut rgb = r.rgb_flat().unwrap().to_vec();
        stamp_hud(
            &mut rgb,
            FILM_W as usize,
            FILM_H as usize,
            [70, 150, 235],
            "CLUTTERED COUNTER -> DEPTH SEGMENTATION",
            &format!("DETECTED {} OBJECTS | ZERO GROUND TRUTH", detected.len()),
        );
        snapshots.push(rgb.clone());
        for _ in 0..16 {
            frames.push(rgb.clone());
        }
    }

    // Step 2: Clear each detected object sequentially onto its serving tray slot.
    for (idx, &est) in detected.iter().take(TRAY_SLOTS.len()).enumerate() {
        let (profile_name, mut params) = match store.match_shape(est, 0.40) {
            Some((p, dist)) => {
                println!(
                    "  [{}/{}] center=({:+.3},{:+.3}) r={:.1}mm h={:.1}mm -> profile '{}' (dist {:.3})",
                    idx + 1,
                    detected.len(),
                    est.center[0],
                    est.center[1],
                    est.radius * 1000.0,
                    est.height * 1000.0,
                    p.name,
                    dist
                );
                (p.name.as_str(), p.params)
            }
            None => {
                println!(
                    "  [{}/{}] center=({:+.3},{:+.3}) r={:.1}mm h={:.1}mm -> default baseline",
                    idx + 1,
                    detected.len(),
                    est.center[0],
                    est.center[1],
                    est.radius * 1000.0,
                    est.height * 1000.0,
                );
                ("baseline", SkillParams::baseline())
            }
        };
        // Give gentle profiles enough margin for brisk sideways transit onto the tray.
        params.current_limit = params.current_limit.max(750);

        let title = format!("TIDYING COUNTER: ITEM {}/{}", idx + 1, detected.len());
        let sub = format!(
            "PROFILE {} | LIMIT {} | SLOT {}",
            profile_name.to_uppercase(),
            params.current_limit,
            idx + 1
        );
        let stripe = [50, 200, 95];

        pick_and_place_step(
            &mut hand,
            est,
            params,
            TRAY_SLOTS[idx],
            TRAY_FLOOR_Z,
            |h, step| {
                if let Some(r) = renderer.as_mut()
                    && step.is_multiple_of(frame_stride)
                {
                    r.sync_data(h.data_mut()).unwrap();
                    r.render().unwrap();
                    let mut rgb = r.rgb_flat().unwrap().to_vec();
                    stamp_hud(&mut rgb, FILM_W as usize, FILM_H as usize, stripe, &title, &sub);
                    frames.push(rgb);
                }
            },
        );

        if let Some(r) = renderer.as_mut() {
            r.sync_data(hand.data_mut()).unwrap();
            r.render().unwrap();
            let mut rgb = r.rgb_flat().unwrap().to_vec();
            stamp_hud(&mut rgb, FILM_W as usize, FILM_H as usize, stripe, &title, &sub);
            snapshots.push(rgb);
        }
    }

    // Hold final tidy counter pose for 1 second.
    if let Some(last) = frames.last().cloned() {
        for _ in 0..20 {
            frames.push(last.clone());
        }
    }

    // Evaluation (separate from perception/control): check all 3 bodies on the tray.
    let mut on_tray = 0usize;
    for (i, item) in items.iter().enumerate() {
        let name = format!("object_{i}");
        let pos = hand.body_position(&name).unwrap();
        let tilt = hand.body_tilt_deg(&name).unwrap();
        let placed = pos[1] > 0.16 && pos[1] < 0.34 && pos[0] > -0.01 && pos[0] < 0.30 && tilt < 20.0;
        if placed {
            on_tray += 1;
        }
        println!(
            "  [eval] {:<14} ({name}) -> pos=({:+.3},{:+.3},{:+.3}) tilt={:4.1}deg {}",
            format!("{:?}", item.object),
            pos[0],
            pos[1],
            pos[2],
            tilt,
            if placed { "ON TRAY" } else { "MISSED" }
        );
    }
    println!("Result: {on_tray}/{} objects tidied upright onto the porcelain tray.", items.len());

    if let Some(d) = rec_dir {
        let mp4 = format!("{d}/tidy_counter.mp4");
        save_mp4(&frames, FILM_W, FILM_H, VIDEO_FPS, Path::new(&mp4));
        if snapshots.len() == 4 {
            let strip = hstack_frames(
                &[&snapshots[0], &snapshots[1], &snapshots[2], &snapshots[3]],
                FILM_W as usize,
                FILM_H as usize,
            );
            save_png(&strip, FILM_W * 4, FILM_H, Path::new(&format!("{d}/tidy_counter_strip.png")));
        }
    }
}
