//! Generaloid-style Wake-Sleep CLI for active LLM/agent learning on real
//! 3D-scanned household objects.
//!
//! Commands (one command = one intention):
//! ```sh
//! cargo run --release --example wake_sleep -- look A --out /tmp/a_look.png
//! cargo run --release --example wake_sleep -- attempt A --limit 480 --height 0.55 --radial 0.0 --thumb 0.15 --tilt 0 --out-strip /tmp/a1.png
//! cargo run --release --example wake_sleep -- dream --cx 0.141 --cy -0.009 --r 0.055 --h 0.104 --mass 1.0 --friction 0.25 --limit 800 --height 0.50 --radial 0.006 --thumb 0.30 --tilt 0
//! cargo run --release --example wake_sleep -- save-profile --name heavy_mug --r 55.5 --h 103.9 --limit 800 --height 0.50 --radial 0.006 --thumb 0.30 --tilt 0 --attempts 2 --lesson "heavy slippery mug needs higher current and delayed thumb"
//! cargo run --release --example wake_sleep -- verify-all --out-grid /tmp/verify_2x2.mp4
//! ```

use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};

use morpheus_simulation::depth::{DepthEstimate, dream_world, estimate_object};
use morpheus_simulation::film::{hstack_frames, render_rgb, save_mp4, save_png, stamp_hud};
use morpheus_simulation::objects::{KitchenConfig, ScannedObject, kitchen_hand};
use morpheus_simulation::wake_sleep::{
    FilmSpec, LearnedProfile, ProfileStore, ShapeSignature, SkillParams, run_attempt,
};

const PROFILES_PATH: &str = "profiles/learned_profiles.json";
const EPISODES_PATH: &str = "profiles/episodes.jsonl";
/// Separate offline evaluation log (ground-truth lift/tilt; never read by the learner).
const EVAL_PATH: &str = "profiles/eval.jsonl";
const FILM_W: u32 = 640;
const FILM_H: u32 = 480;
/// Recorded at 10 fps sim-time; playing at 20 fps shows smooth 2x speed.
const VIDEO_FPS: usize = 20;

/// Hidden real-world mystery objects: the learner never sees mass or friction
/// directly — only the depth camera image, RGB snapshot, and motor telemetry.
fn mystery_config(id: &str) -> (&'static str, KitchenConfig) {
    let (label, object, mass, friction) = match id {
        "A" | "a" => ("MYSTERY A (MUG)", ScannedObject::MugWhiteYellow, 1.15, 0.22),
        "B" | "b" => ("MYSTERY B (JAR)", ScannedObject::CoffeeJar, 0.85, 0.25),
        "C" | "c" => ("MYSTERY C (CUP)", ScannedObject::Cup, 0.24, 0.35),
        "D" | "d" => ("MYSTERY D (RAMEKIN)", ScannedObject::Ramekin, 0.18, 0.48),
        "E" | "e" => (
            "MYSTERY E (UNSEEN MUG)",
            ScannedObject::MugPorcelain,
            0.65,
            0.35,
        ),
        other => panic!("unknown mystery '{other}' (use A, B, C, D, or E)"),
    };
    let mut cfg = KitchenConfig::for_object(object);
    cfg.mass = mass;
    cfg.friction = friction;
    cfg.with_tray = false;
    (label, cfg)
}

fn spawn_settled(cfg: KitchenConfig) -> morpheus_simulation::Hand {
    let mut hand = kitchen_hand(cfg);
    for _ in 0..100 {
        hand.step();
    }
    hand
}

fn flag<'a>(args: &'a [String], key: &str) -> Option<&'a str> {
    args.iter()
        .position(|a| a == key)
        .and_then(|i| args.get(i + 1))
        .map(String::as_str)
}

fn parse_params(args: &[String]) -> SkillParams {
    let base = SkillParams::baseline();
    SkillParams {
        current_limit: flag(args, "--limit")
            .map(|s| s.parse().expect("invalid --limit"))
            .unwrap_or(base.current_limit),
        height_frac: flag(args, "--height")
            .map(|s| s.parse().expect("invalid --height"))
            .unwrap_or(base.height_frac),
        radial_offset_m: flag(args, "--radial")
            .map(|s| s.parse().expect("invalid --radial"))
            .unwrap_or(base.radial_offset_m),
        thumb_delay_s: flag(args, "--thumb")
            .map(|s| s.parse().expect("invalid --thumb"))
            .unwrap_or(base.thumb_delay_s),
        palm_tilt_deg: flag(args, "--tilt")
            .map(|s| s.parse().expect("invalid --tilt"))
            .unwrap_or(base.palm_tilt_deg),
        wrist_pitch_deg: flag(args, "--pitch")
            .map(|s| s.parse().expect("invalid --pitch"))
            .unwrap_or(base.wrist_pitch_deg),
        slip_reflex: args.iter().any(|a| a == "--reflex"),
    }
    .clamped()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cmd = args.first().map(String::as_str).unwrap_or("help");
    match cmd {
        "look" => cmd_look(&args[1..]),
        "attempt" => cmd_attempt(&args[1..]),
        "dream" => cmd_dream(&args[1..]),
        "save-profile" => cmd_save_profile(&args[1..]),
        "verify-all" => cmd_verify_all(&args[1..]),
        _ => {
            eprintln!("usage: wake_sleep <look|attempt|dream|save-profile|verify-all> [args]");
            std::process::exit(1);
        }
    }
}

fn cmd_look(args: &[String]) {
    let id = args.first().expect("look needs mystery id (A..E)");
    let (label, cfg) = mystery_config(id);
    let mut hand = spawn_settled(cfg);

    let est = estimate_object(&mut hand, "kitchen").expect("depth camera saw no object");
    println!("{label}");
    println!(
        "  depth: center=({:.4}, {:.4}, {:.4}) m  radius={:.1} mm  height={:.1} mm  pts={}",
        est.center[0],
        est.center[1],
        est.center[2],
        est.radius * 1000.0,
        est.height * 1000.0,
        est.points
    );

    let store = ProfileStore::load(Path::new(PROFILES_PATH));
    match store.match_shape(est, 0.70) {
        Some((p, dist)) => println!(
            "  memory match: '{}' (dist {:.2}) -> limit={} height={:.2} radial={:+.3} thumb={:.2} tilt={:.0}deg  lesson=\"{}\"",
            p.name,
            dist,
            p.params.current_limit,
            p.params.height_frac,
            p.params.radial_offset_m,
            p.params.thumb_delay_s,
            p.params.palm_tilt_deg,
            p.lesson
        ),
        None => println!("  memory match: NONE (start from gentle baseline)"),
    }

    if let Some(out) = flag(args, "--out") {
        let mut rgb = render_rgb(&mut hand, "closeup", FILM_W, FILM_H);
        let line2 = format!(
            "DEPTH: R={:.0}MM  H={:.0}MM  PTS={}",
            est.radius * 1000.0,
            est.height * 1000.0,
            est.points
        );
        stamp_hud(
            &mut rgb,
            FILM_W as usize,
            FILM_H as usize,
            [70, 160, 230],
            &format!("LOOK: {label}"),
            &line2,
        );
        save_png(&rgb, FILM_W, FILM_H, Path::new(out));
        println!("  saved snapshot: {out}");
    }
}

fn cmd_attempt(args: &[String]) {
    let id = args.first().expect("attempt needs mystery id (A..E)");
    let (label, cfg) = mystery_config(id);
    let params = parse_params(args);
    let mut hand = spawn_settled(cfg);

    // Perception comes strictly from the depth camera (no ground-truth pose).
    let est = estimate_object(&mut hand, "kitchen").expect("depth camera saw no object");

    let want_visual = flag(args, "--out-film").is_some() || flag(args, "--out-strip").is_some();
    let title = flag(args, "--title")
        .map(String::from)
        .unwrap_or_else(|| format!("WAKE: {label}"));
    let subtitle = format!(
        "LIM {}  H {:.2}  RAD {:+.3}  TH {:.2}S  TILT {:.0}D",
        params.current_limit,
        params.height_frac,
        params.radial_offset_m,
        params.thumb_delay_s,
        params.palm_tilt_deg
    );
    let spec = FilmSpec {
        camera: "closeup",
        width: FILM_W,
        height: FILM_H,
        title: &title,
        subtitle: &subtitle,
        stripe_rgb: [230, 175, 50],
    };

    let mut rec = run_attempt(&mut hand, est, params, want_visual.then_some(&spec));
    let r = &rec.report;
    let verdict = if r.sensory_success() { "HELD" } else { "FAILED" };
    let stripe = if r.sensory_success() {
        [50, 200, 95]
    } else {
        [225, 65, 65]
    };

    // Re-stamp final banner color with actual sensory outcome on the frames.
    let lim_str = if r.reflex_triggers > 0 {
        format!("REFLEX {}->{}", r.params.current_limit, r.final_current_limit)
    } else {
        format!("LIM {}", r.params.current_limit)
    };
    let result_sub = format!(
        "{verdict} | {lim_str} | DEPTH LIFT {:.1}CM",
        r.depth_lift_m * 100.0
    );
    for frame in &mut rec.frames {
        stamp_hud(
            frame,
            FILM_W as usize,
            FILM_H as usize,
            stripe,
            &title,
            &result_sub,
        );
    }
    for kf in &mut rec.key_frames {
        if !kf.is_empty() {
            stamp_hud(
                kf,
                FILM_W as usize,
                FILM_H as usize,
                stripe,
                &title,
                &result_sub,
            );
        }
    }

    println!("WAKE ATTEMPT on {label} -> {verdict}");
    println!(
        "  params:   limit={} height={:.2} radial={:+.3}m thumb={:.2}s tilt={:.0}deg pitch={:.0}deg",
        r.params.current_limit,
        r.params.height_frac,
        r.params.radial_offset_m,
        r.params.thumb_delay_s,
        r.params.palm_tilt_deg,
        r.params.wrist_pitch_deg
    );
    println!(
        "  contact:  {:?} ({}/4)  tension~={:.1} N",
        r.finger_contact,
        r.contacts(),
        r.estimated_tension_n
    );
    println!(
        "  closed:   before=[{:.2}, {:.2}, {:.2}, {:.2}]  after=[{:.2}, {:.2}, {:.2}, {:.2}]",
        r.closed_before_lift[0],
        r.closed_before_lift[1],
        r.closed_before_lift[2],
        r.closed_before_lift[3],
        r.closed_after_lift[0],
        r.closed_after_lift[1],
        r.closed_after_lift[2],
        r.closed_after_lift[3],
    );
    println!(
        "  currents: {:?}  slipped={}  depth_lift={:.1} cm  reflex={}x (final_lim={})",
        r.currents_before_lift,
        r.slipped,
        r.depth_lift_m * 100.0,
        r.reflex_triggers,
        r.final_current_limit
    );

    append_episode(id, "wake", est, r);
    append_eval(id, "wake", r);

    if let Some(strip_path) = flag(args, "--out-strip")
        && rec.key_frames.iter().all(|f| !f.is_empty())
    {
        let strip = hstack_frames(
            &[&rec.key_frames[0], &rec.key_frames[1], &rec.key_frames[2]],
            FILM_W as usize,
            FILM_H as usize,
        );
        save_png(&strip, FILM_W * 3, FILM_H, Path::new(strip_path));
        println!("  saved 3-panel strip: {strip_path}");
    }
    if let Some(mp4_path) = flag(args, "--out-film") {
        save_mp4(&rec.frames, FILM_W, FILM_H, VIDEO_FPS, Path::new(mp4_path));
        println!("  saved film: {mp4_path}");
    }
}

fn cmd_dream(args: &[String]) {
    let est = DepthEstimate {
        center: [
            flag(args, "--cx").expect("dream needs --cx").parse().unwrap(),
            flag(args, "--cy").expect("dream needs --cy").parse().unwrap(),
            0.5 * flag(args, "--h")
                .expect("dream needs --h")
                .parse::<f64>()
                .unwrap(),
        ],
        radius: flag(args, "--r").expect("dream needs --r").parse().unwrap(),
        height: flag(args, "--h").expect("dream needs --h").parse().unwrap(),
        points: 200,
    };
    let mass: f64 = flag(args, "--mass")
        .expect("dream needs --mass")
        .parse()
        .unwrap();
    let friction: f64 = flag(args, "--friction")
        .expect("dream needs --friction")
        .parse()
        .unwrap();
    let params = parse_params(args);

    let mut hand = dream_world(est, mass, friction);
    for _ in 0..50 {
        hand.step();
    }

    let want_film = flag(args, "--out-film").is_some();
    let title = format!("DREAM: {:.2}KG  U={:.2}", mass, friction);
    let subtitle = format!(
        "LIM {}  H {:.2}  RAD {:+.3}  TILT {:.0}D",
        params.current_limit, params.height_frac, params.radial_offset_m, params.palm_tilt_deg
    );
    let spec = FilmSpec {
        camera: "closeup",
        width: FILM_W,
        height: FILM_H,
        title: &title,
        subtitle: &subtitle,
        stripe_rgb: [70, 155, 240],
    };

    let mut rec = run_attempt(&mut hand, est, params, want_film.then_some(&spec));
    let r = &rec.report;
    let ok = !r.slipped && r.eval_true_lift_m > 0.05;
    println!(
        "DREAM ({mass:.2} kg, mu {friction:.2}) -> {} | lift={:.1} cm tilt={:.1} deg | contact={}/4 slipped={} cur={:?}",
        if ok { "OK" } else { "FAIL" },
        r.eval_true_lift_m * 100.0,
        r.eval_true_tilt_deg,
        r.contacts(),
        r.slipped,
        r.currents_before_lift
    );

    if let Some(mp4_path) = flag(args, "--out-film") {
        let sub = format!(
            "{} | LIFT {:.1}CM | LIM {} | P {:.0}D",
            if ok { "DREAM OK" } else { "DREAM FAIL" },
            r.eval_true_lift_m * 100.0,
            r.params.current_limit,
            r.params.wrist_pitch_deg
        );
        for f in &mut rec.frames {
            stamp_hud(
                f,
                FILM_W as usize,
                FILM_H as usize,
                [70, 155, 240],
                &title,
                &sub,
            );
        }
        save_mp4(&rec.frames, FILM_W, FILM_H, VIDEO_FPS, Path::new(mp4_path));
        println!("  saved dream film: {mp4_path}");
    }
}

fn cmd_save_profile(args: &[String]) {
    let name = flag(args, "--name").expect("save-profile needs --name").to_string();
    let radius_mm: f64 = flag(args, "--r").expect("save-profile needs --r (mm)").parse().unwrap();
    let height_mm: f64 = flag(args, "--h").expect("save-profile needs --h (mm)").parse().unwrap();
    let attempts: usize = flag(args, "--attempts")
        .map(|s| s.parse().unwrap())
        .unwrap_or(2);
    let lesson = flag(args, "--lesson").unwrap_or("").to_string();
    let params = parse_params(args);

    let path = Path::new(PROFILES_PATH);
    let mut store = ProfileStore::load(path);
    store.upsert(LearnedProfile {
        name: name.clone(),
        shape: ShapeSignature {
            radius_mm,
            height_mm,
        },
        params,
        attempts,
        lesson,
    });
    store.save(path);
    println!(
        "Saved profile '{name}' into {PROFILES_PATH} (total profiles: {})",
        store.profiles.len()
    );
}

fn cmd_verify_all(args: &[String]) {
    let store = ProfileStore::load(Path::new(PROFILES_PATH));
    println!(
        "Verifying {} learned profiles (non-forgetting + zero-shot check):",
        store.profiles.len()
    );
    let out_grid = flag(args, "--out-grid");
    let mut grid_clips: Vec<Vec<Vec<u8>>> = Vec::new();

    for id in ["A", "B", "C", "D", "E"] {
        let (label, cfg) = mystery_config(id);
        let mut hand = spawn_settled(cfg);
        let est = estimate_object(&mut hand, "kitchen").expect("depth camera saw object");
        let (prof_name, params) = match store.match_shape(est, 0.70) {
            Some((p, d)) => (format!("{} (d={d:.2})", p.name), p.params),
            None => ("BASELINE (no match)".to_string(), SkillParams::baseline()),
        };

        let film_tile = out_grid.is_some() && id != "D";
        let title = if id == "E" {
            "ZERO-SHOT: UNSEEN MUG".to_string()
        } else {
            format!("MEMORY: {label}")
        };
        let spec = FilmSpec {
            camera: "closeup",
            width: 320,
            height: 240,
            title: &title,
            subtitle: &prof_name,
            stripe_rgb: [50, 200, 95],
        };
        let mut rec = run_attempt(&mut hand, est, params, film_tile.then_some(&spec));
        let r = &rec.report;
        let ok = r.eval_true_lift_m > 0.05 && !r.slipped;
        println!(
            "  {id} {:<24} matched {:<26} -> {} (true_lift={:.1} cm, depth_lift={:.1} cm, tilt={:.1} deg)",
            label,
            prof_name,
            if ok { "PASS" } else { "FAIL" },
            r.eval_true_lift_m * 100.0,
            r.depth_lift_m * 100.0,
            r.eval_true_tilt_deg
        );
        if film_tile {
            let stripe = if ok { [50, 200, 95] } else { [225, 65, 65] };
            let sub = format!(
                "{} | +{:.1}CM | LIM {}",
                if ok { "PASS" } else { "FAIL" },
                r.eval_true_lift_m * 100.0,
                params.current_limit
            );
            for f in &mut rec.frames {
                stamp_hud(f, 320, 240, stripe, &title, &sub);
            }
            grid_clips.push(rec.frames);
        }
    }

    if let Some(path) = out_grid
        && grid_clips.len() == 4
    {
        let n = grid_clips.iter().map(Vec::len).max().unwrap_or(0);
        let (w, h) = (640usize, 480usize);
        let mut combined = Vec::with_capacity(n);
        for i in 0..n {
            let mut pic = vec![0u8; w * h * 3];
            for (k, clip) in grid_clips.iter().enumerate() {
                let Some(tile) = clip.get(i).or(clip.last()) else {
                    continue;
                };
                let (left, top) = ((k % 2) * 320, (k / 2) * 240);
                for row in 0..240 {
                    let src = row * 320 * 3;
                    let dst = ((top + row) * w + left) * 3;
                    pic[dst..dst + 320 * 3].copy_from_slice(&tile[src..src + 320 * 3]);
                }
            }
            combined.push(pic);
        }
        save_mp4(&combined, w as u32, h as u32, VIDEO_FPS, Path::new(path));
        println!("Saved 2x2 non-forgetting grid to {path}");
    }
}

fn append_episode(
    id: &str,
    mode: &str,
    est: DepthEstimate,
    r: &morpheus_simulation::wake_sleep::AttemptReport,
) {
    let path = PathBuf::from(EPISODES_PATH);
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    let mut f = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)
        .expect("could not open episodes.jsonl");
    writeln!(
        f,
        "{{\"id\":\"{id}\",\"mode\":\"{mode}\",\"depth_r_mm\":{:.1},\"depth_h_mm\":{:.1},\"limit\":{},\"height_frac\":{:.2},\"radial_m\":{:.4},\"thumb_s\":{:.2},\"tilt_deg\":{:.1},\"contacts\":{},\"slipped\":{},\"depth_lift_cm\":{:.1},\"sensory_ok\":{}}}",
        est.radius * 1000.0,
        est.height * 1000.0,
        r.params.current_limit,
        r.params.height_frac,
        r.params.radial_offset_m,
        r.params.thumb_delay_s,
        r.params.palm_tilt_deg,
        r.contacts(),
        r.slipped,
        r.depth_lift_m * 100.0,
        r.sensory_success()
    )
    .unwrap();
}

/// Logs ground-truth evaluation metrics to a separate file never read by the learner.
fn append_eval(
    id: &str,
    mode: &str,
    r: &morpheus_simulation::wake_sleep::AttemptReport,
) {
    let path = PathBuf::from(EVAL_PATH);
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    let mut f = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&path)
        .expect("could not open eval.jsonl");
    writeln!(
        f,
        "{{\"id\":\"{id}\",\"mode\":\"{mode}\",\"limit\":{},\"true_lift_cm\":{:.1},\"true_tilt_deg\":{:.1}}}",
        r.params.current_limit,
        r.eval_true_lift_m * 100.0,
        r.eval_true_tilt_deg
    )
    .unwrap();
}
