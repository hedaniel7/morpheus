//! Wake, dream, wake: the hand fails to lift a mug whose mass and friction
//! it does not know, works out what the mug might be, practises in imagined
//! worlds, and tries again.
//!
//! The imagined worlds know only what the depth camera saw: a cylinder of
//! the measured position and size, without the handle.
//!
//! ```sh
//! cargo run --release --example dream_demo                 # 1.5 kg, friction 0.3
//! cargo run --release --example dream_demo -- --view       # watch both wake attempts
//! cargo run --release --example dream_demo -- 0.8 0.2      # another hidden mug
//! cargo run --release --example dream_demo -- --film dream.mp4   # film every scene
//! ```

use morpheus_control::dream::{self, Hypothesis};
use std::io::Write;
use std::process::{Command as Process, Stdio};
use std::time::Duration;

use morpheus_control::signals::{Baseline, ForceModel};
use morpheus_control::skill::{self, Attempt, PickParams};
use morpheus_simulation::depth::{DepthEstimate, dream_world, estimate_object};
use morpheus_simulation::scene::{PickObject, pick_hand_with};
use morpheus_simulation::sim_hand::SimHand;
use mujoco_rs::viewer::MjViewer;

/// Masses and frictions the hand considers possible for a mug.
const MASSES: [f64; 5] = [0.2, 0.5, 0.9, 1.4, 2.0];
const FRICTIONS: [f64; 5] = [0.15, 0.25, 0.4, 0.6, 0.8];

/// How many explanations survive "understand".
const HYPOTHESES: usize = 6;

/// Dream rounds; each tries 16 grasps in every surviving world.
const ROUNDS: usize = 6;

fn mug(mass: f64, friction: f64) -> SimHand {
    SimHand::new(pick_hand_with(PickObject::Mug { mass, friction }))
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let view = args.iter().any(|a| a == "--view");
    let film_path = args
        .iter()
        .position(|a| a == "--film")
        .map(|i| args.get(i + 1).expect("--film needs a file name").clone());
    let numbers: Vec<f64> = args.iter().filter_map(|a| a.parse().ok()).collect();
    let (mass, friction) = (
        numbers.first().copied().unwrap_or(1.5),
        numbers.get(1).copied().unwrap_or(0.3),
    );

    let start = PickParams::default();
    let baseline = skill::calibrate(&mut mug(0.2, 0.8), start.current_limit, [-0.1, 0.0, 0.0]);

    // Look before touching: the depth camera measures where the mug is and
    // how big it is. Mass and friction stay unknown.
    let seen = in_own_thread(|| estimate_object(mug(mass, friction).sim_mut(), "pick"))
        .expect("the camera sees the mug");
    println!(
        "Look: a cylinder at ({:.3}, {:.3}) m, radius {:.1} mm, height {:.1} mm",
        seen.center[0],
        seen.center[1],
        seen.radius * 1000.0,
        seen.height * 1000.0
    );

    // Awake: the real world, where the hand does not know mass and friction.
    // A program can open only one window, so the first attempt opens it and
    // the second one takes it over.
    println!("\nAwake, attempt 1 (hidden mug: {mass} kg, friction {friction})");
    let mut hand = mug(mass, friction);
    if view {
        hand = hand.with_viewer();
    }
    let first = attempt(&mut hand, &start, &baseline);
    let mut window = hand.take_viewer();

    // Understand and dream in the background; the window stays responsive.
    // The imagined mug is built only from what the camera saw.
    let imagine = |h: Hypothesis| SimHand::new(dream_world(seen, h.mass, h.friction));
    let (hypotheses, rounds) = while_window_waits(&mut window, || {
        let candidates: Vec<Hypothesis> = MASSES
            .iter()
            .flat_map(|&mass| {
                FRICTIONS
                    .iter()
                    .map(move |&friction| Hypothesis { mass, friction })
            })
            .collect();
        let hypotheses =
            dream::understand(&imagine, &first, &start, &baseline, &candidates, HYPOTHESES);
        println!("\nUnderstand: the mug might be");
        for h in &hypotheses {
            println!("  {:.1} kg, friction {:.2}", h.mass, h.friction);
        }

        println!(
            "\nDream ({ROUNDS} rounds, 16 grasps in {} worlds each)",
            hypotheses.len()
        );
        let rounds = dream::dream(&imagine, &hypotheses, &start, &baseline, ROUNDS, 7);
        for (i, round) in rounds.iter().enumerate() {
            println!(
                "  round {}: lifts {:>5.1} cm on average   ({})",
                i + 1,
                round.average_lift * 100.0,
                dream::describe(&round.params)
            );
        }
        (hypotheses, rounds)
    });
    let dreamed = rounds.last().expect("at least one round").params;

    println!("\nAwake, attempt 2 with the dreamed grasp");
    let mut hand = mug(mass, friction);
    if let Some(window) = window {
        hand = hand.with_existing_viewer(window);
    }
    attempt(&mut hand, &dreamed, &baseline);
    while hand.viewer_open() {
        morpheus_control::Hand::tick(&mut hand);
    }

    if let Some(path) = film_path {
        // A few representative scenes once more, filmed. The simulation is
        // deterministic, so these are the same grasps the hand tried: the
        // first attempt replayed in the worlds that explain it, then each
        // round's best grasp in those worlds.
        let mut chapters = vec![("awake, attempt 1".to_string(), vec![(World::Awake, start)])];
        chapters.push((
            "understand: the worlds that explain attempt 1".to_string(),
            hypotheses
                .iter()
                .map(|&h| (World::Imagined(h), start))
                .collect(),
        ));
        for (i, round) in rounds.iter().enumerate() {
            let best = round.params;
            let scenes = hypotheses
                .iter()
                .map(|&h| (World::Imagined(h), best))
                .collect();
            chapters.push((format!("dream round {}: its best grasp", i + 1), scenes));
        }
        chapters.push((
            "awake, attempt 2".to_string(),
            vec![(World::Awake, dreamed)],
        ));

        let film = Film {
            mass,
            friction,
            seen,
            baseline,
        };
        film.make(&path, &chapters);
    }
}

fn attempt(hand: &mut SimHand, params: &PickParams, baseline: &Baseline) -> Attempt {
    let result = skill::pick(hand, params, baseline, &ForceModel::default());
    println!(
        "  lifted {:.1} cm, servos sense {}",
        result.lifted * 100.0,
        if result.held() {
            "a hold"
        } else if result.missed() {
            "nothing"
        } else {
            "slipping"
        }
    );
    result
}

/// Runs `work` in the background and keeps the window drawn meanwhile, so
/// the desktop does not report it as frozen.
fn while_window_waits<T: Send>(
    window: &mut Option<MjViewer>,
    work: impl FnOnce() -> T + Send,
) -> T {
    std::thread::scope(|scope| {
        let job = scope.spawn(work);
        while !job.is_finished() {
            if let Some(window) = window.as_mut().filter(|w| w.running()) {
                window.render().expect("viewer render failed");
            }
            std::thread::sleep(Duration::from_millis(30));
        }
        job.join().expect("the dream thread panicked")
    })
}

/// Runs `work` in a thread of its own. The depth camera's OpenGL context
/// stays bound to the thread that made it; ending the thread frees the main
/// thread for the viewer window.
fn in_own_thread<T: Send>(work: impl FnOnce() -> T + Send) -> T {
    std::thread::scope(|scope| scope.spawn(work).join().expect("the thread panicked"))
}

/// Where a filmed scene happens.
#[derive(Clone, Copy)]
enum World {
    /// The real mug, mass and friction hidden from the hand.
    Awake,
    /// A mug built from what the camera saw, with a guessed mass and friction.
    Imagined(Hypothesis),
}

/// Size of one filmed scene, and how many fit next to and above each other.
const TILE: (usize, usize) = (320, 240);
const GRID: (usize, usize) = (3, 2);

/// The scenes are filmed at 20 pictures per simulated second, and played at
/// the same rate: real time.
const VIDEO_FPS: usize = 20;

/// What is needed to film any scene of the demo again.
struct Film {
    mass: f64,
    friction: f64,
    seen: DepthEstimate,
    baseline: Baseline,
}

impl Film {
    /// Films every scene of every chapter, six at a time side by side, into
    /// an MP4 at `path`, and prints when each chapter starts.
    fn make(&self, path: &str, chapters: &[(String, Vec<(World, PickParams)>)]) {
        let (width, height) = (TILE.0 * GRID.0, TILE.1 * GRID.1);
        let mut ffmpeg = Process::new("ffmpeg")
            .args([
                "-y",
                "-loglevel",
                "error",
                "-f",
                "rawvideo",
                "-pixel_format",
                "rgb24",
            ])
            .args(["-video_size", &format!("{width}x{height}")])
            .args(["-framerate", &VIDEO_FPS.to_string(), "-i", "-"])
            .args(["-c:v", "libx264", "-pix_fmt", "yuv420p", path])
            .stdin(Stdio::piped())
            .spawn()
            .expect("could not start ffmpeg");
        let mut video = ffmpeg.stdin.take().expect("ffmpeg takes pictures on stdin");

        let total: usize = chapters.iter().map(|(_, scenes)| scenes.len()).sum();
        println!("\nFilming {total} scenes into {path}:");
        let mut frames_written = 0;
        for (name, scenes) in chapters {
            let seconds = frames_written / VIDEO_FPS;
            println!(
                "  {:>2}:{:02}  {name} ({} scenes)",
                seconds / 60,
                seconds % 60,
                scenes.len()
            );
            for six in scenes.chunks(GRID.0 * GRID.1) {
                let clips: Vec<Vec<Vec<u8>>> = std::thread::scope(|scope| {
                    let jobs: Vec<_> = six
                        .iter()
                        .map(|&(world, params)| scope.spawn(move || self.scene(world, &params)))
                        .collect();
                    jobs.into_iter()
                        .map(|job| job.join().expect("a filming thread panicked"))
                        .collect()
                });
                for picture in tiles(&clips, width, height) {
                    video
                        .write_all(&picture)
                        .expect("ffmpeg stopped taking pictures");
                    frames_written += 1;
                }
            }
        }
        drop(video);
        ffmpeg.wait().expect("ffmpeg did not finish");
        println!("Done: {path}");
    }

    /// Runs one grasp in one world and returns its pictures.
    fn scene(&self, world: World, params: &PickParams) -> Vec<Vec<u8>> {
        let (w, h) = (TILE.0 as u32, TILE.1 as u32);
        let mut hand = match world {
            World::Awake => mug(self.mass, self.friction).filmed("pick", w, h),
            World::Imagined(guess) => {
                SimHand::new(dream_world(self.seen, guess.mass, guess.friction))
                    .filmed("kitchen", w, h)
            }
        };
        skill::pick(&mut hand, params, &self.baseline, &ForceModel::default());
        hand.take_frames()
    }
}

/// Puts up to six clips side by side, picture by picture. A clip that has
/// ended keeps showing its last picture; empty tiles stay black.
fn tiles(clips: &[Vec<Vec<u8>>], width: usize, height: usize) -> Vec<Vec<u8>> {
    let length = clips.iter().map(Vec::len).max().unwrap_or(0);
    (0..length)
        .map(|i| {
            let mut picture = vec![0u8; width * height * 3];
            for (k, clip) in clips.iter().enumerate() {
                let Some(tile) = clip.get(i).or(clip.last()) else {
                    continue;
                };
                let (left, top) = ((k % GRID.0) * TILE.0, (k / GRID.0) * TILE.1);
                for row in 0..TILE.1 {
                    let from = row * TILE.0 * 3;
                    let to = ((top + row) * width + left) * 3;
                    picture[to..to + TILE.0 * 3].copy_from_slice(&tile[from..from + TILE.0 * 3]);
                }
            }
            picture
        })
        .collect()
}
