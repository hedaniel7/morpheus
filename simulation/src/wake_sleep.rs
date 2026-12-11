//! Generaloid-style Wake-Sleep grasping primitives, telemetry, HUD stamping,
//! and versioned shape-profile memory.
//!
//! Main flow:
//! 1. `depth::estimate_object` -> `DepthEstimate` (no ground-truth pose).
//! 2. `run_attempt(hand, estimate, params, film)` -> `AttemptReport`
//!    (runs identically on real scanned Wake scenes and coarse Dream cylinders).
//! 3. `ProfileStore` stores one learned profile per object shape in plain JSON,
//!    so learning a new object never overwrites an earlier profile.

use std::path::Path;

use morpheus_servo::Params;
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;

use crate::depth::{DepthEstimate, estimate_object};
use crate::film::stamp_hud;
use crate::scene::{closing, opening};
use crate::{Hand, RIGHT_HAND, SPOOL_RADIUS};

/// Base wrist orientation from `scene_kitchen.xml` (fingers +x, palm +y, index-pinky +z).
const BASE_WRIST_QUAT: [f64; 4] = [0.696_364, -0.696_364, -0.122_788, 0.122_788];

/// Hard safety limits on skill parameters (immutable; learned profiles and LLM
/// proposals are always clamped inside these bounds).
pub const LIMIT_RANGE: (u16, u16) = (350, 950);
pub const HEIGHT_FRAC_RANGE: (f64, f64) = (0.15, 0.85);
pub const RADIAL_OFFSET_RANGE: (f64, f64) = (-0.025, 0.025);
pub const THUMB_DELAY_RANGE: (f64, f64) = (0.0, 0.50);
pub const PALM_TILT_RANGE: (f64, f64) = (-5.0, 75.0);

/// Bounded, human-meaningful knobs that an active learner (LLM or optimizer)
/// can tune between attempts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkillParams {
    /// Servo current limit during grasp and lift (350..=950).
    pub current_limit: u16,
    /// Target grasp height as a fraction of depth-estimated object height (0.15..=0.85).
    pub height_frac: f64,
    /// Shift of the palm closer (+) or farther (-) along the approach axis, in m.
    pub radial_offset_m: f64,
    /// Delay of thumb flexion after the four fingers start closing, in s.
    pub thumb_delay_s: f64,
    /// Roll of the palm downward toward the table, in degrees (0 = side grasp, 60 = top-down).
    pub palm_tilt_deg: f64,
}

impl SkillParams {
    /// Gentle, general-purpose starting baseline (starts light so heavy or
    /// short objects produce informative first-attempt failures).
    pub fn baseline() -> Self {
        Self {
            current_limit: 400,
            height_frac: 0.55,
            radial_offset_m: 0.0,
            thumb_delay_s: 0.15,
            palm_tilt_deg: 0.0,
        }
    }

    /// Enforces immutable safety bounds.
    pub fn clamped(self) -> Self {
        Self {
            current_limit: self.current_limit.clamp(LIMIT_RANGE.0, LIMIT_RANGE.1),
            height_frac: self
                .height_frac
                .clamp(HEIGHT_FRAC_RANGE.0, HEIGHT_FRAC_RANGE.1),
            radial_offset_m: self
                .radial_offset_m
                .clamp(RADIAL_OFFSET_RANGE.0, RADIAL_OFFSET_RANGE.1),
            thumb_delay_s: self
                .thumb_delay_s
                .clamp(THUMB_DELAY_RANGE.0, THUMB_DELAY_RANGE.1),
            palm_tilt_deg: self
                .palm_tilt_deg
                .clamp(PALM_TILT_RANGE.0, PALM_TILT_RANGE.1),
        }
    }
}

/// Telemetry from one attempt. Sensory fields come strictly from servo readings
/// and the depth camera; `eval_*` fields exist only for offline evaluation.
#[derive(Debug, Clone)]
pub struct AttemptReport {
    pub params: SkillParams,
    /// Fraction closed [0..1] of `[index, middle, ring, pinky]` right before lift.
    pub closed_before_lift: [f64; 4],
    /// Fraction closed [0..1] of `[index, middle, ring, pinky]` after lifting.
    pub closed_after_lift: [f64; 4],
    /// Raw servo currents of `[index, middle, ring, pinky]` right before lift.
    pub currents_before_lift: [i16; 4],
    /// Which fingers stopped short of full closure (indicating contact).
    pub finger_contact: [bool; 4],
    /// True if fingers advanced substantially during lift or fewer than 2 contacted.
    pub slipped: bool,
    /// Estimated mean cable tension of contacting fingers from motor current, in N.
    pub estimated_tension_n: f64,
    /// Lift height measured purely by comparing depth camera height after vs before, in m.
    pub depth_lift_m: f64,
    /// Ground-truth lift (for evaluation & unit tests only, never used by the learner).
    pub eval_true_lift_m: f64,
    /// Ground-truth tilt at end of lift, in degrees (for evaluation only).
    pub eval_true_tilt_deg: f64,
}

impl AttemptReport {
    /// Number of fingers that reported contact before lift.
    pub fn contacts(&self) -> usize {
        self.finger_contact.iter().filter(|&&c| c).count()
    }

    /// Sensory verdict: at least 2 fingers held without slipping, and depth
    /// confirms the object rose off the counter.
    pub fn sensory_success(&self) -> bool {
        !self.slipped && self.contacts() >= 2 && self.depth_lift_m > 0.04
    }
}

/// Optional offscreen recording configuration for [`run_attempt`].
pub struct FilmSpec<'a> {
    pub camera: &'a str,
    pub width: u32,
    pub height: u32,
    /// Banner text line 1 (top of frame).
    pub title: &'a str,
    /// Banner text line 2 (under title).
    pub subtitle: &'a str,
    /// Accent color `[r, g, b]` for the top status stripe.
    pub stripe_rgb: [u8; 3],
}

/// Recorded RGB frames (each `width * height * 3` bytes) plus 3 key frames
/// (`[approach, grasp, lift]`) for visual diagnosis.
pub struct RecordedAttempt {
    pub report: AttemptReport,
    pub frames: Vec<Vec<u8>>,
    pub key_frames: [Vec<u8>; 3],
    pub width: u32,
    pub height: u32,
}

/// Runs one bounded grasp-and-lift attempt using ONLY `estimate` (from the
/// depth camera) and servo feedback — never reading ground-truth object pose
/// for control.
pub fn run_attempt(
    hand: &mut Hand,
    estimate: DepthEstimate,
    raw_params: SkillParams,
    film: Option<&FilmSpec<'_>>,
) -> RecordedAttempt {
    let params = raw_params.clamped();
    let dt = hand.timestep();
    let start_pos = hand.data().mocap_pos()[0];
    let true_start_z = hand.object_position().map_or(0.0, |p| p[2]);

    let grasp_quat = tilted_wrist_quat(params.palm_tilt_deg);
    let grasp_pos = grasp_wrist_pos(estimate, params);
    let lift_pos = [grasp_pos[0], grasp_pos[1], grasp_pos[2] + 0.14];

    // Optional offscreen renderer (reused across all frames of this attempt).
    let (mut renderer, width, height) = match film {
        Some(spec) => {
            let model = hand.data().model();
            let cam_id = model
                .name_to_id(MjtObjBase::mjOBJ_CAMERA, spec.camera)
                .unwrap_or_else(|| panic!("scene has no camera '{}'", spec.camera));
            let r = MjRenderer::builder()
                .width(spec.width)
                .height(spec.height)
                .num_visual_internal_geom(500)
                .rgb(true)
                .depth(false)
                .camera(MjvCamera::new_fixed(cam_id))
                .build(model)
                .expect("could not initialize offscreen RGB renderer");
            (Some(r), spec.width, spec.height)
        }
        None => (None, 0, 0),
    };

    // Phase timing (total 3.2 s):
    // 0.0..0.8 s  approach smoothly while rotating to palm_tilt_deg
    // 0.8..1.8 s  close 4 fingers (thumb follows after thumb_delay_s)
    // 1.8..2.8 s  lift smoothly by +14 cm
    // 2.8..3.2 s  hold steady and check slip
    let total_steps = (3.2 / dt).round() as usize;
    let step_close = (0.8 / dt).round() as usize;
    let step_thumb = ((0.8 + params.thumb_delay_s) / dt).round() as usize;
    let step_hold = (1.8 / dt).round() as usize;
    let frame_stride = (0.10 / dt).round() as usize; // 10 fps sim-time

    let mut frames = Vec::new();
    let mut key_frames = [Vec::new(), Vec::new(), Vec::new()];
    let mut closed_before = [0.0; 4];
    let mut currents_before = [0i16; 4];

    for step in 0..total_steps {
        let t = step as f64 * dt;
        let (pos, quat) = if t < 0.8 {
            let u = smoothstep(t / 0.8);
            (
                lerp3(start_pos, grasp_pos, u),
                tilted_wrist_quat(params.palm_tilt_deg * u),
            )
        } else if t < 1.8 {
            (grasp_pos, grasp_quat)
        } else if t < 2.8 {
            let u = smoothstep((t - 1.8) / 1.0);
            (lerp3(grasp_pos, lift_pos, u), grasp_quat)
        } else {
            (lift_pos, grasp_quat)
        };
        hand.set_wrist(pos, quat);

        if step == 0 {
            // Pre-abduct thumb across so it is ready to oppose the fingers.
            hand.command(0, closing(0, params.current_limit));
            for c in 1..7 {
                hand.command(c, opening(c, params.current_limit));
            }
        }
        if step == step_close {
            for c in 3..7 {
                hand.command(c, closing(c, params.current_limit));
            }
        }
        if step == step_thumb {
            hand.command(1, closing(1, params.current_limit));
            hand.command(2, closing(2, params.current_limit));
        }

        hand.step();

        if step == step_hold {
            closed_before = finger_closed_fractions(hand);
            currents_before = [3, 4, 5, 6].map(|c| hand.readings(c).current);
        }

        if let (Some(r), Some(spec)) = (renderer.as_mut(), film)
            && step.is_multiple_of(frame_stride)
        {
            r.sync_data(hand.data_mut()).unwrap();
            r.render().unwrap();
            let mut rgb = r.rgb_flat().unwrap().to_vec();
            stamp_hud(
                &mut rgb,
                spec.width as usize,
                spec.height as usize,
                spec.stripe_rgb,
                spec.title,
                spec.subtitle,
            );
            if step == (0.7 / dt).round() as usize {
                key_frames[0] = rgb.clone();
            } else if step == step_hold {
                key_frames[1] = rgb.clone();
            } else if step == (3.0 / dt).round() as usize {
                key_frames[2] = rgb.clone();
            }
            frames.push(rgb);
        }
    }

    // Free RGB renderer before taking the post-lift depth camera snapshot
    // (avoids two OpenGL contexts active on the same thread).
    drop(renderer);

    let closed_after = finger_closed_fractions(hand);
    // A finger in contact stops meaningfully short of full empty closure (< 0.88)
    // or carries substantial holding current (> 300 raw units).
    let finger_contact = std::array::from_fn(|i| {
        closed_before[i] < 0.88 && currents_before[i].unsigned_abs() > 260
    });
    let contact_count = finger_contact.iter().filter(|&&c| c).count();
    // Require at least 2 contacting fingers to hold steady during lift (a single
    // edge finger settling off a tapered cup base does not mean the object dropped).
    let held_fingers = (0..4)
        .filter(|&i| finger_contact[i] && (closed_after[i] - closed_before[i]) <= 0.15)
        .count();
    let slipped = contact_count < 2 || held_fingers < 2;

    let estimated_tension_n = mean_cable_tension_n(&currents_before, &finger_contact);

    // Pure depth-camera lift check (no ground truth): did the visible top of
    // the object rise above its initial depth-measured height?
    let post_depth = estimate_object(hand, "kitchen");
    let depth_lift_m = match post_depth {
        Some(after) => (after.height - estimate.height).max(0.0),
        None => 0.0,
    };

    let eval_true_lift_m = hand.object_position().map_or(0.0, |p| p[2] - true_start_z);
    let eval_true_tilt_deg = hand.object_tilt_deg().unwrap_or(0.0);

    let report = AttemptReport {
        params,
        closed_before_lift: closed_before,
        closed_after_lift: closed_after,
        currents_before_lift: currents_before,
        finger_contact,
        slipped,
        estimated_tension_n,
        depth_lift_m,
        eval_true_lift_m,
        eval_true_tilt_deg,
    };

    RecordedAttempt {
        report,
        frames,
        key_frames,
        width,
        height,
    }
}

/// Computes the wrist grasp target purely from `DepthEstimate` and `SkillParams`.
fn grasp_wrist_pos(est: DepthEstimate, params: SkillParams) -> [f64; 3] {
    let tilt = params.palm_tilt_deg.to_radians();
    // At tilt = 0, palm faces +y; rolling around -x tilts the palm downward (-z).
    let palm_normal = [0.0, tilt.cos(), -tilt.sin()];
    let standoff = (est.radius + 0.026 - params.radial_offset_m).max(0.025);

    // Wrist sits ~100 mm behind palm center along -x (fingers point +x).
    let grasp_x = est.center[0] - 0.100;
    let grasp_y = est.center[1] - standoff * palm_normal[1];
    // Desired contact point on the object lies at height_frac * est.height;
    // when tilted down, lift the wrist along -palm_normal_z (+z) so the palm
    // approaches cleanly from above without hitting the counter.
    let target_z = params.height_frac * est.height;
    let grasp_z = (target_z + 0.015 - standoff * palm_normal[2]).max(0.052);
    [grasp_x, grasp_y, grasp_z]
}

fn tilted_wrist_quat(palm_tilt_deg: f64) -> [f64; 4] {
    let half = -0.5 * palm_tilt_deg.to_radians();
    let rot_x = [half.cos(), half.sin(), 0.0, 0.0];
    qmul(rot_x, BASE_WRIST_QUAT)
}

fn qmul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn finger_closed_fractions(hand: &Hand) -> [f64; 4] {
    [3, 4, 5, 6].map(|c| {
        let info = RIGHT_HAND[c];
        let pos = f64::from(hand.readings(c).position);
        let frac = (pos - f64::from(info.extend)) / f64::from(info.grasp - info.extend);
        frac.clamp(0.0, 1.0)
    })
}

/// Estimates mean cable tension in N for the contacting fingers from servo current.
fn mean_cable_tension_n(currents: &[i16; 4], contact: &[bool; 4]) -> f64 {
    let servo = Params::default();
    let kt = servo.torque_constant();
    let mut sum = 0.0;
    let mut count = 0usize;
    for i in 0..4 {
        if contact[i] {
            let torque = f64::from(currents[i].unsigned_abs()) * kt;
            sum += torque / SPOOL_RADIUS;
            count += 1;
        }
    }
    if count == 0 {
        0.0
    } else {
        sum / count as f64
    }
}

fn smoothstep(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn lerp3(a: [f64; 3], b: [f64; 3], u: f64) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * u)
}

// ---------------------------------------------------------------------------
// Versioned profile memory (Generaloid `PROFILES.md` + Sleep-Paper)
// ---------------------------------------------------------------------------

/// Coarse shape signature computed purely from `DepthEstimate`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShapeSignature {
    pub radius_mm: f64,
    pub height_mm: f64,
}

impl ShapeSignature {
    pub fn from_estimate(est: DepthEstimate) -> Self {
        Self {
            radius_mm: est.radius * 1000.0,
            height_mm: est.height * 1000.0,
        }
    }

    /// Relative Euclidean distance in `(radius, height)` space.
    pub fn distance(self, other: Self) -> f64 {
        let dr = (self.radius_mm - other.radius_mm) / 25.0;
        let dh = (self.height_mm - other.height_mm) / 40.0;
        (dr * dr + dh * dh).sqrt()
    }
}

/// One learned object profile stored without overwriting profiles for other shapes.
#[derive(Debug, Clone, PartialEq)]
pub struct LearnedProfile {
    pub name: String,
    pub shape: ShapeSignature,
    pub params: SkillParams,
    pub attempts: usize,
    pub lesson: String,
}

/// Collection of learned object profiles persisted as plain human-readable JSON.
#[derive(Debug, Default, Clone)]
pub struct ProfileStore {
    pub profiles: Vec<LearnedProfile>,
}

impl ProfileStore {
    /// Loads profiles from `path` (returns an empty store if the file does not exist).
    pub fn load(path: &Path) -> Self {
        let Ok(text) = std::fs::read_to_string(path) else {
            return Self::default();
        };
        let mut profiles = Vec::new();
        for block in text.split('{').skip(1) {
            let Some(end) = block.find('}') else {
                continue;
            };
            let body = &block[..end];
            let Some(name) = json_str(body, "name") else {
                continue;
            };
            let Some(radius_mm) = json_num(body, "radius_mm") else {
                continue;
            };
            let Some(height_mm) = json_num(body, "height_mm") else {
                continue;
            };
            let Some(current_limit) = json_num(body, "current_limit") else {
                continue;
            };
            let Some(height_frac) = json_num(body, "height_frac") else {
                continue;
            };
            let Some(radial_offset_m) = json_num(body, "radial_offset_m") else {
                continue;
            };
            let Some(thumb_delay_s) = json_num(body, "thumb_delay_s") else {
                continue;
            };
            let Some(palm_tilt_deg) = json_num(body, "palm_tilt_deg") else {
                continue;
            };
            let attempts = json_num(body, "attempts").unwrap_or(1.0).round() as usize;
            let lesson = json_str(body, "lesson").unwrap_or_default();
            profiles.push(LearnedProfile {
                name,
                shape: ShapeSignature {
                    radius_mm,
                    height_mm,
                },
                params: SkillParams {
                    current_limit: current_limit.round() as u16,
                    height_frac,
                    radial_offset_m,
                    thumb_delay_s,
                    palm_tilt_deg,
                }
                .clamped(),
                attempts,
                lesson,
            });
        }
        Self { profiles }
    }

    /// Saves all profiles to `path` as clean, inspectable JSON.
    pub fn save(&self, path: &Path) {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).expect("could not create profiles directory");
        }
        let mut out = String::from("[\n");
        for (i, p) in self.profiles.iter().enumerate() {
            let comma = if i + 1 < self.profiles.len() { "," } else { "" };
            let lesson = p.lesson.replace('"', "'");
            out.push_str(&format!(
                "  {{\n    \"name\": \"{}\",\n    \"radius_mm\": {:.1},\n    \"height_mm\": {:.1},\n    \"current_limit\": {},\n    \"height_frac\": {:.3},\n    \"radial_offset_m\": {:.4},\n    \"thumb_delay_s\": {:.3},\n    \"palm_tilt_deg\": {:.1},\n    \"attempts\": {},\n    \"lesson\": \"{}\"\n  }}{}\n",
                p.name,
                p.shape.radius_mm,
                p.shape.height_mm,
                p.params.current_limit,
                p.params.height_frac,
                p.params.radial_offset_m,
                p.params.thumb_delay_s,
                p.params.palm_tilt_deg,
                p.attempts,
                lesson,
                comma
            ));
        }
        out.push_str("]\n");
        std::fs::write(path, out).expect("could not write profiles file");
    }

    /// Inserts a new profile or updates an existing one with the same `name`,
    /// leaving all other object profiles untouched (no forgetting).
    pub fn upsert(&mut self, profile: LearnedProfile) {
        if let Some(existing) = self.profiles.iter_mut().find(|p| p.name == profile.name) {
            *existing = profile;
        } else {
            self.profiles.push(profile);
        }
    }

    /// Finds the closest learned profile matching `estimate` within `max_dist`.
    pub fn match_shape(&self, estimate: DepthEstimate, max_dist: f64) -> Option<(&LearnedProfile, f64)> {
        let sig = ShapeSignature::from_estimate(estimate);
        self.profiles
            .iter()
            .map(|p| (p, p.shape.distance(sig)))
            .filter(|(_, d)| *d <= max_dist)
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
}

fn json_str(body: &str, key: &str) -> Option<String> {
    let needle = format!("\"{key}\": \"");
    let rest = body.split_once(&needle)?.1;
    Some(rest.split_once('"')?.0.to_string())
}

fn json_num(body: &str, key: &str) -> Option<f64> {
    let needle = format!("\"{key}\": ");
    let rest = body.split_once(&needle)?.1;
    let token = rest.split([',', '\n', ' ']).next()?;
    token.parse::<f64>().ok()
}
