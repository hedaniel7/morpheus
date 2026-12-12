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
use serde::{Deserialize, Serialize};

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
pub const WRIST_PITCH_RANGE: (f64, f64) = (0.0, 85.0);

/// Bounded, human-meaningful knobs that an active learner (LLM or optimizer)
/// can tune between attempts.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SkillParams {
    /// Servo current limit during grasp and lift (350..=950).
    pub current_limit: u16,
    /// Target grasp height as a fraction of depth-estimated object height (0.15..=0.85).
    pub height_frac: f64,
    /// Shift of the palm closer (+) or farther (-) along the approach axis, in m.
    pub radial_offset_m: f64,
    /// Delay of thumb flexion after the four fingers start closing, in s.
    pub thumb_delay_s: f64,
    /// Roll of the palm downward toward the table around -X, in degrees (0 = side grasp).
    pub palm_tilt_deg: f64,
    /// Pitch of the fingertips downward around +Y, in degrees (0 = horizontal, 75 = top-down pinch).
    #[serde(default)]
    pub wrist_pitch_deg: f64,
    /// Closed-loop proprioceptive slip reflex: starts at `current_limit` and ramps
    /// grip current live during lift if finger encoders sense early slip.
    #[serde(default)]
    pub slip_reflex: bool,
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
            wrist_pitch_deg: 0.0,
            slip_reflex: false,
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
            wrist_pitch_deg: self
                .wrist_pitch_deg
                .clamp(WRIST_PITCH_RANGE.0, WRIST_PITCH_RANGE.1),
            slip_reflex: self.slip_reflex,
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
    /// Peak current limit actually used (equals `params.current_limit` unless
    /// `slip_reflex` boosted grip force live during lift).
    pub final_current_limit: u16,
    /// Number of times the closed-loop slip reflex boosted grip force during lift.
    pub reflex_triggers: usize,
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

    /// Sensory verdict: fingers held without slipping and depth confirms the
    /// object rose meaningfully off the counter (> 6 cm).
    pub fn sensory_success(&self) -> bool {
        let min_contacts = if self.params.wrist_pitch_deg > 20.0 { 1 } else { 2 };
        !self.slipped && self.contacts() >= min_contacts && self.depth_lift_m > 0.06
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

    let grasp_quat = wrist_quat(params.palm_tilt_deg, params.wrist_pitch_deg);
    let grasp_pos = grasp_wrist_pos(estimate, params);
    let hover_pos = [grasp_pos[0], grasp_pos[1], grasp_pos[2] + 0.16];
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

    // Phase timing:
    // 0.0..0.8 s  approach smoothly
    // 0.8..1.8 s  close 4 fingers (thumb follows after thumb_delay_s)
    // If slip_reflex:
    //   1.8..2.2 s  gentle +3 cm test-heft
    //   at 2.2 s    depth + encoder check: if object did not rise with wrist,
    //               dip back down (2.2..2.5 s), boost grip (+450), re-clamp (2.5..2.9 s),
    //               then lift cleanly to +14 cm (2.9..3.9 s) and hold (3.9..4.2 s)
    // Else:
    //   1.8..2.8 s  lift smoothly by +14 cm
    //   2.8..3.2 s  hold steady
    let step_close = (0.8 / dt).round() as usize;
    let step_thumb = ((0.8 + params.thumb_delay_s) / dt).round() as usize;
    let step_hold = (1.8 / dt).round() as usize;
    let step_heft_check = (2.25 / dt).round() as usize;
    let total_steps = ((if params.slip_reflex { 4.6 } else { 3.2 }) / dt).round() as usize;
    let frame_stride = (0.10 / dt).round() as usize; // 10 fps sim-time

    let heft_pos = [grasp_pos[0], grasp_pos[1], grasp_pos[2] + 0.034];
    let mut frames = Vec::new();
    let mut key_frames = [Vec::new(), Vec::new(), Vec::new()];
    let mut closed_before = [0.0; 4];
    let mut currents_before = [0i16; 4];
    let mut active_limit = params.current_limit;
    let mut reflex_triggers = 0usize;
    let mut recovering = false;

    for step in 0..total_steps {
        let t = step as f64 * dt;
        let (pos, quat) = if t < 0.8 {
            if params.wrist_pitch_deg > 20.0 {
                // Top-down pitch approaches over the object first, then descends cleanly.
                if t < 0.45 {
                    let u = smoothstep(t / 0.45);
                    (
                        lerp3(start_pos, hover_pos, u),
                        wrist_quat(params.palm_tilt_deg * u, params.wrist_pitch_deg * u),
                    )
                } else {
                    let u = smoothstep((t - 0.45) / 0.35);
                    (lerp3(hover_pos, grasp_pos, u), grasp_quat)
                }
            } else {
                let u = smoothstep(t / 0.8);
                (
                    lerp3(start_pos, grasp_pos, u),
                    wrist_quat(params.palm_tilt_deg * u, params.wrist_pitch_deg * u),
                )
            }
        } else if t < 1.8 {
            (grasp_pos, grasp_quat)
        } else if params.slip_reflex {
            if t < 2.25 {
                let u = smoothstep((t - 1.8) / 0.40);
                (lerp3(grasp_pos, heft_pos, u), grasp_quat)
            } else if recovering {
                if t < 2.55 {
                    // Dip back down onto the slipped object before boosting grip.
                    let u = smoothstep((t - 2.25) / 0.30);
                    (lerp3(heft_pos, grasp_pos, u), grasp_quat)
                } else if t < 3.35 {
                    (grasp_pos, grasp_quat)
                } else if t < 4.30 {
                    let u = smoothstep((t - 3.35) / 0.95);
                    (lerp3(grasp_pos, lift_pos, u), grasp_quat)
                } else {
                    (lift_pos, grasp_quat)
                }
            } else if t < 3.15 {
                // Test-heft succeeded gently — finish lifting smoothly without boosting!
                let u = smoothstep((t - 2.25) / 0.90);
                (lerp3(heft_pos, lift_pos, u), grasp_quat)
            } else {
                (lift_pos, grasp_quat)
            }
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
            if params.wrist_pitch_deg > 20.0 {
                // Pre-flex thumb into an open C-jaw so it drops cleanly across low rims.
                hand.command(
                    1,
                    morpheus_servo::Command::Position {
                        goal: 2700,
                        speed: 0,
                        acceleration: 0,
                        current_limit: params.current_limit,
                    },
                );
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
        } else if params.slip_reflex && step == step_heft_check {
            // 3.5 cm Test-Heft check (zero ground truth): pure depth camera + servo
            // encoders detect early vertical slip even on straight-walled cylinders.
            let now = finger_closed_fractions(hand);
            let slipped_fingers = (0..4)
                .filter(|&i| now[i] - closed_before[i] > 0.04)
                .count();
            drop(renderer.take());
            let heft_lift = estimate_object(hand, "kitchen")
                .map_or(0.0, |after| (after.height - estimate.height).max(0.0));
            if let Some(spec) = film {
                let model = hand.data().model();
                let cam_id = model
                    .name_to_id(MjtObjBase::mjOBJ_CAMERA, spec.camera)
                    .unwrap();
                renderer = Some(
                    MjRenderer::builder()
                        .width(spec.width)
                        .height(spec.height)
                        .num_visual_internal_geom(500)
                        .rgb(true)
                        .depth(false)
                        .camera(MjvCamera::new_fixed(cam_id))
                        .build(model)
                        .expect("could not re-init RGB renderer after heft check"),
                );
            }
            if (heft_lift < 0.012 || slipped_fingers >= 2) && active_limit < LIMIT_RANGE.1 {
                recovering = true;
                active_limit = (active_limit + 450).min(LIMIT_RANGE.1);
                reflex_triggers += 1;
                // Briefly open while dipping back down so fingers re-wrap cleanly.
                for c in 1..7 {
                    hand.command(c, opening(c, active_limit));
                }
            }
        } else if recovering && step == (2.55 / dt).round() as usize {
            for c in 3..7 {
                hand.command(c, closing(c, active_limit));
            }
        } else if recovering && step == ((2.55 + params.thumb_delay_s) / dt).round() as usize {
            hand.command(1, closing(1, active_limit));
            hand.command(2, closing(2, active_limit));
        } else if recovering && step == (3.35 / dt).round() as usize {
            // Re-lock pre-lift reference after the stronger reflex re-clamp.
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
            let final_key_step = total_steps.saturating_sub((0.2 / dt).round() as usize);
            if step == (0.7 / dt).round() as usize {
                key_frames[0] = rgb.clone();
            } else if step == step_hold {
                key_frames[1] = rgb.clone();
            } else if step == final_key_step {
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
    // Side power grasps need >= 2 steady fingers; top-down rim pinches hook the
    // rim between the opposing thumb and >= 1 finger.
    let min_held = if params.wrist_pitch_deg > 20.0 { 1 } else { 2 };
    let held_fingers = (0..4)
        .filter(|&i| finger_contact[i] && (closed_after[i] - closed_before[i]) <= 0.15)
        .count();
    let slipped = contact_count < min_held || held_fingers < min_held;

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
        final_current_limit: active_limit,
        reflex_triggers,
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

/// Picks one depth-detected object with `raw_params`, lifts it over neighboring
/// clutter, sets it gently onto `place_xy` (at floor height `place_floor_z`),
/// releases, and retracts upward — all inside one continuous [`Hand`] session.
///
/// Calls `on_step(hand, step)` after every physics step so callers can record
/// continuous video across multiple sequential objects without duplicating logic.
pub fn pick_and_place_step(
    hand: &mut Hand,
    estimate: DepthEstimate,
    raw_params: SkillParams,
    place_xy: [f64; 2],
    place_floor_z: f64,
    mut on_step: impl FnMut(&mut Hand, usize),
) {
    let params = raw_params.clamped();
    let dt = hand.timestep();
    let start_pos = hand.data().mocap_pos()[0];

    let mut base_grasp = grasp_wrist_pos(estimate, params);
    // Cap grasp height at 105 mm so tall hourglass jars are gripped at their stable waist.
    base_grasp[2] = base_grasp[2].min(0.105);
    let mut grasp_pos = base_grasp;
    if estimate.height > 0.14 {
        grasp_pos[1] -= 0.010;
    }
    let lift_z = (base_grasp[2] + 0.16).max(0.32);

    // Pre-grasp clearance: tilted palm grasps (short tapered cups) glide diagonally
    // down from (-Y, +Z) to clear the rim cleanly without poking from -X;
    // level grasps clear 14 cm back in -X so fingertips stay past tall jar lids.
    let (pre_high, pre_grasp) = if params.palm_tilt_deg > 5.0 {
        grasp_pos[1] += 0.012;
        grasp_pos[2] = (grasp_pos[2] - 0.006).max(0.052);
        (
            [grasp_pos[0], grasp_pos[1] - 0.07, lift_z],
            [grasp_pos[0], grasp_pos[1] - 0.07, grasp_pos[2] + 0.04],
        )
    } else {
        (
            [grasp_pos[0] - 0.14, grasp_pos[1] - 0.02, lift_z],
            [grasp_pos[0] - 0.14, grasp_pos[1] - 0.02, grasp_pos[2]],
        )
    };
    let lift_pos = [grasp_pos[0], grasp_pos[1], lift_z];

    let dx = place_xy[0] - estimate.center[0];
    let dy = place_xy[1] - estimate.center[1];
    let over_place = [base_grasp[0] + dx, base_grasp[1] + dy, lift_z];
    let place_pos = [
        over_place[0],
        over_place[1],
        base_grasp[2] + place_floor_z + 0.008,
    ];
    // Clean release purely from depth height (zero ground truth):
    // - Tall jars (> 14 cm) have an overhanging lid -> slide -X out of the waist first.
    // - Shorter hollow vessels (<= 14 cm) -> lift +Z/-Y out of the open rim first.
    let pull_back = if estimate.height > 0.14 {
        [place_pos[0] - 0.095, place_pos[1], place_pos[2] + 0.012]
    } else {
        [place_pos[0], place_pos[1] - 0.04, place_pos[2] + 0.09]
    };
    let retract_pos = [pull_back[0], pull_back[1], 0.34];

    let grasp_quat = wrist_quat(params.palm_tilt_deg, params.wrist_pitch_deg);
    let place_quat = wrist_quat(0.0, params.wrist_pitch_deg);

    // Phase timings (7.6 s total per object):
    // 0.0..0.6  transit high to pre_high (clears all clutter)
    // 0.6..1.1  lower clear of object to pre_grasp
    // 1.1..1.9  glide smoothly into grasp_pos
    // 1.9..2.8  close fingers + thumb
    // 2.8..3.6  lift straight up clear of clutter
    // 3.6..4.9  carry over serving tray slot (level palm tilt smoothly)
    // 4.9..5.8  lower gently onto tray floor
    // 5.8..6.4  open fingers & thumb flexion (keep ch 0 abducted)
    // 6.4..7.0  pull clear of placed object's rim/lid
    // 7.0..7.6  retract straight up
    let total_steps = (7.6 / dt).round() as usize;
    let step_close = (1.9 / dt).round() as usize;
    let step_thumb = ((1.9 + params.thumb_delay_s) / dt).round() as usize;
    let step_release = (5.8 / dt).round() as usize;

    for step in 0..total_steps {
        let t = step as f64 * dt;
        let (pos, quat) = if t < 0.6 {
            let u = smoothstep(t / 0.6);
            (
                lerp3(start_pos, pre_high, u),
                wrist_quat(params.palm_tilt_deg * u, params.wrist_pitch_deg * u),
            )
        } else if t < 1.1 {
            let u = smoothstep((t - 0.6) / 0.5);
            (lerp3(pre_high, pre_grasp, u), grasp_quat)
        } else if t < 1.9 {
            let u = smoothstep((t - 1.1) / 0.8);
            (lerp3(pre_grasp, grasp_pos, u), grasp_quat)
        } else if t < 2.8 {
            (grasp_pos, grasp_quat)
        } else if t < 3.6 {
            let u = smoothstep((t - 2.8) / 0.8);
            (lerp3(grasp_pos, lift_pos, u), grasp_quat)
        } else if t < 4.9 {
            let u = smoothstep((t - 3.6) / 1.3);
            (
                lerp3(lift_pos, over_place, u),
                wrist_quat(params.palm_tilt_deg * (1.0 - u), params.wrist_pitch_deg),
            )
        } else if t < 5.8 {
            let u = smoothstep((t - 4.9) / 0.9);
            (lerp3(over_place, place_pos, u), place_quat)
        } else if t < 6.4 {
            (place_pos, place_quat)
        } else if t < 7.0 {
            let u = smoothstep((t - 6.4) / 0.6);
            (lerp3(place_pos, pull_back, u), place_quat)
        } else {
            let u = smoothstep((t - 7.0) / 0.6);
            (lerp3(pull_back, retract_pos, u), place_quat)
        };
        hand.set_wrist(pos, quat);

        if step == 0 {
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
        if step == step_release {
            for c in 1..7 {
                hand.command(c, opening(c, params.current_limit));
            }
        }

        hand.step();
        on_step(hand, step);
    }
}

/// Computes the wrist grasp target purely from `DepthEstimate` and `SkillParams`.
fn grasp_wrist_pos(est: DepthEstimate, params: SkillParams) -> [f64; 3] {
    if params.wrist_pitch_deg > 1.0 {
        // Top-down rim pinch (`quat_y(pitch)` with C-jaw thumb):
        // fingers drop outside the -X rim while thumb drops inside the hollow rim.
        let grasp_x = est.center[0] - 0.025 + params.radial_offset_m;
        let grasp_y = est.center[1] - 0.006;
        let grasp_z = (est.height + 0.088 + 0.040 * params.height_frac).max(0.135);
        return [grasp_x, grasp_y, grasp_z];
    }

    // Side / angled grasp (pitch == 0): palm faces +y, rolled around -x by tilt.
    let tilt = params.palm_tilt_deg.to_radians();
    let standoff = (est.radius + 0.026 - params.radial_offset_m).max(0.015);
    let target_z = params.height_frac * est.height;
    let palm_normal = [0.0, tilt.cos(), -tilt.sin()];
    let grasp_x = est.center[0] - 0.100;
    let grasp_y = est.center[1] - standoff * palm_normal[1];
    let grasp_z = (target_z + 0.015 - standoff * palm_normal[2]).max(0.052);
    [grasp_x, grasp_y, grasp_z]
}

fn wrist_quat(palm_tilt_deg: f64, wrist_pitch_deg: f64) -> [f64; 4] {
    if wrist_pitch_deg > 1.0 {
        // Pure +Y pitch from neutral hand frame: fingers point straight down (-Z),
        // thumb directly opposes index/middle along +X.
        let half_y = 0.5 * wrist_pitch_deg.to_radians();
        return [half_y.cos(), 0.0, half_y.sin(), 0.0];
    }
    let half_x = -0.5 * palm_tilt_deg.to_radians();
    let rot_x = [half_x.cos(), half_x.sin(), 0.0, 0.0];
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
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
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
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LearnedProfile {
    pub name: String,
    #[serde(flatten)]
    pub shape: ShapeSignature,
    #[serde(flatten)]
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
        let mut profiles: Vec<LearnedProfile> =
            serde_json::from_str(&text).expect("invalid learned_profiles.json");
        for p in &mut profiles {
            p.params = p.params.clamped();
        }
        Self { profiles }
    }

    /// Saves all profiles to `path` as clean, inspectable JSON.
    pub fn save(&self, path: &Path) {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).expect("could not create profiles directory");
        }
        let json = serde_json::to_string_pretty(&self.profiles)
            .expect("could not serialize profiles")
            + "\n";
        std::fs::write(path, json).expect("could not write profiles file");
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
