//! The simulated hand as the control code sees it: firmware units, readings
//! every 10 ms, wrist and object position from the physics.

use std::time::{Duration, Instant};

use morpheus_control::{CHANNELS, TICK};
use morpheus_servo::Command;
use mujoco_rs::prelude::*;
use mujoco_rs::renderer::MjRenderer;
use mujoco_rs::viewer::MjViewer;

use crate::{Hand, RIGHT_HAND};

/// A [`Hand`] in the pick scene, driven through [`morpheus_control::Hand`].
pub struct SimHand {
    hand: Hand,
    wrist: [f64; 3],
    wrist_quat: [f64; 4],
    viewer: Option<MjViewer>,
    film: Option<Film>,
}

/// Offscreen camera that keeps a picture every few ticks.
struct Film {
    renderer: MjRenderer,
    frames: Vec<Vec<u8>>,
    ticks: usize,
}

/// Ticks between two filmed pictures: 5 × 10 ms, so 20 pictures per second
/// of simulated time.
const TICKS_PER_FRAME: usize = 5;

impl SimHand {
    /// Wraps a hand built with [`crate::scene::pick_hand_with`].
    pub fn new(hand: Hand) -> Self {
        let wrist = hand.data().mocap_pos()[0];
        let wrist_quat = hand.data().mocap_quat()[0];
        Self {
            hand,
            wrist,
            wrist_quat,
            viewer: None,
            film: None,
        }
    }

    /// Films the hand offscreen through the scene camera `camera`, one RGB
    /// picture of `width` × `height` every 50 ms of simulated time. Works in
    /// any thread, unlike the viewer window.
    ///
    /// # Panics
    /// Panics if the scene has no such camera or rendering fails.
    pub fn filmed(mut self, camera: &str, width: u32, height: u32) -> Self {
        let model = self.hand.data().model();
        let id = model
            .name_to_id(MjtObjBase::mjOBJ_CAMERA, camera)
            .unwrap_or_else(|| panic!("the scene has no camera {camera}"));
        let renderer = MjRenderer::builder()
            .width(width)
            .height(height)
            .num_visual_internal_geom(500)
            .rgb(true)
            .depth(false)
            .camera(MjvCamera::new_fixed(id))
            .build(model)
            .expect("could not start the offscreen camera");
        self.film = Some(Film {
            renderer,
            frames: Vec::new(),
            ticks: 0,
        });
        self
    }

    /// The pictures filmed so far, oldest first.
    pub fn take_frames(&mut self) -> Vec<Vec<u8>> {
        self.film
            .as_mut()
            .map(|film| std::mem::take(&mut film.frames))
            .unwrap_or_default()
    }

    /// Opens a window that shows the hand, and slows the simulation down to
    /// real time.
    ///
    /// # Panics
    /// Panics if the window cannot be opened.
    pub fn with_viewer(mut self) -> Self {
        let viewer = MjViewer::builder()
            .max_user_geoms(0)
            .build_passive(self.hand.data().model())
            .expect("could not open the viewer window");
        self.viewer = Some(viewer);
        self
    }

    /// Shows the hand in a window that is already open, for example one taken
    /// from an earlier hand with [`SimHand::take_viewer`]. The scene must have
    /// the same structure; only masses, frictions and positions may differ.
    pub fn with_existing_viewer(mut self, viewer: MjViewer) -> Self {
        self.viewer = Some(viewer);
        self
    }

    /// Takes the window away, to keep it open for the next hand. A program
    /// can open only one window, so it is handed on rather than reopened.
    pub fn take_viewer(&mut self) -> Option<MjViewer> {
        self.viewer.take()
    }

    /// Whether a viewer window is open.
    pub fn viewer_open(&self) -> bool {
        self.viewer.as_ref().is_some_and(|v| v.running())
    }

    /// The simulation behind it, for checks the real hand could not make.
    pub fn sim(&self) -> &Hand {
        &self.hand
    }

    /// Mutable access, for example to sync a viewer.
    pub fn sim_mut(&mut self) -> &mut Hand {
        &mut self.hand
    }
}

impl morpheus_control::Hand for SimHand {
    fn set_positions(&mut self, goals: [u16; CHANNELS], current_limit: u16) {
        for (channel, info) in RIGHT_HAND.iter().enumerate() {
            let span = i64::from(info.grasp - info.extend);
            let counts = i64::from(info.extend) + span * i64::from(goals[channel]) / 65535;
            self.hand.command(
                channel,
                Command::Position {
                    goal: counts as i32,
                    speed: 0,
                    acceleration: 0,
                    current_limit,
                },
            );
        }
    }

    fn positions(&self) -> [u16; CHANNELS] {
        std::array::from_fn(|channel| {
            let info = RIGHT_HAND[channel];
            let counts = i64::from(self.hand.readings(channel).position - info.extend);
            let span = i64::from(info.grasp - info.extend);
            (counts * 65535 / span).clamp(0, 65535) as u16
        })
    }

    fn currents(&self) -> [i16; CHANNELS] {
        std::array::from_fn(|channel| self.hand.readings(channel).current)
    }

    fn move_wrist(&mut self, position: [f64; 3]) {
        self.wrist = position;
        self.hand.set_wrist(position, self.wrist_quat);
    }

    fn wrist_position(&self) -> [f64; 3] {
        self.wrist
    }

    fn object_position(&self) -> [f64; 3] {
        self.hand
            .object_position()
            .expect("the scene has no object")
    }

    fn tick(&mut self) {
        let start = Instant::now();
        for _ in 0..(TICK / self.hand.timestep()).round() as usize {
            self.hand.step();
        }
        if let Some(film) = self.film.as_mut() {
            if film.ticks % TICKS_PER_FRAME == 0 {
                film.renderer.sync_data(self.hand.data_mut()).expect("filming failed");
                film.renderer.render().expect("filming failed");
                let picture = film.renderer.rgb_flat().expect("the camera films in colour");
                film.frames.push(picture.to_vec());
            }
            film.ticks += 1;
        }
        if let Some(viewer) = self.viewer.as_mut().filter(|v| v.running()) {
            viewer.sync_data(self.hand.data_mut());
            viewer.render().expect("viewer render failed");
            if let Some(rest) = Duration::from_secs_f64(TICK).checked_sub(start.elapsed()) {
                std::thread::sleep(rest);
            }
        }
    }
}
