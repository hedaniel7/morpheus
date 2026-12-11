//! Simulation of the Aero Hand Open in MuJoCo.
//!
//! [`Hand`] combines the hand model in `simulation/model/` with seven
//! [`Servo`]s. Each servo turns a spool that winds up a cable, except the
//! thumb abduction servo, which turns its joint directly. The cables can only
//! pull: when a spool lets out cable faster than the finger's springs take it
//! up, the cable goes slack.
//!
//! [`scene`] puts primitive objects in the palm or on a table; [`objects`]
//! loads real 3D-scanned household objects onto a kitchen counter.

pub mod depth;
pub mod film;
pub mod objects;
pub mod scene;
pub mod wake_sleep;

use std::path::Path;

use morpheus_servo::{COUNTS_PER_RAD, Command, Params, Readings, Servo};
use mujoco_rs::prelude::*;

/// Number of servos in the hand.
pub const CHANNELS: usize = 7;

/// Radius of the spools, in m.
pub const SPOOL_RADIUS: f64 = 0.009;

/// A servo and what it drives. The order is the firmware's channel order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    /// Name of the actuator in the model.
    pub name: &'static str,
    /// Servo position with the hand open, in counts.
    pub extend: i32,
    /// Servo position with the hand closed, in counts.
    pub grasp: i32,
    /// Joint the servo moves: a spool, or the thumb abduction joint.
    joint: &'static str,
    /// The cable on the spool and the sensor for its tension.
    cable: Option<(&'static str, &'static str)>,
}

/// The channels of the right hand, with the endpoints the firmware starts
/// from before homing.
pub const RIGHT_HAND: [Channel; CHANNELS] = [
    Channel {
        name: "thumb_abd",
        extend: 2048,
        grasp: 910,
        joint: "right_thumb_cmc_abd",
        cable: None,
    },
    Channel {
        name: "thumb_flex",
        extend: 3231,
        grasp: 2048,
        joint: "thumb_flex_spool",
        cable: Some(("th_tendon1", "thumb_flex_tension")),
    },
    Channel {
        name: "thumb_tendon",
        extend: 1115,
        grasp: 4095,
        joint: "thumb_tendon_spool",
        cable: Some(("th_tendon2", "thumb_tendon_tension")),
    },
    Channel {
        name: "index",
        extend: 3278,
        grasp: 0,
        joint: "index_spool",
        cable: Some(("if_tendon0", "index_tension")),
    },
    Channel {
        name: "middle",
        extend: 3278,
        grasp: 0,
        joint: "middle_spool",
        cable: Some(("mf_tendon0", "middle_tension")),
    },
    Channel {
        name: "ring",
        extend: 3278,
        grasp: 0,
        joint: "ring_spool",
        cable: Some(("rf_tendon0", "ring_tension")),
    },
    Channel {
        name: "pinky",
        extend: 3278,
        grasp: 0,
        joint: "pinky_spool",
        cable: Some(("pf_tendon0", "pinky_tension")),
    },
];

/// Where a channel lives in the model's arrays.
#[derive(Debug, Clone, Copy)]
struct Link {
    qpos: usize,
    dof: usize,
    /// Joint position with the hand open.
    open: f64,
    /// Joint movement per rad of servo rotation toward `grasp`. Negative when
    /// closing lowers the servo's count.
    ratio: f64,
    extend: f64,
    tension_sensor: Option<usize>,
}

/// The simulated hand.
pub struct Hand {
    data: MjData<Box<MjModel>>,
    servos: [Servo; CHANNELS],
    links: [Link; CHANNELS],
    readings: [Readings; CHANNELS],
}

impl Hand {
    /// Loads the right hand from `simulation/model/`.
    pub fn new() -> Self {
        Self::load(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/model/scene_right.xml"
        ))
    }

    /// Loads the right hand from another copy of the model.
    ///
    /// # Panics
    /// Panics if the model cannot be loaded or lacks the expected names.
    pub fn load(path: impl AsRef<Path>) -> Self {
        Self::from_model(MjModel::from_xml(path).expect("could not load the model"))
    }

    /// Builds the hand from a compiled model, for example a scene that adds
    /// an object and has been adjusted after loading.
    ///
    /// # Panics
    /// Panics if the model lacks the expected names.
    pub fn from_model(model: MjModel) -> Self {
        let mut data = MjData::new(Box::new(model));
        data.forward();

        let links = RIGHT_HAND.map(|channel| {
            let model = data.model();
            let id = |kind, name| {
                model
                    .name_to_id(kind, name)
                    .unwrap_or_else(|| panic!("the model has no {name}"))
            };
            let joint = id(MjtObjBase::mjOBJ_JOINT, channel.joint);
            let qpos = model.jnt_qposadr()[joint] as usize;
            let dof = model.jnt_dofadr()[joint] as usize;
            let direction = f64::from((channel.grasp - channel.extend).signum());

            let Some((cable, sensor)) = channel.cable else {
                return Link {
                    qpos,
                    dof,
                    open: 0.0,
                    ratio: direction,
                    extend: f64::from(channel.extend),
                    tension_sensor: None,
                };
            };
            // Wind up the slack, so that the cable is just taut with the
            // finger open. On the real hand, homing and trimming do this.
            let cable = id(MjtObjBase::mjOBJ_TENDON, cable);
            let slack = model.tendon_range()[cable][1] - data.ten_length()[cable];
            let sensor = id(MjtObjBase::mjOBJ_SENSOR, sensor);
            Link {
                qpos,
                dof,
                open: slack,
                ratio: direction * SPOOL_RADIUS,
                extend: f64::from(channel.extend),
                tension_sensor: Some(model.sensor_adr()[sensor] as usize),
            }
        });
        for link in &links {
            data.qpos_mut()[link.qpos] = link.open;
        }
        data.forward();

        let servos = std::array::from_fn(|_| Servo::new(Params::default()));
        let mut hand = Self {
            data,
            servos,
            links,
            readings: [Readings {
                position: 0,
                velocity: 0,
                current: 0,
                temperature: 0,
            }; CHANNELS],
        };
        hand.drive_servos();
        hand
    }

    /// Sends a command to one servo.
    pub fn command(&mut self, channel: usize, command: Command) {
        self.servos[channel].command(command);
    }

    /// Advances the hand by one time step.
    pub fn step(&mut self) {
        self.drive_servos();
        self.data.step();
    }

    /// The latest readings of one servo.
    pub fn readings(&self, channel: usize) -> Readings {
        self.readings[channel]
    }

    /// Tension in a channel's cable, in N. Zero when the cable is slack.
    /// `None` for the thumb abduction, which has no cable.
    pub fn tension(&self, channel: usize) -> Option<f64> {
        let sensor = self.links[channel].tension_sensor?;
        Some(self.data.sensordata()[sensor])
    }

    /// Length of one time step, in s.
    pub fn timestep(&self) -> f64 {
        self.data.model().ffi().opt.timestep
    }

    /// The MuJoCo state, for rendering and inspection.
    pub fn data(&self) -> &MjData<Box<MjModel>> {
        &self.data
    }

    /// Mutable MuJoCo state, for syncing with the viewer or renderer.
    pub fn data_mut(&mut self) -> &mut MjData<Box<MjModel>> {
        &mut self.data
    }

    /// Steps each servo with its shaft's state and applies its torque.
    fn drive_servos(&mut self) {
        let dt = self.timestep();
        for (channel, link) in self.links.iter().enumerate() {
            let turned = (self.data.qpos()[link.qpos] - link.open) / link.ratio;
            let angle = link.extend / COUNTS_PER_RAD + turned;
            let velocity = self.data.qvel()[link.dof] / link.ratio;
            let output = self.servos[channel].step(angle, velocity, dt);
            self.readings[channel] = output.readings;
            self.data.ctrl_mut()[channel] = output.torque / link.ratio;
        }
    }
}

impl Default for Hand {
    fn default() -> Self {
        Self::new()
    }
}
