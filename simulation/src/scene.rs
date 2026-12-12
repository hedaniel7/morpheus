//! The grasp test scene: the hand with an object resting in its palm.
//!
//! The scene is `simulation/model/scene_grasp.xml`. Gravity points into the
//! palm, as if the hand were held palm up. [`Object`] sets the object's
//! shape, where it lies on the palm and how stiff its surface is, and
//! [`Object::hand`] builds the hand with it.
//!
//! The object is a rigid body. Its stiffness comes from MuJoCo's soft
//! contacts, so it behaves like a rigid core under a compliant skin that
//! can be pressed in by a few millimetres. Softer objects, which deform by
//! more than that, need MuJoCo's deformable bodies. See PLAN.md, step 2.

use morpheus_servo::Command;
use mujoco_rs::prelude::*;

use crate::{Hand, RIGHT_HAND};

/// Path of the grasp scene.
pub const GRASP_SCENE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/model/scene_grasp.xml");

/// Path of the table pick-and-lift scene (normal gravity, free-floating hand).
pub const PICK_SCENE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/model/scene_pick.xml");

/// Length of the scripted pick-and-lift sequence, in s.
pub const PICK_DURATION: f64 = 6.8;

/// Unit normal of the palm, pointing out of it, in the model's frame.
pub const PALM_NORMAL: [f64; 3] = [0.341_934, 0.0, 0.939_724];

/// Point on the palm surface where `offset` is 0. A ball dropped onto the
/// palm comes to rest on it. The surface is the top of the palm's
/// collision boxes.
const PALM_CENTRE: [f64; 3] = [0.0868, 0.01, -0.0363];

/// Shape of the object.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// A ball.
    Sphere {
        /// Radius, in m.
        radius: f64,
    },
    /// A cylinder lying across the palm, its axis parallel to the line of
    /// the knuckles.
    Cylinder {
        /// Radius, in m.
        radius: f64,
        /// Half the length, in m.
        half_length: f64,
    },
}

/// An object resting in the palm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Object {
    /// Shape and size.
    pub shape: Shape,
    /// Where it lies, in m along the palm from its centre toward the
    /// fingers.
    pub offset: f64,
    /// Mass, in kg.
    pub mass: f64,
    /// Time constant of the contacts with the object, in s, as MuJoCo's
    /// `solref`. Larger is softer. It has to be at least twice the time
    /// step. [`Object::RIGID`] is the stiffest the 1 ms step allows.
    pub contact_time: f64,
}

impl Object {
    /// Contact time constant of an object that does not give.
    pub const RIGID: f64 = 0.004;

    /// A rigid ball of 25 mm radius, placed so that the fingers scoop it into
    /// opposition with the curled thumb tip without wedging it toward the wrist.
    pub fn ball() -> Self {
        Self {
            shape: Shape::Sphere { radius: 0.025 },
            offset: 0.03,
            mass: 0.05,
            contact_time: Self::RIGID,
        }
    }

    /// A rigid cylinder of 20 mm radius and 90 mm length across the palm,
    /// for a power grasp with all four fingers.
    pub fn cylinder() -> Self {
        Self {
            shape: Shape::Cylinder {
                radius: 0.02,
                half_length: 0.045,
            },
            offset: 0.02,
            mass: 0.05,
            contact_time: Self::RIGID,
        }
    }

    /// The same object with softer or stiffer contacts.
    pub fn with_contact_time(self, contact_time: f64) -> Self {
        Self {
            contact_time,
            ..self
        }
    }

    /// The same object at another place on the palm.
    pub fn at(self, offset: f64) -> Self {
        Self { offset, ..self }
    }

    /// Compiles the grasp scene with this object.
    ///
    /// # Panics
    /// Panics if the scene cannot be loaded.
    pub fn model(&self) -> MjModel {
        let mut spec = MjSpec::from_xml(GRASP_SCENE).expect("could not load the grasp scene");
        let geom = spec.geom_mut("object").expect("the scene has no object");
        let radius = match self.shape {
            Shape::Sphere { radius } => {
                geom.set_type(MjtGeomBase::mjGEOM_SPHERE);
                *geom.size_mut() = [radius, 0.0, 0.0];
                radius
            }
            Shape::Cylinder {
                radius,
                half_length,
            } => {
                geom.set_type(MjtGeomBase::mjGEOM_CYLINDER);
                *geom.size_mut() = [radius, half_length, 0.0];
                // The cylinder's axis is its local z. Turn it onto y, which
                // runs across the palm.
                *geom.quat_mut() = [
                    std::f64::consts::FRAC_1_SQRT_2,
                    -std::f64::consts::FRAC_1_SQRT_2,
                    0.0,
                    0.0,
                ];
                radius
            }
        };
        geom.set_mass(self.mass);
        // The object's contact parameters win over the hand's: with a higher
        // `priority`, MuJoCo takes solref, solimp, friction and condim from
        // the object alone. Friction and condim would otherwise be the max of
        // both sides, so set them to the hand's values where those are larger
        // (its default class: condim 6, friction 0.8 0.02 0.002).
        *geom.solref_mut() = [self.contact_time, 1.0];
        geom.set_priority(1);
        geom.set_condim(6);
        *geom.friction_mut() = [1.0, 0.02, 0.002];

        // Start 3 mm above the palm, so that the object settles onto it.
        let [nx, _, nz] = PALM_NORMAL;
        let along = [nz, 0.0, -nx];
        let lift = radius + 0.003;
        let start = std::array::from_fn(|i| {
            PALM_CENTRE[i] + self.offset * along[i] + lift * PALM_NORMAL[i]
        });
        *spec
            .body_mut("object")
            .expect("the scene has no object")
            .pos_mut() = start;
        spec.compile().expect("could not compile the grasp scene")
    }

    /// Builds the hand with this object in its palm.
    pub fn hand(&self) -> Hand {
        Hand::from_model(self.model())
    }
}

/// A sequence that closes the hand on the object.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Grasp {
    /// Thumb turned across the palm, then the four fingers wrap the object
    /// against the palm. The thumb does not flex. Suits [`Object::cylinder`].
    Power,
    /// Thumb turned across the palm with its tip pre-curled (`thumb_tendon`),
    /// then the thumb flexes while the four fingers close, locking the object
    /// between the thumb tip and the fingers. Suits [`Object::ball`].
    Opposed,
}

impl Grasp {
    /// Which channels to send to their `grasp` position, and when, in s
    /// from the start.
    pub fn schedule(self) -> &'static [(f64, usize)] {
        match self {
            Grasp::Power => &[(0.0, 0), (0.3, 3), (0.3, 4), (0.3, 5), (0.3, 6)],
            Grasp::Opposed => &[
                (0.0, 0),
                (0.0, 2),
                (0.2, 1),
                (0.2, 3),
                (0.2, 4),
                (0.2, 5),
                (0.2, 6),
            ],
        }
    }

    /// The channels the sequence closes.
    pub fn channels(self) -> impl Iterator<Item = usize> {
        self.schedule().iter().map(|&(_, channel)| channel)
    }
}

impl Hand {
    /// Runs `grasp` with `current_limit` for `seconds`, starting now.
    pub fn grasp(&mut self, grasp: Grasp, current_limit: u16, seconds: f64) {
        let dt = self.timestep();
        for step in 0..(seconds / dt).round() as usize {
            for &(at, channel) in grasp.schedule() {
                if (at / dt).round() as usize == step {
                    self.command(channel, closing(channel, current_limit));
                }
            }
            self.step();
        }
    }

    /// Sends every channel that `grasp` closes a new current limit, with
    /// the same goal. The firmware does this when `SET_TOR` is followed by
    /// `CTRL_POS`.
    pub fn set_current_limit(&mut self, grasp: Grasp, current_limit: u16) {
        for channel in grasp.channels() {
            self.command(channel, closing(channel, current_limit));
        }
    }
}

/// Position command to a channel's `grasp` endpoint.
pub fn closing(channel: usize, current_limit: u16) -> Command {
    Command::Position {
        goal: RIGHT_HAND[channel].grasp,
        speed: 0,
        acceleration: 0,
        current_limit,
    }
}

/// Position command to a channel's `extend` endpoint.
pub fn opening(channel: usize, current_limit: u16) -> Command {
    Command::Position {
        goal: RIGHT_HAND[channel].extend,
        speed: 0,
        acceleration: 0,
        current_limit,
    }
}

/// Object placed on the table in `scene_pick.xml`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PickObject {
    /// Default can-sized cylinder (r = 22 mm, h = 110 mm, 100 g).
    Can,
    /// Upright ceramic mug (r = 26 mm, h = 96 mm, side handle).
    Mug {
        /// Total mass, in kg.
        mass: f64,
        /// Sliding friction coefficient of the mug surface.
        friction: f64,
    },
}

impl PickObject {
    /// A 220 g ceramic mug with normal grip friction.
    pub fn mug() -> Self {
        Self::Mug {
            mass: 0.22,
            friction: 0.8,
        }
    }
}

/// Builds the free-floating hand in `scene_pick.xml` welded to its mocap
/// wrist handle, with normal gravity and a cylinder resting on a table.
///
/// The hand starts at `wrist_target`'s pose from `scene_pick.xml`.
pub fn pick_hand() -> Hand {
    pick_hand_with(PickObject::Can)
}

/// Builds the free-floating hand in `scene_pick.xml` with the chosen table
/// object at its default position.
pub fn pick_hand_with(object: PickObject) -> Hand {
    pick_hand_at(object, [0.0, 0.0])
}

/// Builds the free-floating hand in `scene_pick.xml` with the chosen table
/// object shifted by `offset_xy` in m (useful to test tolerance to pose noise).
pub fn pick_hand_at(object: PickObject, offset_xy: [f64; 2]) -> Hand {
    let mut spec = MjSpec::from_xml(PICK_SCENE).expect("could not load the pick scene");
    let target = spec
        .body("wrist_target")
        .expect("the scene has no wrist_target");
    let start_pos = *target.pos();
    let start_quat = *target.quat();
    let mount = spec
        .body_mut("tetheria_mount")
        .expect("the scene has no tetheria_mount");
    mount.add_free_joint();
    *mount.pos_mut() = start_pos;
    *mount.quat_mut() = start_quat;

    let body = spec.body_mut("object").expect("the scene has no object");
    body.pos_mut()[0] += offset_xy[0];
    body.pos_mut()[1] += offset_xy[1];

    if let PickObject::Mug { mass, friction } = object {
        const R: f64 = 0.024;
        const HALF_H: f64 = 0.054;
        const COLOR: [f32; 4] = [0.18, 0.56, 0.62, 1.0];
        body.pos_mut()[2] = HALF_H;
        // Add a simple C-shaped side handle on the (-x, +y) side, clear of both
        // the wrist mount and the wrapping fingertips.
        let dir = [-0.866_025, 0.5];
        let quat = [0.965_926, 0.0, 0.0, -0.258_819]; // Rz(-30 deg)
        let handle_parts: [(f64, f64, [f64; 3], f64); 3] = [
            (R + 0.008, 0.018, [0.010, 0.004, 0.004], 0.03 * mass),
            (R + 0.008, -0.018, [0.010, 0.004, 0.004], 0.03 * mass),
            (R + 0.016, 0.0, [0.004, 0.004, 0.022], 0.05 * mass),
        ];
        for (radial, z, size, part_mass) in handle_parts {
            let g = body.add_geom();
            g.set_type(MjtGeomBase::mjGEOM_BOX);
            *g.pos_mut() = [dir[0] * radial, dir[1] * radial, z];
            *g.quat_mut() = quat;
            *g.size_mut() = size;
            g.set_mass(part_mass);
            g.set_condim(6);
            *g.friction_mut() = [friction, 0.02, 0.002];
            *g.rgba_mut() = COLOR;
        }
        let geom = spec.geom_mut("object").expect("the scene has no object geom");
        *geom.size_mut() = [R, HALF_H, 0.0];
        geom.set_mass(0.85 * mass);
        *geom.friction_mut() = [friction, 0.02, 0.002];
        *geom.rgba_mut() = COLOR;
    }

    Hand::from_model(spec.compile().expect("could not compile the pick scene"))
}

/// Scripted approach, grasp, lift, carry, place and release for [`pick_hand`].
#[derive(Debug, Clone, Copy)]
pub struct PickSequence {
    start: [f64; 3],
    quat: [f64; 4],
}

impl PickSequence {
    const GRASP: [f64; 3] = [0.045, -0.050, 0.072];
    const LIFT: [f64; 3] = [0.045, -0.050, 0.200];
    const CARRY: [f64; 3] = [0.045, 0.070, 0.200];
    const PLACE: [f64; 3] = [0.045, 0.070, 0.068];
    const RETRACT: [f64; 3] = [0.045, 0.070, 0.240];
    /// Light thumb CMC flexion (~28% of travel) to keep narrow cylinders from
    /// creeping toward the wrist without crossing into the empty fingers' path.
    const THUMB_OPPOSE: i32 = 2900;

    /// Captures the wrist's starting pose from `hand`.
    pub fn from_hand(hand: &Hand) -> Self {
        Self {
            start: hand.data().mocap_pos()[0],
            quat: hand.data().mocap_quat()[0],
        }
    }

    /// Wrist target position at time `t`, in s.
    pub fn wrist_pos(&self, t: f64) -> [f64; 3] {
        if t < 0.8 {
            smooth_lerp(self.start, Self::GRASP, t / 0.8)
        } else if t < 2.0 {
            Self::GRASP
        } else if t < 3.0 {
            smooth_lerp(Self::GRASP, Self::LIFT, (t - 2.0) / 1.0)
        } else if t < 4.0 {
            smooth_lerp(Self::LIFT, Self::CARRY, (t - 3.0) / 1.0)
        } else if t < 5.0 {
            smooth_lerp(Self::CARRY, Self::PLACE, (t - 4.0) / 1.0)
        } else if t < 5.9 {
            Self::PLACE
        } else {
            smooth_lerp(Self::PLACE, Self::RETRACT, (t - 5.9) / 0.8)
        }
    }

    /// Drives the wrist and servos for `step` and advances `hand` by one step.
    pub fn step(&self, hand: &mut Hand, step: usize, current_limit: u16) {
        let dt = hand.timestep();
        hand.set_wrist(self.wrist_pos(step as f64 * dt), self.quat);

        if step == 0 {
            hand.command(0, closing(0, current_limit));
        } else if step == (0.8 / dt).round() as usize {
            hand.command(
                1,
                Command::Position {
                    goal: Self::THUMB_OPPOSE,
                    speed: 0,
                    acceleration: 0,
                    current_limit,
                },
            );
            for c in 3..7 {
                hand.command(c, closing(c, current_limit));
            }
        } else if step == (5.0 / dt).round() as usize {
            hand.command(1, opening(1, current_limit));
            for c in 3..7 {
                hand.command(c, opening(c, current_limit));
            }
        }
        hand.step();
    }
}

fn smooth_lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    let t = t.clamp(0.0, 1.0);
    let s = t * t * (3.0 - 2.0 * t);
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * s)
}

impl Hand {
    /// Moves the mocap wrist handle in `scene_pick.xml`.
    pub fn set_wrist(&mut self, pos: [f64; 3], quat: [f64; 4]) {
        self.data.mocap_pos_mut()[0] = pos;
        self.data.mocap_quat_mut()[0] = quat;
    }
}

/// The object's contacts with one body of the hand, summed.
#[derive(Debug, Clone, PartialEq)]
pub struct Contact {
    /// Name of the hand's body, for example `right_index_distal_link`.
    pub body: String,
    /// Sum of the normal forces, in N.
    pub force: f64,
    /// How far the deepest contact presses into the object, in m.
    pub depth: f64,
}

impl Hand {
    /// Position of a named body's centre, in m. `None` if absent.
    pub fn body_position(&self, name: &str) -> Option<[f64; 3]> {
        let data = self.data();
        let body = data.model().name_to_id(MjtObjBase::mjOBJ_BODY, name)?;
        Some(data.xpos()[body])
    }

    /// Angle between a named body's local +z axis and world +z, in degrees.
    /// `0` means upright, `90` means lying on its side.
    pub fn body_tilt_deg(&self, name: &str) -> Option<f64> {
        let data = self.data();
        let body = data.model().name_to_id(MjtObjBase::mjOBJ_BODY, name)?;
        let r22 = data.xmat()[body][8].clamp(-1.0, 1.0);
        Some(r22.acos().to_degrees())
    }

    /// Position of the object's centre, in m. `None` if the scene has no
    /// object.
    pub fn object_position(&self) -> Option<[f64; 3]> {
        self.body_position("object")
    }

    /// Angle between the object's local +z axis and world +z, in degrees.
    /// `0` means upright, `90` means lying on its side.
    pub fn object_tilt_deg(&self) -> Option<f64> {
        self.body_tilt_deg("object")
    }

    /// What touches the object, one entry per body of the hand. Empty if
    /// the scene has no object.
    pub fn object_contacts(&self) -> Vec<Contact> {
        let data = self.data();
        let model = data.model();
        let Some(object) = model.name_to_id(MjtObjBase::mjOBJ_BODY, "object") else {
            return Vec::new();
        };
        let mut contacts: Vec<Contact> = Vec::new();
        for (index, contact) in data.contact().iter().enumerate() {
            let body = |geom: i32| model.geom_bodyid()[geom as usize] as usize;
            let other = match (body(contact.geom1), body(contact.geom2)) {
                (a, b) if a == object => b,
                (a, b) if b == object => a,
                _ => continue,
            };
            let name = model
                .id_to_name(MjtObjBase::mjOBJ_BODY, other)
                .unwrap_or("unnamed");
            let force = data.contact_force(index)[0];
            let depth = (-contact.dist).max(0.0);
            match contacts.iter_mut().find(|c| c.body == name) {
                Some(entry) => {
                    entry.force += force;
                    entry.depth = entry.depth.max(depth);
                }
                None => contacts.push(Contact {
                    body: name.to_string(),
                    force,
                    depth,
                }),
            }
        }
        contacts
    }
}
