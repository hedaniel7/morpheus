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

    /// A rigid ball of 30 mm radius, placed so that the thumb closes on it
    /// against the middle, ring and little fingers.
    pub fn ball() -> Self {
        Self {
            shape: Shape::Sphere { radius: 0.03 },
            offset: 0.02,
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
        // The object's contact parameters win over the hand's: MuJoCo
        // averages the two sides' `solref`, weighted by `solmix`.
        *geom.solref_mut() = [self.contact_time, 1.0];
        geom.set_solmix(1e6);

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
    /// Thumb turned across the palm, then the thumb flexes while the four
    /// fingers close, so that the object is held between the thumb and the
    /// fingers. Suits [`Object::ball`]. The thumb's second cable is not
    /// used: pulling it as well throws the ball out of the hand.
    Opposed,
}

impl Grasp {
    /// Which channels to send to their `grasp` position, and when, in s
    /// from the start.
    pub fn schedule(self) -> &'static [(f64, usize)] {
        match self {
            Grasp::Power => &[(0.0, 0), (0.3, 3), (0.3, 4), (0.3, 5), (0.3, 6)],
            Grasp::Opposed => &[(0.0, 0), (0.3, 1), (0.3, 3), (0.3, 4), (0.3, 5), (0.3, 6)],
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
    /// Position of the object's centre, in m. `None` if the scene has no
    /// object.
    pub fn object_position(&self) -> Option<[f64; 3]> {
        let data = self.data();
        let body = data.model().name_to_id(MjtObjBase::mjOBJ_BODY, "object")?;
        Some(data.xpos()[body])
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
