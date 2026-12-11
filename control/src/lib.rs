//! Software that drives the hand. "Control" in the general sense: deciding
//! what to send and making sense of what comes back, not only control
//! theory.
//!
//! The hand has no touch sensors. Everything here works from what the
//! firmware reports, servo position and current:
//!
//! - [`signals`] turns those readings into contact and cable tension.
//! - [`skill`] picks an object up, with its choices as explicit parameters,
//!   and logs every reading so that a later step can learn from attempts.
//! - [`dream`] learns between attempts: it works out what the object might
//!   be and practises in imagined worlds.
//!
//! The code only talks to a [`Hand`], which the simulation implements today
//! and the real hand's firmware link will implement later.

pub mod dream;
pub mod signals;
pub mod skill;

/// Number of servos.
pub const CHANNELS: usize = 7;

/// Channel indices, in the firmware's order.
pub mod channel {
    pub const THUMB_ABDUCTION: usize = 0;
    pub const THUMB_FLEXION: usize = 1;
    pub const THUMB_TENDON: usize = 2;
    /// Index, middle, ring and little finger.
    pub const FINGERS: [usize; 4] = [3, 4, 5, 6];
}

/// Position as the firmware reports it: 0 is open, 65535 is closed.
pub const CLOSED: u16 = u16::MAX;

/// Time between two firmware readings, in s.
pub const TICK: f64 = 0.01;

/// What the control code needs from a hand, in the firmware's units.
///
/// Wrist and object position stand in for an arm and a camera. In the
/// simulation they come straight from the physics.
pub trait Hand {
    /// Moves each channel toward its goal (`CTRL_POS`), with the current
    /// capped at `current_limit` (`SET_TOR`, 0..1000).
    fn set_positions(&mut self, goals: [u16; CHANNELS], current_limit: u16);

    /// Latest positions (`GET_POS`), 0 = open, 65535 = closed.
    fn positions(&self) -> [u16; CHANNELS];

    /// Latest currents (`GET_CURR`), raw units, signed. The sign depends on
    /// the servo's direction; use the magnitude.
    fn currents(&self) -> [i16; CHANNELS];

    /// Moves the wrist to a position in m. Stands in for an arm.
    fn move_wrist(&mut self, position: [f64; 3]);

    /// Where the wrist was last sent, in m.
    fn wrist_position(&self) -> [f64; 3];

    /// Where the object is, in m. Stands in for a camera.
    fn object_position(&self) -> [f64; 3];

    /// Waits one [`TICK`]. The readings are fresh afterwards.
    fn tick(&mut self);
}
