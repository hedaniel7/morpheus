//! Contact and cable tension from servo position and current.
//!
//! [`Baseline`] records once, in free air, what an empty finger does while
//! closing. Contact then shows in two ways:
//!
//! - **Pressing:** the current rises above what the empty finger draws at
//!   that position. The empty finger draws current too, to accelerate and
//!   against springs and friction.
//! - **Blocked:** the finger stops short of where it stopped in free air.
//!   This also works when the current limit is so low that the current
//!   cannot rise any further.

use crate::CHANNELS;

/// Position bins of the baseline. A free finger closes in about 40 readings,
/// so 16 bins of 4096 positions each all get filled.
const BINS: usize = 16;

/// How far above the baseline the current must be to count as contact, in
/// raw current units.
pub const CONTACT_MARGIN: f64 = 150.0;

/// How far short of its free-air end a finger must stop to count as
/// blocked, in position units (65535 = fully closed).
pub const BLOCKED_MARGIN: u16 = 2000;

/// Largest movement in [`STALL_TICKS`] that still counts as standing still.
pub const STALL_DISTANCE: u16 = 100;

/// Ticks over which standing still is judged (5 × 10 ms).
pub const STALL_TICKS: usize = 5;

/// How far a holding finger may close further before the object counts as
/// slipping out, in position units. A held object stops the fingers; one
/// that slides out lets them close. Measured on the mug: held grips close
/// by 1200 to 4300 while lifting, slipping ones by more than 20000.
pub const SLIP_DISTANCE: u16 = 10_000;

/// Current an empty hand draws while closing, by position.
#[derive(Debug, Clone)]
pub struct Baseline {
    /// Largest current seen in each position bin, per channel.
    bins: [[f64; BINS]; CHANNELS],
    /// Where each channel stopped in free air.
    end: [u16; CHANNELS],
}

impl Default for Baseline {
    fn default() -> Self {
        Self {
            bins: [[0.0; BINS]; CHANNELS],
            end: [0; CHANNELS],
        }
    }
}

impl Baseline {
    /// Adds one reading taken in free air.
    pub fn record(&mut self, positions: [u16; CHANNELS], currents: [i16; CHANNELS]) {
        for channel in 0..CHANNELS {
            let bin = &mut self.bins[channel][bin(positions[channel])];
            *bin = bin.max(f64::from(currents[channel].unsigned_abs()));
            self.end[channel] = self.end[channel].max(positions[channel]);
        }
    }

    /// Expected current of the empty channel at `position`.
    pub fn current(&self, channel: usize, position: u16) -> f64 {
        self.bins[channel][bin(position)]
    }

    /// Whether `channel` is pressing on something: its current is well
    /// above the empty finger's at this position.
    pub fn pressing(&self, channel: usize, position: u16, current: i16) -> bool {
        f64::from(current.unsigned_abs()) > self.current(channel, position) + CONTACT_MARGIN
    }

    /// Whether `channel` has stopped short of its free-air end. `earlier` is
    /// its position [`STALL_TICKS`] ago. A finger that has barely started
    /// closing does not count.
    pub fn blocked(&self, channel: usize, position: u16, earlier: u16) -> bool {
        position > BLOCKED_MARGIN
            && position < self.end[channel].saturating_sub(BLOCKED_MARGIN)
            && position.abs_diff(earlier) < STALL_DISTANCE
    }
}

fn bin(position: u16) -> usize {
    usize::from(position) * BINS / 65536
}

/// Converts current to cable tension.
///
/// The motor turns current into torque and the spool turns torque into
/// cable tension. In between, the gearbox's friction takes some torque. Once
/// the finger stands still on the object, that friction can act either way,
/// so the current only tells a range:
///
/// ```text
/// tension = (current * torque_per_unit ± friction) / spool_radius
/// ```
///
/// [`ForceModel::tension`] gives the middle of that range and
/// [`ForceModel::uncertainty`] its half-width.
#[derive(Debug, Clone, Copy)]
pub struct ForceModel {
    /// Output torque per unit of current, in N·m.
    pub torque_per_unit: f64,
    /// Gearbox friction at the output, in N·m.
    pub friction: f64,
    /// Spool radius, in m.
    pub spool_radius: f64,
}

impl Default for ForceModel {
    /// From the servo's datasheet figures (see `simulation/SERVO.md`). On the
    /// real hand these have to be calibrated.
    fn default() -> Self {
        Self {
            torque_per_unit: 0.59 / (1000.0 - 115.0),
            friction: 0.59 / (1000.0 - 115.0) * 115.0,
            spool_radius: 0.009,
        }
    }
}

impl ForceModel {
    /// Cable tension for a current reading, in N: the middle of the range.
    pub fn tension(&self, current: i16) -> f64 {
        f64::from(current.unsigned_abs()) * self.torque_per_unit / self.spool_radius
    }

    /// Half-width of the range around [`ForceModel::tension`], in N.
    pub fn uncertainty(&self) -> f64 {
        self.friction / self.spool_radius
    }
}
