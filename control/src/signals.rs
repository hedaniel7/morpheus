//! Contact and cable tension from servo current.
//!
//! An empty finger already draws current: to accelerate, against its return
//! springs and against gearbox friction. So contact is not "current above
//! zero" but "current above what the empty finger draws at this position".
//! [`Baseline`] records that curve once, in free air.

use crate::CHANNELS;

/// Position bins of the baseline. 65536 / 64 = 1024 positions per bin.
const BINS: usize = 64;

/// How far above the baseline the current must be to count as contact, in
/// raw current units.
pub const CONTACT_MARGIN: f64 = 150.0;

/// Current an empty hand draws while closing, by position.
#[derive(Debug, Clone)]
pub struct Baseline {
    /// Largest current seen in each position bin, per channel.
    bins: [[f64; BINS]; CHANNELS],
}

impl Default for Baseline {
    fn default() -> Self {
        Self {
            bins: [[0.0; BINS]; CHANNELS],
        }
    }
}

impl Baseline {
    /// Adds one reading taken in free air.
    pub fn record(&mut self, positions: [u16; CHANNELS], currents: [i16; CHANNELS]) {
        for channel in 0..CHANNELS {
            let bin = &mut self.bins[channel][bin(positions[channel])];
            *bin = bin.max(f64::from(currents[channel].unsigned_abs()));
        }
    }

    /// Expected current of the empty channel at `position`.
    pub fn current(&self, channel: usize, position: u16) -> f64 {
        self.bins[channel][bin(position)]
    }

    /// Whether `channel` is pressing on something.
    pub fn contact(&self, channel: usize, position: u16, current: i16) -> bool {
        f64::from(current.unsigned_abs()) > self.current(channel, position) + CONTACT_MARGIN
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
