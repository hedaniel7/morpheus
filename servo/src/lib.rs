//! Model of one Feetech HLS3606M servo, as used in the Aero Hand Open.
//!
//! The model covers what happens inside the servo housing: the control loop,
//! the motor's limits, and the readings the servo reports. It knows nothing
//! about tendons or fingers and does not depend on a physics engine.
//!
//! Each time step the caller passes in the angle and velocity of the output
//! shaft and gets back the torque the motor applies to it, plus the readings:
//!
//! ```
//! use morpheus_servo::{Command, Params, Servo};
//!
//! let mut servo = Servo::new(Params::default());
//! servo.command(Command::Position {
//!     goal: 1000,
//!     speed: 0,
//!     acceleration: 0,
//!     current_limit: 700,
//! });
//! let output = servo.step(0.0, 0.0, 0.001);
//! assert!(output.torque > 0.0);
//! assert_eq!(output.readings.current, 700);
//! ```
//!
//! The caller owns the mechanics. It has to give the shaft the inertia and
//! friction of the motor and gearbox, which [`Params::rotor_inertia`] and
//! [`Params::friction_torque`] provide. The torque returned by
//! [`Servo::step`] does not include friction.
//!
//! Current is the model's internal quantity, in the servo's raw units. What
//! the hand's firmware calls "torque" is a current in these units. See
//! `simulation/SERVO.md` for the sources of the default values and for which
//! of them are guesses.

use std::f64::consts::TAU;

/// Encoder counts per revolution of the output shaft.
pub const COUNTS_PER_REV: f64 = 4096.0;

/// Encoder counts per radian of the output shaft.
pub const COUNTS_PER_RAD: f64 = COUNTS_PER_REV / TAU;

/// One unit of the speed setting and the velocity reading, in counts/s.
pub const SPEED_UNIT: f64 = 50.0;

/// One unit of the acceleration setting, in counts/s² (8.7°/s²).
pub const ACCELERATION_UNIT: f64 = 8.7 / 360.0 * COUNTS_PER_REV;

/// The position the servo reports after [`Servo::calibrate_mid`].
pub const MID_POSITION: i32 = 2048;

/// Properties of the servo.
///
/// Angles are in rad, torques in N·m, currents in the servo's raw units.
/// All values refer to the output shaft.
#[derive(Debug, Clone, PartialEq)]
pub struct Params {
    /// Torque at the output when stalled at the full supply voltage.
    pub stall_torque: f64,
    /// Current reading when stalled at the full supply voltage. A guess: see
    /// "Scale of the current reading" in `simulation/SERVO.md`.
    pub stall_current: f64,
    /// Current reading when running freely at [`Params::no_load_speed`].
    pub no_load_current: f64,
    /// Speed when running freely at the full supply voltage, in rad/s.
    pub no_load_speed: f64,
    /// Inertia of the motor's rotor as felt at the output, in kg·m².
    pub rotor_inertia: f64,
    /// Position loop gain, in current units per count of position error.
    pub position_gain: f64,
    /// Position loop damping, in current units per count/s of velocity error.
    pub velocity_gain: f64,
    /// Temperature of the surroundings, in °C.
    pub ambient_temperature: f64,
    /// How far above ambient the servo settles when held at
    /// [`Params::stall_current`], in K.
    pub temperature_rise_at_stall: f64,
    /// Time constant of heating and cooling, in s.
    pub thermal_time_constant: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            stall_torque: 0.59,
            stall_current: 1000.0,
            // 150 mA of the 1.3 A stall current.
            no_load_current: 115.0,
            // 0.09 s per 60°.
            no_load_speed: 11.6,
            rotor_inertia: 1.56e-3,
            // Guesses: the loop saturates the default limit of 700 at 3° of
            // error and is close to critically damped on the bare rotor.
            position_gain: 20.0,
            velocity_gain: 0.5,
            // Guesses: holding 500 stays below the firmware's 70 °C cutoff,
            // holding 700 does not.
            ambient_temperature: 25.0,
            temperature_rise_at_stall: 150.0,
            thermal_time_constant: 120.0,
        }
    }
}

impl Params {
    /// Motor torque per unit of current, before friction.
    pub fn torque_constant(&self) -> f64 {
        self.stall_torque / (self.stall_current - self.no_load_current)
    }

    /// Friction of the motor and gearbox. It is the torque that
    /// [`Params::no_load_current`] produces, since that current does nothing
    /// but overcome friction.
    pub fn friction_torque(&self) -> f64 {
        self.torque_constant() * self.no_load_current
    }

    /// Speed at which the supply voltage can no longer drive any current, in
    /// rad/s. Slightly above the no-load speed, which friction holds back.
    pub fn free_speed(&self) -> f64 {
        self.no_load_speed / (1.0 - self.no_load_current / self.stall_current)
    }
}

/// What the servo has been told to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Command {
    /// Motor off. The shaft turns freely against friction.
    #[default]
    Off,
    /// Move to a position and hold it.
    Position {
        /// Target, in counts.
        goal: i32,
        /// Speed limit in units of [`SPEED_UNIT`]. 0 means no limit.
        speed: u16,
        /// Acceleration limit in units of [`ACCELERATION_UNIT`]. 0 means no
        /// limit.
        acceleration: u8,
        /// Largest current the position loop may apply. The firmware calls
        /// this the torque limit.
        current_limit: u16,
    },
    /// Apply a current. Positive drives toward higher counts.
    Current {
        /// Target current.
        target: i16,
    },
}

/// What the servo reports, in its raw units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Readings {
    /// Position in counts. Not wrapped to one revolution.
    pub position: i32,
    /// Velocity in units of [`SPEED_UNIT`].
    pub velocity: i16,
    /// Motor current. Positive drives toward higher counts.
    pub current: i16,
    /// Temperature in °C.
    pub temperature: u8,
}

/// Result of one time step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Output {
    /// Torque the motor applies to the output shaft, in N·m. Friction is not
    /// included.
    pub torque: f64,
    /// Readings at this time step.
    pub readings: Readings,
}

/// One servo.
#[derive(Debug, Clone)]
pub struct Servo {
    params: Params,
    command: Command,
    /// Counts reported at a shaft angle of zero.
    offset: f64,
    /// Where the position loop currently aims, in counts and counts/s. It
    /// trails the goal when a speed or acceleration limit is set. `None`
    /// until the first step in position mode.
    setpoint: Option<(f64, f64)>,
    temperature: f64,
}

impl Servo {
    /// Creates a servo that is switched off and at ambient temperature.
    pub fn new(params: Params) -> Self {
        let temperature = params.ambient_temperature;
        Self {
            params,
            command: Command::Off,
            offset: 0.0,
            setpoint: None,
            temperature,
        }
    }

    /// The servo's properties.
    pub fn params(&self) -> &Params {
        &self.params
    }

    /// Replaces the current command. Takes effect at the next step.
    pub fn command(&mut self, command: Command) {
        if !matches!(command, Command::Position { .. }) {
            self.setpoint = None;
        }
        self.command = command;
    }

    /// Makes the servo report [`MID_POSITION`] at the given shaft angle and
    /// switches the motor off, as the servo's offset calibration does.
    pub fn calibrate_mid(&mut self, angle: f64) {
        self.offset = f64::from(MID_POSITION) - angle * COUNTS_PER_RAD;
        self.command(Command::Off);
    }

    /// Advances the servo by `dt` seconds.
    ///
    /// `angle` (rad) and `velocity` (rad/s) describe the output shaft.
    ///
    /// The position loop is explicit, so `dt` has to be short against the
    /// loop's response: 1 ms works with the default gains, 10 ms does not.
    pub fn step(&mut self, angle: f64, velocity: f64, dt: f64) -> Output {
        let position = angle * COUNTS_PER_RAD + self.offset;
        let speed = velocity * COUNTS_PER_RAD;

        let wanted = match self.command {
            Command::Off => 0.0,
            Command::Current { target } => f64::from(target),
            Command::Position {
                goal,
                speed: speed_limit,
                acceleration,
                current_limit,
            } => {
                let (target, target_speed) = self.advance_setpoint(
                    position,
                    f64::from(goal),
                    unlimited_if_zero(f64::from(speed_limit) * SPEED_UNIT),
                    unlimited_if_zero(f64::from(acceleration) * ACCELERATION_UNIT),
                    dt,
                );
                let limit = f64::from(current_limit);
                (self.params.position_gain * (target - position)
                    + self.params.velocity_gain * (target_speed - speed))
                    .clamp(-limit, limit)
            }
        };

        // The supply voltage has to overcome the motor's back-EMF, so less
        // current is available in the direction the shaft is turning.
        let back_emf = self.params.stall_current * velocity / self.params.free_speed();
        let current = if self.command == Command::Off {
            0.0
        } else {
            wanted.clamp(
                -self.params.stall_current - back_emf,
                self.params.stall_current - back_emf,
            )
        };

        let settled = self.params.ambient_temperature
            + self.params.temperature_rise_at_stall * (current / self.params.stall_current).powi(2);
        self.temperature +=
            (settled - self.temperature) * (dt / self.params.thermal_time_constant).min(1.0);

        Output {
            torque: self.params.torque_constant() * current,
            readings: Readings {
                position: position.round() as i32,
                velocity: (speed / SPEED_UNIT).round() as i16,
                current: current.round() as i16,
                temperature: self.temperature.round() as u8,
            },
        }
    }

    /// Moves the setpoint toward the goal within the speed and acceleration
    /// limits (counts/s and counts/s²) and returns it.
    fn advance_setpoint(
        &mut self,
        position: f64,
        goal: f64,
        speed_limit: f64,
        acceleration_limit: f64,
        dt: f64,
    ) -> (f64, f64) {
        let (mut target, mut target_speed) = self.setpoint.unwrap_or((position, 0.0));

        if speed_limit.is_infinite() && acceleration_limit.is_infinite() {
            (target, target_speed) = (goal, 0.0);
        } else {
            let distance = goal - target;
            // The fastest speed from which the setpoint can still stop at the
            // goal, and never so fast that it passes the goal in one step.
            let wanted = speed_limit
                .min((2.0 * acceleration_limit * distance.abs()).sqrt())
                .min(distance.abs() / dt)
                .copysign(distance);
            let change = acceleration_limit * dt;
            target_speed += (wanted - target_speed).clamp(-change, change);
            target += target_speed * dt;
        }

        self.setpoint = Some((target, target_speed));
        (target, target_speed)
    }
}

fn unlimited_if_zero(limit: f64) -> f64 {
    if limit == 0.0 { f64::INFINITY } else { limit }
}
