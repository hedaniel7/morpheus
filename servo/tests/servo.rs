//! Tests of the servo against a simulated output shaft.

use morpheus_servo::{COUNTS_PER_RAD, Command, MID_POSITION, Output, Params, SPEED_UNIT, Servo};

const DT: f64 = 0.001;

/// An output shaft with the servo's inertia and friction, plus a load.
struct Shaft {
    angle: f64,
    velocity: f64,
    /// The shaft cannot turn past this angle.
    stop: f64,
    /// Torque from a spring pulling the shaft back to zero, per rad.
    spring: f64,
}

impl Shaft {
    fn free() -> Self {
        Self {
            angle: 0.0,
            velocity: 0.0,
            stop: f64::INFINITY,
            spring: 0.0,
        }
    }

    /// Steps the servo and the shaft together.
    fn step(&mut self, servo: &mut Servo) -> Output {
        let output = servo.step(self.angle, self.velocity, DT);
        let friction = servo.params().friction_torque();
        let inertia = servo.params().rotor_inertia;

        let applied = output.torque - self.spring * self.angle;
        if self.velocity == 0.0 && applied.abs() <= friction {
            return output;
        }
        let direction = if self.velocity != 0.0 {
            self.velocity
        } else {
            applied
        };
        let before = self.velocity;
        self.velocity += (applied - friction.copysign(direction)) / inertia * DT;
        if before * self.velocity < 0.0 {
            // Friction stops the shaft, it does not reverse it.
            self.velocity = 0.0;
        }
        self.angle += self.velocity * DT;
        if self.angle >= self.stop {
            self.angle = self.stop;
            self.velocity = 0.0;
        }
        output
    }

    fn run(&mut self, servo: &mut Servo, seconds: f64) -> Output {
        let mut output = self.step(servo);
        for _ in 1..(seconds / DT).round() as usize {
            output = self.step(servo);
        }
        output
    }
}

fn position(goal: i32, speed: u16, acceleration: u8, current_limit: u16) -> Command {
    Command::Position {
        goal,
        speed,
        acceleration,
        current_limit,
    }
}

fn servo() -> Servo {
    Servo::new(Params::default())
}

#[test]
fn off_applies_no_torque() {
    let mut servo = servo();
    let output = servo.step(1.0, 2.0, DT);
    assert_eq!(output.torque, 0.0);
    assert_eq!(output.readings.current, 0);
}

#[test]
fn position_mode_reaches_the_goal_without_overshoot() {
    let mut servo = servo();
    let mut shaft = Shaft::free();
    servo.command(position(3278, 0, 0, 700));

    let mut furthest = 0;
    for _ in 0..1000 {
        furthest = furthest.max(shaft.step(&mut servo).readings.position);
    }
    let readings = shaft.step(&mut servo).readings;

    assert!((readings.position - 3278).abs() <= 6, "{readings:?}");
    assert_eq!(readings.velocity, 0);
    assert!(furthest <= 3278 + 20, "overshot to {furthest}");
}

#[test]
fn full_finger_travel_takes_about_half_a_second() {
    // 288° at the no-load speed of 0.09 s per 60° is 0.43 s, plus the time to
    // speed up and slow down.
    let mut servo = servo();
    let mut shaft = Shaft::free();
    servo.command(position(3278, 0, 0, 700));

    let mut steps = 0;
    while shaft.step(&mut servo).readings.position < 3278 - 30 {
        steps += 1;
        assert!(steps < 1000, "did not arrive");
    }
    let seconds = f64::from(steps) * DT;
    assert!((0.43..0.6).contains(&seconds), "{seconds} s");
}

#[test]
fn position_mode_holds_the_current_limit_against_a_stop() {
    let mut servo = servo();
    let mut shaft = Shaft::free();
    shaft.stop = 1.0;
    servo.command(position(3278, 0, 0, 700));

    let output = shaft.run(&mut servo, 1.0);

    assert_eq!(shaft.angle, 1.0);
    assert_eq!(output.readings.current, 700);
    let expected = 700.0 * servo.params().torque_constant();
    assert!((output.torque - expected).abs() < 1e-9);
}

#[test]
fn current_rises_as_a_spring_load_is_wound_up() {
    let mut servo = servo();
    let mut shaft = Shaft::free();
    shaft.spring = 0.1;
    servo.command(position(2000, 0, 0, 700));

    let readings = shaft.run(&mut servo, 1.0).readings;

    // The spring pulls back with 0.1 N·m/rad at about 3 rad.
    let held = shaft.spring * shaft.angle;
    let friction = servo.params().friction_torque();
    let torque = f64::from(readings.current) * servo.params().torque_constant();
    // The reading is rounded to whole units.
    let rounding = servo.params().torque_constant();
    assert!(shaft.angle > 2.9, "{}", shaft.angle);
    assert!(
        (torque - held).abs() <= friction + rounding,
        "{torque} N·m against {held} N·m"
    );
}

#[test]
fn speed_limit_sets_the_travel_time() {
    let mut servo = servo();
    let mut shaft = Shaft::free();
    // 20 units are 1000 counts/s, so 2000 counts take 2 s.
    servo.command(position(2000, 20, 0, 700));

    let halfway = shaft.run(&mut servo, 1.0).readings;
    assert!((halfway.position - 1000).abs() < 30, "{halfway:?}");
    assert_eq!(halfway.velocity, 20);

    let end = shaft.run(&mut servo, 1.2).readings;
    assert!((end.position - 2000).abs() <= 6, "{end:?}");
}

#[test]
fn acceleration_limit_ramps_the_speed() {
    let mut servo = servo();
    let mut shaft = Shaft::free();
    // 10 units are about 990 counts/s².
    servo.command(position(4000, 0, 10, 700));

    let readings = shaft.run(&mut servo, 1.0).readings;

    assert!((readings.velocity - 20).abs() <= 1, "{readings:?}");
    assert!((readings.position - 495).abs() < 30, "{readings:?}");
}

#[test]
fn current_mode_applies_the_target_when_blocked() {
    let mut servo = servo();
    servo.command(Command::Current { target: -300 });

    let output = servo.step(0.0, 0.0, DT);

    assert_eq!(output.readings.current, -300);
    let expected = -300.0 * servo.params().torque_constant();
    assert!((output.torque - expected).abs() < 1e-9);
}

#[test]
fn free_running_matches_the_no_load_figures() {
    let mut servo = servo();
    let mut shaft = Shaft::free();
    servo.command(Command::Current { target: 1000 });

    let readings = shaft.run(&mut servo, 1.0).readings;

    let params = servo.params();
    assert!(
        (shaft.velocity - params.no_load_speed).abs() < 0.05,
        "{} rad/s",
        shaft.velocity
    );
    assert!(
        (f64::from(readings.current) - params.no_load_current).abs() <= 2.0,
        "{readings:?}"
    );
}

#[test]
fn stall_torque_at_the_output_matches_the_datasheet() {
    let servo = servo();
    let params = servo.params();
    let at_output = params.stall_current * params.torque_constant() - params.friction_torque();
    assert!((at_output - params.stall_torque).abs() < 1e-9);
}

#[test]
fn less_current_is_available_at_speed() {
    let mut servo = servo();
    servo.command(Command::Current { target: 1000 });
    let half_speed = servo.params().free_speed() / 2.0;

    assert_eq!(servo.step(0.0, half_speed, DT).readings.current, 500);
    // Driven backwards, the back-EMF adds to the supply voltage.
    assert_eq!(servo.step(0.0, -half_speed, DT).readings.current, 1000);
}

#[test]
fn readings_use_the_servo_units() {
    let mut servo = servo();
    let angle = 1000.4 / COUNTS_PER_RAD;
    let velocity = -3.0 * SPEED_UNIT / COUNTS_PER_RAD;

    let readings = servo.step(angle, velocity, DT).readings;

    assert_eq!(readings.position, 1000);
    assert_eq!(readings.velocity, -3);
    assert_eq!(readings.temperature, 25);
}

#[test]
fn calibrate_mid_sets_the_reported_position_and_switches_off() {
    let mut servo = servo();
    servo.command(Command::Current { target: 500 });

    servo.calibrate_mid(0.7);

    let output = servo.step(0.7, 0.0, DT);
    assert_eq!(output.readings.position, MID_POSITION);
    assert_eq!(output.readings.current, 0);
    let moved = servo.step(0.7 + 100.0 / COUNTS_PER_RAD, 0.0, DT);
    assert_eq!(moved.readings.position, MID_POSITION + 100);
}

#[test]
fn holding_700_overheats_and_500_does_not() {
    let ten_minutes = 600_000;
    let temperature_after_holding = |target| {
        let mut servo = servo();
        servo.command(Command::Current { target });
        (0..ten_minutes)
            .map(|_| servo.step(0.0, 0.0, DT).readings.temperature)
            .last()
            .unwrap()
    };

    assert!(temperature_after_holding(700) >= 70);
    assert!(temperature_after_holding(500) < 70);
}

#[test]
fn servo_cools_down_when_switched_off() {
    let mut servo = servo();
    servo.command(Command::Current { target: 1000 });
    let hot = (0..120_000)
        .map(|_| servo.step(0.0, 0.0, DT).readings.temperature)
        .last()
        .unwrap();
    servo.command(Command::Off);
    let cooled = (0..600_000)
        .map(|_| servo.step(0.0, 0.0, DT).readings.temperature)
        .last()
        .unwrap();

    assert!(hot > 100, "{hot}");
    assert!(cooled <= 26, "{cooled}");
}
