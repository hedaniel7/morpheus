# Plan

This is the working plan for the simulation side of Morpheus. The README
describes the overall idea; this file records what we found when we looked at
simulating the hand, what we decided, and what to do next.

Status as of 2026-12-05: step 1 is done except for the open points in 1.6. Next is step 2.

## Decision: MuJoCo

We use [MuJoCo](https://mujoco.org/) as the physics engine.

- Upstream publishes a MuJoCo model of the hand
  ([aero-open-sim](https://github.com/chestnut-robotics/aero-open-sim),
  Apache-2.0). Each finger is driven by one tendon routed over pulleys, with
  return springs, like the real hand.
- It loads and runs in MuJoCo 4.1 at about 10–16 µs per step with a rigid
  object, which is 60–180× faster than real time.
- The alternatives we looked at would all mean rebuilding the hand model:
  - **Rapier, Avian:** native Rust, but no tendons, no soft bodies, and
    game-grade contact forces.
  - **Drake:** the strongest contact model, including a cheap way to represent
    compliant objects. No Rust bindings and, as far as we know, no import of
    the tendon routing. First alternative if MuJoCo falls short.
  - **Genesis:** has no tendon support (checked in the v1.5.0 source), so the
    hand's tendons, tendon actuators and springs would be lost on import.
  - **SOFA:** best soft-material physics, but heavy and far from the Rust plan.
  - **Isaac Sim, Newton:** need NVIDIA GPUs.

We revisit this decision only if step 2 below shows that MuJoCo cannot produce
a usable softness signal.

## What we found

These come from quick tests against the upstream model, run in Python.

1. **The servos are not modelled.** Each actuator drives its tendon to a target
   length with very high stiffness and no force limit. The model cannot say
   what current a servo would draw, and it pushes on the cable (+29 N with the
   hand fully open), which a real cable cannot do.
2. **The model is tuned for RL speed.** It uses 10 ms steps, the Euler
   integrator and 5 solver iterations. That is probably too coarse for
   realistic forces.
3. **Tendon force is noisy with an empty hand.** While closing with nothing in
   the hand, the index tendon force moves between −7 N and −58 N because of
   springs, joint limits and self-contact. A rigid sphere is clearly
   detectable (about −53 N holding it, about −18 N empty at the same command),
   but grasp detection will need a baseline for the empty hand.
4. **Soft objects work but are expensive, and the signal is unproven.**
   MuJoCo's deformable ("flex") bodies were stable only with 1 ms steps, 50
   solver iterations and the `discrete` integrator. A 219-vertex soft sphere
   ran at about real time. In a crude test (no gravity, poor thumb placement)
   the spheres slipped out of the grasp, and tendon force barely differed
   between stiff, soft and no object. We have not yet shown that softness can
   be detected from tendon force.
5. **Rust bindings exist but lag.** `mujoco-rs` 7.2 targets MuJoCo 3.17; the
   tests above ran on 4.1, and soft-body behaviour changed between versions.

Useful facts from upstream:

- The servo pulley radius is 9 mm (SDK, `joints_to_actuations.py`).
- The firmware has a position mode (with speed, acceleration and torque
  limit) and a torque mode. It reports position, velocity, current and
  temperature per servo, and clamps torque when a servo runs hot.

## Next steps

1. **Servo model.** Detailed below.
2. **Grasp test scene.** Gravity on, object resting in the palm, thumb opposing
   the fingers. Use it to check whether tendon force (and later simulated
   current) tells rigid, stiff and soft objects apart. This decides whether
   MuJoCo stays.
3. **Rust feasibility.** Covered by step 1.2 below.

## Step 1: servo model

The servo model accepts the firmware's commands and produces the four readings
the firmware reports. It is what turns tendon tension into a current reading.

### 1.1 Write down what we are modelling

Done, in `simulation/SERVO.md`. The points that change the rest of the plan:

- The firmware's "torque" is a current. The torque limit, the torque command
  and the current reading are the same quantity in the same unit. The servo
  model should work in current and derive torque from it.
- No official datasheet was found. The scale of the current reading is in
  doubt: the documented 6.5 mA per unit does not fit the 1.3 A stall current.
- The default speed limit is effectively no limit, and the firmware has no
  command for acceleration.
- The firmware caches readings every 10 ms and applies the thermal limit only
  when a command arrives.

### 1.2 Check that Rust can drive MuJoCo

Done. `simulation/examples/hand_check.rs` loads the upstream hand through
`mujoco-rs` 7.2, closes and reopens it, and reads tendon lengths and actuator
forces. The simulation stays in Rust.

- It runs on MuJoCo 3.17.0, the version the bindings target, at about 20 µs
  per step. The forces match finding 1 (+29 N on the index tendon with the
  hand open).
- On macOS the bindings cannot download the official MuJoCo build. The crate
  uses their `download-static-mujoco` feature, which fetches a static build
  from the binding author's fork.
- The right-hand model is copied into `simulation/model/`, so we edit it in
  place instead of overlaying upstream.
- Not covered: soft bodies. That is where 3.17 and 4.1 differ, and it matters
  for step 2.

### 1.3 and 1.4 The servo model as a standalone Rust crate

Done, in `servo/`. It has no MuJoCo dependency and is tested against a
simulated shaft.

- Input per time step: the command, the shaft angle and velocity, and the time
  step. Output: the motor torque and the four readings.
- Current is the internal quantity. Position mode is a position loop that
  asks for a current, capped at the limit; torque mode asks for it directly.
  Back-EMF then limits the current available at speed, and torque follows
  from current.
- The crate does not apply friction or inertia. It provides both as
  parameters, and the physics engine has to give them to the spool (step 1.5).
- The position loop is explicit and needs a time step near 1 ms.
- Guessed and waiting for hardware: the loop gains, the thermal constants and
  the scale of the current reading.

### 1.5 Connect it to the hand model

Done. `morpheus_simulation::Hand` steps the model in `simulation/model/` with
seven servos. The model changes are listed in `simulation/model/README.md`.

- Each cable runs from a spool, which carries the servo's rotor inertia and
  friction. A cable has a maximum length and goes slack below it, so it
  cannot push.
- The thumb abduction servo drives its joint directly.
- At start-up the spools wind up the slack, so the open hand reads the
  firmware's `extend` positions. A finger then closes fully within the
  firmware's 3278 counts.
- The simulation runs with 1 ms steps at about 18 µs per step.

### 1.6 Validate without hardware

Partly done, in `simulation/tests/hand.rs`.

- Passes: the cables never push, a cable goes slack when the spool outruns
  the finger, and a stalled finger reads exactly the current limit while its
  cable carries the matching tension.
- **Closing is too slow.** An empty finger closes in 0.8 s. Upstream quotes
  about 1.2 open-close cycles per second, which is 0.4 s. The cause is the
  upstream joint damping: moving an empty finger takes about half the servo's
  pull, so the servo runs at half speed. With a tenth of the damping it takes
  0.6 s, but the joints then close in a different order. We keep the upstream
  values until we can compare with the real hand.
- **End stops cause tension peaks.** When a joint reaches its limit at speed,
  the spool's momentum loads the cable with up to 570 N for a few
  milliseconds. The real cable is rated for 680 N. Whether the real hand sees
  such peaks is unknown.
- Not done: fingertip force (about 12 N on the real hand). It needs an object
  to press on and moves to step 2.
- Not done: the comparison with the upstream actuators. They command tendon
  length directly, so there is no current to compare.

### 1.7 List what must be calibrated on the real hand

Friction, the torque-to-current relation, the position loop gains and the
empty-hand baseline can only be confirmed with measured current traces. So
can the finger joint damping and the closing time (see 1.6). The full list is
the table of unknowns in `simulation/SERVO.md`.

## Open questions

- How the control code connects to the simulation (virtual serial port, TCP,
  or something else).
- Which MuJoCo version to standardise on, given the gap between the Rust
  bindings and the current release.
- Whether softness can be detected from tendon force at all (step 2).
