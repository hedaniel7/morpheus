# Plan

This is the working plan for the simulation side of Morpheus. The README
describes the overall idea; this file records what we found when we looked at
simulating the hand, what we decided, and what to do next.

Status as of 2026-12-05: step 1.2 is done, step 1.1 is in `simulation/SERVO.md`.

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

### 1.3 Define the servo model as a standalone Rust crate

No MuJoCo dependency, so it can be unit tested alone and reused with another
engine.

- Input per time step: the current command, the spool angle and velocity, and
  the time step.
- Output: the torque the servo applies, and the reported position, velocity,
  current and temperature.

### 1.4 Implement in layers, testing each

1. Position mode: follow the commanded speed and acceleration, with a position
   loop that produces torque, clamped to the torque limit.
2. Torque mode.
3. Motor limits: available torque drops as speed rises.
4. Current: calculated from torque, plus friction losses, quantised to the
   servo's reporting units. This is the layer that serves the goal of
   modelling current faithfully.
5. Temperature: a simple heating and cooling model, enough to trigger the
   firmware's hot-motor torque clamp. Lowest priority.

### 1.5 Connect it to the hand model

- Replace the upstream tendon-length actuators with force actuators that can
  only pull.
- Convert between spool angle and tendon length using the 9 mm pulley radius.
- The thumb abduction servo drives its joint directly and needs its own case.
- Edit the copy in `simulation/model/` and list each change in its README.
- Tighten the simulation settings (smaller time step, more solver iterations).

### 1.6 Validate without hardware

- The cable never pushes.
- An empty hand closes in the time the speed setting implies.
- Stalling against a rigid object gives the current that matches the torque
  limit.
- Fingertip force and closing speed are in line with what upstream publishes
  for the real hand.
- Rerun the open/close sweep and compare with the idealised upstream
  actuators.

### 1.7 List what must be calibrated on the real hand

Friction, the torque-to-current relation, the position loop gains and the
empty-hand baseline can only be confirmed with measured current traces.

## Open questions

- How the control code connects to the simulation (virtual serial port, TCP,
  or something else).
- Which MuJoCo version to standardise on, given the gap between the Rust
  bindings and the current release.
- Whether softness can be detected from tendon force at all (step 2).
