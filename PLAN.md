# Plan

This is the working plan for the simulation side of Morpheus. The README
describes the overall idea; this file records what we found when we looked at
simulating the hand, what we decided, and what to do next.

Status as of 2026-12-07: step 1 (except 1.6 hardware calibration), step 2,
Milestone 1 (viewer/MP4), Milestone 2 (floating-hand pick-and-lift for can and
mug), Milestone 4's first real-asset baseline (Google Scanned Objects kitchen
counter + RoboCasa `DishRack037` wire dish rack with upright plate
pick-and-place), and the move to **MuJoCo 4.1.0** (macOS + Linux via
`hedaniel7/mujoco-rs@mujoco-4.1` and `scripts/setup-mujoco.sh`) are in place on
the feature branches. Drake (`origin/drake-spike`) and other area-contact
options are parked in `IDEAS.md`. Next is connecting `control/` v1 to the real
scanned objects and dish rack, polishing the grasp/place trajectories, and then
wake/dream adaptation.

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
  for step 2. Step 2 tried them on 3.17, see 2.3.
- The same feature also works on Linux (x86-64). The workspace uses the 2024
  edition, so it needs Rust 1.85 or newer.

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
- Fingertip force (about 12 N on the real hand) is checked in step 2, see
  2.2.
- Not done: the comparison with the upstream actuators. They command tendon
  length directly, so there is no current to compare.

### 1.7 List what must be calibrated on the real hand

Friction, the torque-to-current relation, the position loop gains and the
empty-hand baseline can only be confirmed with measured current traces. So
can the finger joint damping and the closing time (see 1.6). The full list is
the table of unknowns in `simulation/SERVO.md`.

## Step 2: grasp test scene

### 2.1 The scene

`simulation/model/scene_grasp.xml` adds an object to the hand, and
`simulation/src/scene.rs` sets the object's shape, size, place on the palm
and stiffness before the model is compiled. Tests are in
`simulation/tests/grasp.rs`. `cargo run --release --example grasp_check`
prints the numbers below in about ten seconds.

- Gravity points into the palm, as if the hand were held palm up. The palm is
  tilted 20° in the model's frame, and with gravity along −z the object slid
  off toward the fingertips.
- The object is a rigid body. Its stiffness comes from MuJoCo's soft contacts,
  set by the contact time constant (`solref`). It behaves like a rigid core
  under a skin that gives by a few millimetres.
- **Power grasp:** a cylinder of 20 mm radius across the palm. The thumb turns
  across the palm, then the four fingers wrap the cylinder against the palm.
  This grasp is robust: of 15 sizes and places (16 to 24 mm radius, 10 to
  20 mm along the palm) it dropped only the 16 mm cylinder at 10 mm, and the
  22 mm one at 10 mm when its contacts were soft. The thumb does not touch the
  cylinder.
- **Opposed grasp:** a ball of 30 mm radius. The thumb turns across, then
  flexes while the fingers close, and holds the ball against the middle,
  ring and little fingers. The index finger mostly misses the ball. This
  grasp is fragile: the ball shifts by 9 to 14 mm, and with softer contacts
  the index and little fingers slide off.
- Balls in a power grasp are pushed out of the hand. In the opposed grasp above
  (30 mm at 20 mm, without `thumb_tendon`), the ball also slowly drifted under
  the thumb onto the wrist after ~3 s; pre-curling `thumb_tendon` at `t = 0`
  holds all 16 tested combinations of `r = 22..30 mm` and `offset = 25..40 mm`
  with ≤ 0.01 mm drift from 2 to 5 s (`offset = 20 mm` still rolls behind the
  palm ridge). Tested across radii 22–30 mm in `simulation/tests/grasp.rs`.

### 2.2 Results

All at the default current limit of 700, unless stated otherwise. (The numbers
below were measured on `condim="3"` before Milestone 2 enabled `condim="6"`;
with `condim="6"` the 20 mm cylinder squeeze is 580–622 / 615–645 / 657–673
counts and fingertip force is 7–9 N at limit 700 and 13–15 N at limit 1000,
with the same qualitative conclusions.)

- **Current shows contact, not stiffness.** A finger stopped by an object
  reads exactly the current limit, whatever the object. An empty finger
  closes fully and reads about 200. So the current reading tells a full hand
  from an empty one. That holds only for the fingers: the two thumb flexion
  channels never reach their `grasp` positions, and read 555 and 633 even with
  nothing in the hand.
- **Stiffness range.** A contact time of 0.004 s (the shortest the 1 ms step
  allows) gives about 30 to 50 kN/m per fingertip contact, and the fingertip
  presses in by about 0.2 mm. 0.01 s gives about 10 kN/m and 0.8 mm, 0.02 s
  about 4 kN/m and 3 mm. From 0.05 s on, the fingers push through the object
  and close fully. Objects that give by more than a few millimetres cannot be
  represented this way.
- **Squeeze.** Grasping at limit 300 and raising the limit to 700 closes the
  fingers further. On the 20 mm cylinder they close by 600 to 640 counts
  when it is rigid, 660 to 720 at about 10 kN/m, and 730 to 750 at about
  4 kN/m. Even on the rigid cylinder that is about 9 mm of cable: the finger
  itself curls further when the tension rises, because one cable works
  against the springs of three joints.
- **Size matters as much as stiffness.** The same squeeze on rigid cylinders
  of 16 to 24 mm radius gives 800 to 500 counts. A small rigid cylinder takes
  more squeeze than a 4 kN/m one of 20 mm. Without knowing the size, the
  squeeze cannot tell rigid from stiff. The position where the fingers stop
  depends on size, so it might supply it; we have not tried that.
- **Contact transient.** We also measured how far a finger travels between
  first contact and stall, sampled every 10 ms as the firmware does. It
  varied from 21 to 192 counts across sizes for rigid objects alone, more than
  the effect of stiffness, so it is not kept.
- **Fingertip force.** At limit 700 each finger presses on the rigid cylinder
  with 6 to 10 N, at limit 1000 with 12 to 17 N. The real hand is quoted at
  about 12 N. This depends on the guessed scale of the current reading
  (`simulation/SERVO.md`).

### 2.3 Soft bodies on MuJoCo 3.17

MuJoCo 3.17 has deformable ("flex") bodies, so we tried a soft ball of 60 mm
before deciding about 4.x.

- 3.17 refuses flex elasticity with the implicit integrators the hand uses.
  It needs the Euler integrator. The hand on its own runs stable under Euler.
- With 1 ms steps and 5 × 5 × 5 vertices, only a Young's modulus of 3 kPa was
  stable. That ball is too soft to hold: the fingers closed through it. At
  10 kPa the simulation needed 0.25 ms steps. At 30 kPa it diverged even
  then. Finer meshes diverged sooner.
- Soft foams are, as far as we know, at least tens of kPa. So 3.17 cannot
  simulate the soft objects step 2 is about.

### 2.4 What this means

On 3.17 the readings do not separate rigid from stiff objects of unknown size.
That is mostly the hand, not MuJoCo: the finger's own give is larger than what
an object that gives by a few millimetres adds. Soft objects, which give by
centimetres, should change the readings far more, but they need MuJoCo 4.x.

So step 2 has not shown that MuJoCo cannot produce a usable softness signal.
It has shown that answering the question needs soft bodies, which is the
condition the plan set for forking or updating the Rust bindings. The options:

- Fork `mujoco-rs` or ask upstream about 4.x, and repeat 2.2 with soft balls.
- Stay on 3.17 and first test whether the stop position gives the object's
  size, which would make the squeeze usable for stiff objects.

## Next milestones (2026-12-06)

Decision: **MuJoCo 4.1.0 in Rust** is the single main simulator (native cables
and tension, fast rigid physics, one Rust workspace on Linux and macOS). A
hydroelastic spike in Drake (`origin/drake-spike`) confirmed clean area-based
contact surfaces (`1e5`–`1e7` Pa), but rebuilding the tendon routing in Python
would add unnecessary complexity for v1; Drake, Newton + MuJoCo Warp, and
`mujoco_contact_surfaces` are parked in `IDEAS.md` as future test worlds.

1. **Viewer and video (done).** `cargo run --release --example grasp_view`
   opens a live MuJoCo window playing the cylinder (`--ball` for the ball)
   grasp in real time with servo telemetry printed alongside. `--record
   out.mp4` saves a 50 fps clip via `MjRenderer` + `ffmpeg`.
2. **Floating hand pick-and-lift on MuJoCo 4.1 (done).** `scene_pick.xml` puts
   a can or ceramic mug on a table under normal gravity and welds the hand's
   wrist mount to a mocap handle. `cargo run --release --example pick_demo`
   approaches, grasps (with light thumb opposition), lifts 12.5 cm, carries
   12 cm sideways, places upright, and releases cleanly (tested in
   `simulation/tests/pick.rs`, including a 3 kg slip/drop test). Hand collision
   geoms use `condim="6"` (`0.02` torsional, `0.002` rolling friction, on the
   calibration list in `simulation/SERVO.md`).
3. **Proprioceptive grasp v1 (`control/`, in progress).** Rigid objects,
   floating wrist, object pose read once before approach as a camera stand-in.
   `control/` depends on no physics engine — only a `Hand` trait in firmware
   units (10 ms ticks, 0..65535 positions, raw current). Includes idle
   calibration, contact and tension estimation from current, adaptive slip /
   too-heavy handling on mugs of unknown mass and friction, and attempt logging
   so wake/dream can sit directly on top in v2.
4. **Real scanned household objects & wire dish rack (v1 baseline done).**
   `scripts/setup-objects.sh` fetches curated real 3D-scanned, textured MuJoCo
   assets (Google Scanned Objects via `kevinzakka/mujoco_scanned_objects`,
   CC-BY 4.0 / MIT) plus the RoboCasa Lightwheel wire dish rack (`DishRack037`,
   Apache-2.0, extracted via HTTP range requests without downloading the full
   archive). Two scenes in `simulation/src/objects.rs`:
   - **Kitchen counter → porcelain tray** (`scene_kitchen.xml`,
     `examples/kitchen_demo.rs`, `tests/kitchen.rs`): coffee jar, ceramic mugs,
     and cup lift, carry 20 cm, and land upright (`0.4°–2.0°` tilt).
   - **Wire dish rack → counter** (`scene_dish_rack.xml`,
     `examples/dish_rack_demo.rs`, `tests/dish_rack.rs`): uses `DishRack037`'s
     160 per-wire box collision geoms (skipping its 32 coarse CoACD hulls that
     would bridge across plate slots) so a scanned ceramic salad plate stands
     stably upright in the center slot alongside a drying mug. A first scripted
     rim pinch, vertical lift, cubic-Bezier carry/pitch, and flat placement
     passes end-to-end (`0.4°` final tilt). **Known limitation:** the rim grasp
     and release/placement choreography is still visually awkward and open-loop;
     smoothing the hand motion, handling slot snagging on wider plates, and
     wiring `control/` onto the scene are next.
5. **Wake/dream, arm + camera, and hardware calibration (v2).** System
   identification and simulated practice between attempts, PiPER arm + camera
   replacing the floating wrist and oracle pose, and real-hand current traces
   to anchor the servo, spring and friction parameters in `simulation/SERVO.md`.

## Open questions

- Why the thumb flexion channels stall short of `grasp` with an empty hand
  (step 2.2).
- Real-hand calibration values (current scale, gearbox friction, finger joint
  damping, contact rolling friction — see `simulation/SERVO.md`).
- When to bridge `control/` over USB serial / TCP for the real firmware (v1
  starts with the in-process Rust `Hand` trait).
- Whether area-based contact (Drake, Newton + MuJoCo Warp, or a 4.1 port of
  `mujoco_contact_surfaces`) is needed once rigid-object manipulation works.
