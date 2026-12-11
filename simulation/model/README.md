# Hand model

MuJoCo model of the right Aero Hand Open, copied from
[aero-open-sim](https://github.com/Chestnut-Robotics/aero-open-sim) at commit
`dfeff43507fe82f515fed81592070e39a9bb92f6` (2025-11-17), directory `mujoco/`.
Licensed under Apache-2.0, see `LICENSE`.
Companion paper: Wang et al., *Aero Hand Open: A Simulation-Ready Tendon-Driven
Hand for Dexterous Manipulation Learning*
([arXiv:2608.28578](https://arxiv.org/abs/2608.28578), 2026).

Copied: `right_hand.xml`, `scene_right.xml` and the meshes they reference.
Not copied: the left hand and the unused meshes.

## Changes from upstream

In `right_hand.xml`:

- **Spools:** each of the six cables now starts at a spool, a slider that
  carries the servo's rotor inertia and friction. The spools for the two
  thumb cables sit on the thumb base, where upstream starts those cables.
- **Cables:** the six actuated tendons have a maximum length and no minimum,
  so they pull and go slack but never push.
- **Actuators:** the seven tendon-length and joint-angle actuators are
  replaced by force actuators on the spools and a torque actuator on the
  thumb abduction joint, in the firmware's channel order.
- **Thumb abduction joint:** friction raised to the servo's 0.077 N·m.
- **Sensors:** the tendon length sensors are replaced by cable tension
  sensors.
- **Solver:** 1 ms time step, `implicitfast` integrator and default solver
  iterations, instead of 10 ms, Euler and 5 iterations.
- **Joint limits:** stiffer (`solreflimit="0.004 1"`). With the upstream
  limits a finger's first joint was pulled 0.03 rad past its end stop, where
  the cable's routing around the joint jumps by 8 mm.
- **Contact friction:** changed the hand's default collision geoms to
  `condim="6" friction="0.8 0.02 0.002"`. Upstream left `condim` at the
  default `3` (sliding friction only, no torsional or rolling friction), and
  its `tip` and `thumb_tip` defaults were unused. Because MuJoCo takes the
  higher friction of the two contacting geoms (and our test objects already
  had sliding friction `1.0`), the main effect on grasps is enabling torsional
  and rolling friction via `condim="6"`. The `0.02` / `0.002` values are
  guesses and belong on the calibration list (`simulation/SERVO.md`).

In `scene_right.xml`:

- The `home` keyframe is removed. It no longer fits the model's joints and
  actuators.

## Known problems kept from upstream

- Every finger joint carries the full rotor inertia of a servo as armature.
  With the spools this inertia is counted twice. Removing it made the solver
  violate the joint couplings and cable limits, so it stays for now.
- The joint damping is high. Moving an empty finger takes 23 N to 34 N of
  cable tension, about half of what the servo can pull.
- The thumb cables start on the thumb base, so turning the thumb sideways
  does not pull on them as it does on the real hand.
- Empty fingers do not reopen at the MCP joint after closing: `mcp_spring` has
  `springlength="0.011376"` (longer than its ~7.7 mm open length and stretched
  by < 1 mm at 90°), producing < 0.005 N·m of opening torque against
  `frictionloss="0.02"` N·m. Upstream masked this with pushing tendon actuators;
  with pull-only cables, MCP stays bent until we recalibrate `mcp_spring` and
  joint friction against the real hand.

## Added

- `scene_grasp.xml`: the grasp test scene. Gravity points into the palm, and
  a free object rests on it. `simulation/src/scene.rs` sets the object's
  shape, size, place and contact stiffness. See PLAN.md, step 2.
- `scene_pick.xml`: table pick-and-lift scene with normal gravity, a table at
  `z = 0`, a can-sized upright cylinder, and a mocap handle welded to the
  wrist mount. See PLAN.md, Milestone 2.
