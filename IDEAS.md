# Ideas

A loose collection of ideas for Morpheus. Nothing here is a promise. Some will
end up in the code, most won't. Add new ones at the bottom of a section.

## The core idea: wake and dream

The hand learns a household task in a few real attempts and dreams in between.

- **Wake:** a real attempt. We log position and current of all seven motors,
  and whether it worked.
- **Dream:** between attempts, the robot uses that log to narrow down what it
  didn't know about the object (mass, friction, how fragile it is). Then it
  practises in simulation against those guesses and keeps only what actually
  improved. Then it tries again for real.

Dreaming here is not a language model. It is estimation plus practice in
simulation.

Where it comes from:

- [Language Models Need Sleep](https://arxiv.org/abs/2606.03979) (Behrouz,
  Hashemi, Javanmard, Mirrokni; Google Research), with a
  [blog post](https://research.google/blog/the-sleep-framework-a-new-way-for-llms-to-retain-knowledge-in-continual-learning/).
  The model alternates between wake and sleep. While asleep it moves new
  knowledge into fresh memory without overwriting the old, and trains on
  examples it makes up itself, keeping only those that help.
- [Generaloid](https://github.com/iambodha/Hacklab-Robotics-Hackathon-2), the
  winner of HackLab Robotics Hackathon II, which carried the same wake/sleep
  principle over to a robot.

How the paper maps onto the hand:

| Paper | Hand |
|---|---|
| Wake | a real attempt |
| Short-term memory | the attempt log (currents, positions, outcome) |
| New memory, nothing erased | a new profile per kind of object; old ones stay valid |
| Clearing short-term memory | drop the raw log once it is consolidated |
| Dreaming, keeping what helps | simulated attempts between real ones; keep only what improves |

Open question: does what the hand learned on mugs help it with plates?

## Touch without touch sensors

- Grip force from motor current: current, then motor torque, then tendon
  tension, then joint torques. Calibrate in free motion first, because the
  tendons have friction and the fingers have return springs.
- Which contacts can we tell apart from current alone, and which not?
- Signatures for slip, snag, too heavy and about to crush.
- Ground truth: a kitchen scale, or a 3D-printed porous lattice cube as a cheap
  tactile sensor (inspired by MIT's "fluidic innervation" work).
- Later: force on the whole arm from its joint torques
  (generalized-momentum observer).

## Simulation

- MuJoCo with the official Aero Hand model, mounted on a simulated arm
  (AgileX PiPER from MuJoCo Menagerie).
- Find the missing physics: where does the simulation disagree with the real
  hand, and why? Candidates: tendon friction around the pulleys, servo
  friction, latency, current measured in coarse steps.
- Don't test the dreaming against the exact simulator it dreams in. If the
  "real world" in simulation is a copy of the dream world, everything looks
  better than it is. Give the test world a few deliberate differences.
- Two ways into the simulation: through the hand's protocol (real time, for
  testing the driver) and as a direct library (much faster than real time,
  for dreaming).
- Many rollouts on the GPU with MuJoCo Warp, later.
- **Drake as a second test world (`origin/drake-spike`):** hydroelastic contact
  surfaces work cleanly from soft foam to stiff objects, so once the control
  code works against MuJoCo, Drake can serve as an independent cross-simulator
  check (needs our own tendon model).
- **Newton + MuJoCo Warp for area-based contact:** implements Drake-style
  pressure-field contact on SDFs with `SolverMuJoCo` and imports spatial
  tendons, but requires Python and an NVIDIA GPU (CUDA) — parked until we need
  hydroelastic contact beyond the cross-platform Rust v1.
- **`mujoco_contact_surfaces` plugin for MuJoCo:**
  [ubi-agni/mujoco_contact_surfaces](https://github.com/ubi-agni/mujoco_contact_surfaces)
  (Bielefeld, [paper](https://arxiv.org/abs/2501.08077)) wraps Drake's
  hydroelastic contact surfaces as a MuJoCo C++ plugin (built for MuJoCo 3.x /
  `mujoco_ros_pkgs`). Potentially loadable through the MuJoCo C API (and thus
  from Rust) if ported to 4.1 — worth revisiting if we ever want area-based
  contact directly inside MuJoCo.
- **Soft fingertips as a flex skin:** MuJoCo 4.x supports implicit deformable
  `flexcomp` meshes; modelling compliant fingertip pads instead of making the
  whole object deformable could give more realistic contact patches later.

## Learning

- A small learned policy for the skills, trained by dreaming.
- A small transformer that adapts from the attempt history alone, without
  changing its weights (in-context learning).
- A small vision-language-action model, fine-tuned with LoRA.
- A handful of demonstrations with a Quest 3S headset, made force-aware with
  the motor currents.
- A vision-language model as a slow planner on top: which object next.

## Hardware and firmware

- Our own firmware in Rust with Embassy. Same protocol first, then streaming
  telemetry instead of polling.
- A safety filter that keeps tendon forces within limits (control barrier
  function). Tendons can only pull, never push.
- Redesign a finger so its forces are easier to read from current.

## Tasks

A rough ladder, easiest first:

1. An upright mug out of a dish rack
2. Cutlery into a drawer organizer
3. Plates out of the rack slots
4. A mixed rack

Later: stacking cups, pairing socks, packing a box, unpacking groceries,
washing up, folding clothes.

## Long-term

- **Hand versus parallel gripper, measured by throughput.** Most kitchen
  manipulation work uses parallel grippers; Morpheus uses a multi-fingered
  hand on purpose. Run both on the same kitchen tasks in simulation, for
  example in RoboCasa's MuJoCo kitchens, and score them by throughput:
  finished tasks per minute, failures and retries included, not only the
  success rate. Pulkit Agrawal (MIT) argues that throughput should be the
  main metric and that a robot's redundancy helps it. Whether more fingers
  really raise throughput is the question to answer, not the premise. The
  comparison serves a statement about the hand; it should not become a
  benchmark for its own sake (see Parked). Touch sensing would come much
  later.

## Parked

Ideas we looked at and put aside, so we don't rediscover them every week:

- Grasping chess pieces. Not everyday enough.
- Simulator showdowns (Drake vs MuJoCo) and benchmarks as the goal itself.
- A hand-engineered search over contact modes. We prefer something learned.
- Squeezing to a target force as a goal on its own. Too small.

## References

Short offline notes on key papers so any contributor or agent can read the
relevant facts without fetching PDFs. Full PDF copies can be kept locally in
`.papers/` (gitignored).

- **Aero Hand Open** — Wang et al., *Aero Hand Open: A Simulation-Ready
  Tendon-Driven Hand for Dexterous Manipulation Learning*, Chestnut Robotics
  ([arXiv:2608.28578](https://arxiv.org/abs/2608.28578),
  [repo](https://github.com/chestnut-robotics/aero-hand-open), 2026).
  - Ships the MuJoCo model via MuJoCo Menagerie (16 hinge joints, 20 spatial
    tendons, 7 actuators), an identified bidirectional actuation map (including
    3-way thumb coupling), and a MuJoCo Playground + Brax PPO environment.
  - Confirms hardware figures: 7× HLS3606M servos (0.59 N·m stall on 9.0 mm
    spool → ~66 N max cable tension, 680 N Kevlar/Vectran cable), ESP32-S3,
    20 ms hardware sampling period in their RL loop.
  - Transfers in-hand rotation of a 50 mm, 69.2 g cube zero-shot from sim to
    real without fine-tuning or state estimation.
  - Relevant to Morpheus: **servo current is never used as an input** (and
    torque/energy reward terms were weighted zero), so proprioceptive current
    sensing on this hand is genuinely unexplored in the upstream release.
