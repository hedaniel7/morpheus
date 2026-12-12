# Morpheus Drake Twin (`reBot B601-RS` + Aero Hand Open)

High-fidelity `pydrake` hydroelastic physics twin for Seeed's **reBot B601-RS**
6-DOF arm mounted with the **5-finger Aero Hand Open** (built to verify grasps,
contact penetration, and joint torques alongside MuJoCo).

## Quick start

Requires `.rebot/Rebot_Arm_description/RS` (via `scripts/setup-rebot.sh`) and
`.objects/` (via `scripts/setup-objects.sh`).

```sh
uv sync --directory drake --python 3.12
uv run --directory drake pytest -v
uv run --directory drake python examples/grasp_demo.py --object cylinder --video .demos/drake_arm_grasp.mp4
uv run --directory drake python examples/grasp_demo.py --object mug --video .demos/drake_mug_grasp.mp4
```

## Architecture

- **`morpheus_drake/rebot_arm.py`**: strips the stock 2-jaw gripper so `link6`
  ends at the shared `ee_flange` mount (`[-0.019, -0.002, 0.031]`, `-90°` around Y),
  converts the arm's `.STL` meshes once to `.obj` with vertex normals in
  `.obj_cache/`, keeps `joint2`/`joint3` lower limits at `0.0 rad`, and adds the
  6 RoboStride torque actuators (`±36 N·m` on J1–J3, `±14 N·m` on J4–J6).
- **`morpheus_drake/aero_hand.py`**: loads `simulation/model/right_hand.xml`
  cleanly onto `ee_flange` with zero warnings and drives all 4 underactuated
  fingers (`τ = r·T` tendon model + PIP/DIP coupling, implicit SAP damping) plus
  the active opposing thumb.
- **`morpheus_drake/grasp_scene.py`**: full curved $C^2$ spline approach,
  hydroelastic grasp, and curved lift-and-carry on both the shared cross-sim
  cylinder (`x = 0.45 m, r = 4 cm, h = 10 cm, 0.30 kg, μ = 0.50`) and the real
  3D-scanned yellow ceramic mug (`Room_Essentials_Mug_White_Yellow`), logging
  honest penetration depth (mm), hydroelastic patch area (mm²), contact forces,
  and peak arm torques.
- **`morpheus_drake/mcp_backend.py`**: `DrakeRobotSession` implementing the
  shared 7-tool MCP robot interface (`look`, `pixel_to_table` via real RGB-D
  depth unprojection, `move_hand`, `thumb_across`, `close_hand`, `open_hand`,
  `reset`) with continuous MP4 frame recording and zero ground-truth leakage.
- **`morpheus_drake/live_runner.py`**, **`OPERATOR.md`**, **`LEARNINGS.md`**:
  frozen daemon + 7-command CLI used by blind LLM operators to run live
  perception-action-learning loops on the yellow ceramic mug and 43 mm ramekin.
