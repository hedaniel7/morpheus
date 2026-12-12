# Morpheus Drake Twin (`reBot B601-RS`)

High-fidelity `pydrake` physics twin for Seeed's **reBot B601-RS** 6-DOF arm
(designed to cross-check MuJoCo grasps and payloads).

## Quick start

Requires `.rebot/Rebot_Arm_description/RS` (from `Seeed-Projects/reBot-DevArm`)
and `.objects/` (from `scripts/setup-objects.sh`).

```sh
uv sync --directory drake --python 3.12
uv run --directory drake pytest -v
uv run --directory drake python examples/check_arm.py --out /tmp/drake_rebot_check.png
```

## What it handles

- **`morpheus_drake/rebot_arm.py`**: strips the stock 2-jaw gripper so `link6`
  ends at the clean `ee_flange` (`z = +9 mm`), converts the arm's `.STL` meshes
  once to `.obj` with vertex normals in `.obj_cache/`, aligns `joint2`/`joint3`
  lower limits (`-0.2 rad`) with `rs_arm.xml`, and adds the 6 RoboStride torque
  actuators (`±36 N·m` on J1–J3, `±14 N·m` on J4–J6).
- **`morpheus_drake/scene.py`**: wooden table, real 3D-scanned mug from
  `.objects/`, Drake `InverseKinematics`, torque-limited PD + exact gravity
  compensation controller, and headless VTK camera rendering.
