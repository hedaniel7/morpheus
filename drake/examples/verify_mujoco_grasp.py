"""Replay a MuJoCo-discovered grasp (`arm-mujoco` CEM search) inside Drake hydroelastic.

Used for honest Sim-to-Sim verification: does a grasp discovered in fast MuJoCo
still hold under Drake's strict hydroelastic contact patches and 36/14 N·m limits?
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from pydrake.all import RotationMatrix

from morpheus_drake.mcp_backend import DrakeRobotSession, hand_rotation

# Exact `power_grasp` site in `tetheria_mount` (`ee_flange`) coordinates from `arm-mujoco`.
MUJOCO_POWER_GRASP = np.array([0.15, 0.015, -0.01], dtype=float)

# Robust 5-world grasp discovered by `arm-mujoco` CEM dream search (`0968f0b`, 2026-12-12).
MUJOCO_ROBUST_5WORLD = {
    "yaw_deg": 30.42242691022049,
    "pitch_deg": 9.201637963289084,
    "roll_deg": -29.487028486491084,
    "height": 0.00892281443398504,
    "forward": -3.329871247734206e-05,
    "toward_palm": -0.019537389245516297,
    "back_along_fingers": 0.02703367359587512,
    "back_from_palm": 0.031103607078211967,
    "thumb_first": 0.37253746003483706,
    "current_limit": 812.8535271378153,
}


def replay_in_drake(
    params: dict,
    mug_center: np.ndarray = np.array([0.45, 0.0, 0.05]),
    video_path: Path | None = None,
) -> dict:
    """Replays `arm-mujoco` grasp parameters on Drake's hydroelastic cylinder scene."""
    sess = DrakeRobotSession(
        object_kind="cylinder",
        object_xy=(float(mug_center[0]), float(mug_center[1])),
        record=video_path is not None,
        label="EXP 3: SIM-TO-SIM (MUJOCO DREAM -> DRAKE)",
    )
    rot: RotationMatrix = hand_rotation(params["yaw_deg"], params["pitch_deg"], params["roll_deg"])
    R = rot.matrix()
    finger_axis = R[:, 0]
    palm_normal = R[:, 2]  # closing normal (+Y_world at zero angles)

    grasp_pt = (
        mug_center
        + np.array([0.0, 0.0, params["height"]])
        + params["forward"] * finger_axis
        + params["toward_palm"] * palm_normal
    )
    start_pt = (
        grasp_pt
        - params["back_along_fingers"] * finger_axis
        - params["back_from_palm"] * palm_normal
    )
    above_pt = start_pt + np.array([0.0, 0.0, 0.08])
    lift_pt = grasp_pt + np.array([0.0, 0.0, 0.15])

    # Convert MuJoCo `power_grasp` target to Drake's `GRASP_POINT_IN_FLANGE` offset cleanly.
    from morpheus_drake.mcp_backend import GRASP_POINT_IN_FLANGE
    site_shift = R @ (GRASP_POINT_IN_FLANGE - MUJOCO_POWER_GRASP)

    yaw, pitch, roll = params["yaw_deg"], params["pitch_deg"], params["roll_deg"]
    sess.thumb_across()
    log = [
        ("above", sess.move_hand(*(above_pt + site_shift), yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=1.5)),
        ("start", sess.move_hand(*(start_pt + site_shift), yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=0.8)),
        ("grasp", sess.move_hand(*(grasp_pt + site_shift), yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=1.0)),
        ("close", sess.close_hand(current_limit=params["current_limit"]).splitlines()[0]),
        ("lift", sess.move_hand(*(lift_pt + site_shift), yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=1.5)),
    ]
    sess._advance(0.5)
    if video_path is not None:
        sess.save_video(video_path)

    metrics = sess.eval_hidden_metrics()
    metrics["steps"] = log
    return metrics


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--video", type=Path, default=None)
    args = p.parse_args()

    res = replay_in_drake(MUJOCO_ROBUST_5WORLD, video_path=args.video)
    for name, msg in res["steps"]:
        print(f"  {name:6s}: {msg}")
    print(
        f"\nSim-to-Sim (MuJoCo 5-world dream -> Drake hydroelastic): "
        f"lift={res['lift_cm']:+.1f} cm, tilt={res['tilt_deg']:.1f} deg, "
        f"max_pen={res['max_pen_mm']:.2f} mm"
    )


if __name__ == "__main__":
    main()
