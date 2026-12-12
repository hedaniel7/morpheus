"""Replay a MuJoCo-discovered grasp (`arm-mujoco` CEM search) inside Drake hydroelastic.

Used for honest Sim-to-Sim verification: does a grasp discovered in fast MuJoCo
still hold under Drake's strict hydroelastic contact patches and 36/14 N·m limits?
"""

from __future__ import annotations

import numpy as np
from pydrake.all import RotationMatrix

from morpheus_drake.mcp_backend import DrakeRobotSession, hand_rotation

# Exact single-world grasp discovered by `arm-mujoco` CEM search (2026-12-12).
MUJOCO_FOUND_V1 = {
    "yaw_deg": 52.551128047505536,
    "pitch_deg": 18.44673075996428,
    "roll_deg": -33.63583822772112,
    "height": 0.007189768032933128,
    "forward": -0.004520831376253507,
    "toward_palm": -0.005103249903036552,
    "back_along_fingers": 0.05694715181514181,
    "back_from_palm": 0.07922085586467997,
    "thumb_first": 0.4111768055845986,
    "current_limit": 627.6739028495714,
}


def replay_in_drake(params: dict, mug_center: np.ndarray = np.array([0.45, 0.0, 0.05])) -> dict:
    """Replays `arm-mujoco` grasp parameters on Drake's hydroelastic cylinder scene."""
    sess = DrakeRobotSession(object_kind="cylinder", object_xy=(float(mug_center[0]), float(mug_center[1])))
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

    mug_body = sess._plant.GetBodyByName("mug_body", sess._obj_model)
    z0 = float(sess._plant.EvalBodyPoseInWorld(sess._plant_ctx, mug_body).translation()[2])

    yaw, pitch, roll = params["yaw_deg"], params["pitch_deg"], params["roll_deg"]
    sess.thumb_across()
    log = [
        ("above", sess.move_hand(*above_pt, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=1.5)),
        ("start", sess.move_hand(*start_pt, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=0.8)),
        ("grasp", sess.move_hand(*grasp_pt, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=1.0)),
        ("close", sess.close_hand(current_limit=params["current_limit"]).splitlines()[0]),
        ("lift", sess.move_hand(*lift_pt, yaw_deg=yaw, pitch_deg=pitch, roll_deg=roll, seconds=1.5)),
    ]
    sess._advance(0.5)

    X_WM = sess._plant.EvalBodyPoseInWorld(sess._plant_ctx, mug_body)
    lift_cm = float((X_WM.translation()[2] - z0) * 100.0)
    tilt_deg = float(np.rad2deg(np.arccos(np.clip(X_WM.rotation().matrix()[2, 2], -1.0, 1.0))))
    return {"lift_cm": lift_cm, "tilt_deg": tilt_deg, "steps": log}


def main() -> None:
    res = replay_in_drake(MUJOCO_FOUND_V1)
    for name, msg in res["steps"]:
        print(f"  {name:6s}: {msg}")
    print(f"\nSim-to-Sim (MuJoCo FOUND -> Drake): lift={res['lift_cm']:+.1f} cm, tilt={res['tilt_deg']:.1f} deg")


if __name__ == "__main__":
    main()
