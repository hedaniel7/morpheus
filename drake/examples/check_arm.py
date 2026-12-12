"""Quick visual & torque check for the reBot B601-RS arm in Drake.

Run:
    uv run --directory drake python examples/check_arm.py --out /tmp/drake_rebot_check.png
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from pydrake.all import MultibodyPlant

from morpheus_drake.rebot_arm import ARM_JOINTS, EFFORT_LIMITS_NM, add_rebot_arm
from morpheus_drake.scene import (
    READY_Q,
    add_table_and_mug,
    simulate_arm_move,
    solve_flange_ik,
    static_gravity_torques,
)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("/tmp/drake_rebot_check.png"))
    args = ap.parse_args()

    mug_xy = (0.38, 0.0)
    target_xyz = np.array([mug_xy[0], mug_xy[1], 0.28])

    # 1. Solve IK for hovering cleanly over the real scanned mug.
    plant = MultibodyPlant(time_step=0.002)
    arm_model, flange_frame = add_rebot_arm(plant, payload_kg=0.389)
    add_table_and_mug(plant, mug_xy=mug_xy)
    plant.Finalize()
    q_goal = solve_flange_ik(plant, arm_model, flange_frame, target_xyz, q_seed=READY_Q)

    # 2. Simulate the torque-limited move and save start/end VTK render.
    res = simulate_arm_move(
        q_start=READY_Q,
        q_goal=q_goal,
        move_duration=1.5,
        hold_duration=0.5,
        payload_kg=0.389,
        mug_xy=mug_xy,
        render_png=args.out,
    )
    err_mm = np.linalg.norm(res.flange_final_xyz - target_xyz) * 1000.0
    print(f"Target hover above mug: {target_xyz.round(3)} -> reached {res.flange_final_xyz.round(3)} (err {err_mm:.2f} mm)")
    print(f"Peak torques (0.389 kg Aero Hand): {np.round(res.peak_torques_nm, 2)} / {EFFORT_LIMITS_NM} N·m")

    # 3. Decisive dish-rack payload check: 1.0 kg (Aero Hand 389 g + mount 100 g + plate 500 g) at 55 cm reach.
    p_heavy = MultibodyPlant(time_step=0.002)
    m_heavy, f_heavy = add_rebot_arm(p_heavy, payload_kg=1.0)
    p_heavy.Finalize()
    q_rack = solve_flange_ik(p_heavy, m_heavy, f_heavy, np.array([0.55, 0.0, 0.22]), q_seed=READY_Q)
    tau_rack = np.abs(static_gravity_torques(p_heavy, m_heavy, q_rack))
    print("\nDish-rack static gravity torques (1.0 kg at 55 cm reach):")
    for j, t, lim in zip(ARM_JOINTS, tau_rack, EFFORT_LIMITS_NM):
        print(f"  {j}: {t:5.2f} / {lim:4.1f} N·m  ({100.0 * t / lim:4.1f}%)")
    print(f"\nSaved visual snapshot: {args.out}")


if __name__ == "__main__":
    main()
