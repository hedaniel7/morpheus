"""Integration tests for the reBot B601-RS 6-DOF arm in Drake (Milestone 1)."""

from __future__ import annotations

import numpy as np
import pytest
from pydrake.all import MultibodyPlant

from morpheus_drake.rebot_arm import (
    ARM_JOINTS,
    EFFORT_LIMITS_NM,
    add_rebot_arm,
    compare_urdf_and_mjcf,
    default_rebot_rs_dir,
)
from morpheus_drake.scene import (
    READY_Q,
    add_table_and_cylinder,
    add_table_and_mug,
    simulate_arm_move,
    solve_flange_ik,
    static_gravity_torques,
)


def _require_assets():
    if not (default_rebot_rs_dir() / "urdf" / "ReBot_Arm_RS.urdf").is_file():
        pytest.skip("reBot B601-RS assets missing in .rebot/Rebot_Arm_description/RS")


def test_urdf_matches_mjcf_masses_and_torques():
    """Verifies URDF and MJCF share identical link masses and RoboStride torque limits."""
    _require_assets()
    diff = compare_urdf_and_mjcf()

    assert set(diff["urdf_masses"]) == set(diff["mjcf_masses"])
    for link, u_mass in diff["urdf_masses"].items():
        assert np.isclose(u_mass, diff["mjcf_masses"][link], atol=1e-4), (
            f"mass mismatch on {link}: URDF={u_mass} vs MJCF={diff['mjcf_masses'][link]}"
        )

    for joint in ARM_JOINTS:
        u_lo, u_hi, u_eff = diff["urdf_limits"][joint]
        m_lo, m_hi, m_eff = diff["mjcf_limits"][joint]
        assert np.isclose(u_hi, m_hi, atol=1e-3), f"{joint} upper limit mismatch"
        assert np.isclose(u_eff, m_eff, atol=1e-3), f"{joint} effort limit mismatch"
        if joint in ("joint2", "joint3"):
            # Known vendor discrepancy aligned to -0.2 rad by prepare_rebot_urdf().
            assert np.isclose(u_lo, 0.0) and np.isclose(m_lo, -0.2)
        else:
            assert np.isclose(u_lo, m_lo, atol=1e-3), f"{joint} lower limit mismatch"


def test_arm_holds_pose_under_gravity_within_torque_limits():
    """6-DOF arm with 0.389 kg Aero Hand payload holds READY_Q under gravity for 2.0 s."""
    _require_assets()
    res = simulate_arm_move(
        q_start=READY_Q,
        q_goal=READY_Q,
        move_duration=0.1,
        hold_duration=1.9,
        payload_kg=0.389,
    )
    max_err_deg = float(np.rad2deg(np.max(np.abs(res.q_final - READY_Q))))
    assert max_err_deg < 1.0, f"arm drifted {max_err_deg:.2f} deg under gravity"
    assert np.all(res.peak_torques_nm <= EFFORT_LIMITS_NM + 1e-9)


def test_arm_moves_smoothly_to_target_above_scanned_mug():
    """Solves IK to reach 18 cm above the real scanned mug and drives there torque-limited."""
    _require_assets()
    mug_xy = (0.38, 0.0)
    target_xyz = np.array([mug_xy[0], mug_xy[1], 0.28])

    plant = MultibodyPlant(time_step=0.002)
    arm_model, flange_frame = add_rebot_arm(plant, payload_kg=0.389)
    add_table_and_mug(plant, mug_xy=mug_xy)
    plant.Finalize()

    q_goal = solve_flange_ik(plant, arm_model, flange_frame, target_xyz, q_seed=READY_Q)
    res = simulate_arm_move(
        q_start=READY_Q,
        q_goal=q_goal,
        move_duration=1.5,
        hold_duration=0.5,
        payload_kg=0.389,
        mug_xy=mug_xy,
    )

    pos_err_mm = float(np.linalg.norm(res.flange_final_xyz - target_xyz) * 1000.0)
    mug_shift_mm = float(np.linalg.norm(res.mug_final_xyz - res.mug_start_xyz) * 1000.0)
    assert pos_err_mm < 5.0, f"flange missed target by {pos_err_mm:.1f} mm"
    assert mug_shift_mm < 3.0, f"mug moved {mug_shift_mm:.1f} mm during hover approach"
    assert np.all(res.peak_torques_nm <= EFFORT_LIMITS_NM + 1e-9)


def test_payload_headroom_at_dish_rack_reach():
    """Decisive payload test: 1.0 kg (Aero Hand + mount + plate) at 55 cm reach."""
    _require_assets()
    plant = MultibodyPlant(time_step=0.002)
    arm_model, flange_frame = add_rebot_arm(plant, payload_kg=1.0)
    plant.Finalize()

    target_xyz = np.array([0.55, 0.0, 0.22])
    q_reach = solve_flange_ik(plant, arm_model, flange_frame, target_xyz, q_seed=READY_Q)
    tau_g = np.abs(static_gravity_torques(plant, arm_model, q_reach))
    load_ratio = tau_g / EFFORT_LIMITS_NM

    assert np.all(load_ratio < 0.75), (
        f"reBot B601-RS exceeded 75% rated torque at 55 cm / 1.0 kg: "
        f"tau={np.round(tau_g, 2)} N·m, ratio={np.round(load_ratio, 2)}"
    )


def test_shared_cross_sim_cylinder_reach():
    """Verifies reach & static torques on Claude's shared comparison scene (x=0.45 m, 0.3 kg)."""
    _require_assets()
    plant = MultibodyPlant(time_step=0.002)
    arm_model, flange_frame = add_rebot_arm(plant, payload_kg=0.389)
    add_table_and_cylinder(plant, xy=(0.45, 0.0), radius=0.04, height=0.10, mass=0.30, friction=0.50)
    plant.Finalize()

    # Pre-grasp target 10 cm behind the cylinder at mid-height (aligned with arm-mujoco).
    target_xyz = np.array([0.35, 0.0, 0.12])
    q_sol = solve_flange_ik(plant, arm_model, flange_frame, target_xyz, q_seed=READY_Q)
    tau_g = np.abs(static_gravity_torques(plant, arm_model, q_sol))
    assert np.all(tau_g < 0.50 * EFFORT_LIMITS_NM), f"unexpected high static torque: {tau_g}"
