"""Integration tests for the 5-finger Aero Hand mounted on reBot B601-RS in Drake."""

from __future__ import annotations

import numpy as np
import pytest
from pydrake.all import (
    AddMultibodyPlant,
    ConstantVectorSource,
    DiagramBuilder,
    MultibodyPlantConfig,
    SceneGraphConfig,
    Simulator,
)

from morpheus_drake.aero_hand import (
    AeroHandTendonController,
    FINGERS,
    THUMB_JOINTS,
    add_aero_hand_to_flange,
    lock_hand_spools,
)
from morpheus_drake.grasp_scene import GRASP_READY_Q, run_cylinder_grasp
from morpheus_drake.mcp_backend import DrakeRobotSession
from morpheus_drake.rebot_arm import EFFORT_LIMITS_NM, add_rebot_arm, default_rebot_rs_dir
from morpheus_drake.scene import TorqueLimitedArmController


def _require_assets():
    if not (default_rebot_rs_dir() / "urdf" / "ReBot_Arm_RS.urdf").is_file():
        pytest.skip("reBot B601-RS assets missing in .rebot/Rebot_Arm_description/RS")


def test_aero_hand_mounts_cleanly_and_actuates_all_five_fingers():
    """Verifies zero arm/hand self-collision and full open -> close actuation on all 5 fingers."""
    _require_assets()
    builder = DiagramBuilder()
    plant_cfg = MultibodyPlantConfig(time_step=0.002, contact_model="point")
    plant, sg = AddMultibodyPlant(plant_cfg, SceneGraphConfig(), builder)

    arm_model, flange_frame = add_rebot_arm(plant, payload_kg=0.0)
    hand_model, _ = add_aero_hand_to_flange(plant, flange_frame)
    plant.Finalize()

    arm_ctrl = builder.AddSystem(
        TorqueLimitedArmController(
            plant, arm_model, q_start=GRASP_READY_Q, q_goal=GRASP_READY_Q, move_duration=0.2
        )
    )
    hand_ctrl = builder.AddSystem(AeroHandTendonController(plant, hand_model))
    cmd_src = builder.AddSystem(ConstantVectorSource(np.array([0.0, 1.45, 0.0])))

    builder.Connect(plant.get_state_output_port(arm_model), arm_ctrl.GetInputPort("arm_state"))
    builder.Connect(arm_ctrl.GetOutputPort("tau"), plant.get_actuation_input_port(arm_model))
    builder.Connect(plant.get_state_output_port(), hand_ctrl.GetInputPort("plant_state"))
    builder.Connect(cmd_src.get_output_port(), hand_ctrl.GetInputPort("hand_cmd"))
    builder.Connect(
        hand_ctrl.GetOutputPort("tau_gen"),
        plant.get_applied_generalized_force_input_port(),
    )

    diagram = builder.Build()
    sim = Simulator(diagram)
    ctx = sim.get_mutable_context()
    plant_ctx = plant.GetMyMutableContextFromRoot(ctx)
    lock_hand_spools(plant, hand_model, plant_ctx)
    plant.SetPositions(plant_ctx, arm_model, GRASP_READY_Q)
    sim.Initialize()

    # Zero initial self-penetration between arm and hand.
    sg_ctx = sg.GetMyContextFromRoot(ctx)
    pen = sg.get_query_output_port().Eval(sg_ctx).ComputePointPairPenetration()
    assert len(pen) == 0, f"unexpected initial arm/hand penetrations: {len(pen)}"

    # Open with abducted opposing thumb.
    sim.AdvanceTo(0.4)
    for f in FINGERS:
        q_mcp = plant.GetJointByName(f"right_{f}_mcp_flex", hand_model).get_angle(plant_ctx)
        assert abs(q_mcp) < 0.15, f"{f} MCP failed to stay open: {q_mcp:.3f}"
    q_abd = plant.GetJointByName(THUMB_JOINTS[0], hand_model).get_angle(plant_ctx)
    assert q_abd > 1.25, f"thumb failed to abduct into opposition: {q_abd:.3f}"

    # Close all 4 fingers + thumb under realistic grasp tendon tension.
    cmd_ctx = cmd_src.GetMyMutableContextFromRoot(ctx)
    cmd_src.get_mutable_source_value(cmd_ctx).SetFromVector(np.array([18.0, 1.45, 18.0]))
    sim.AdvanceTo(0.85)
    for f in FINGERS:
        q_mcp = plant.GetJointByName(f"right_{f}_mcp_flex", hand_model).get_angle(plant_ctx)
        assert q_mcp > 0.7, f"{f} MCP failed to close under tendon pull: {q_mcp:.3f}"
    q_tip = plant.GetJointByName(THUMB_JOINTS[3], hand_model).get_angle(plant_ctx)
    assert q_tip > 0.7, f"thumb IP failed to flex under tendon pull: {q_tip:.3f}"


def test_hydroelastic_arm_grasp_and_lift_without_penetration():
    """Shared cross-sim benchmark: curved approach, hydroelastic grasp, curved lift & carry."""
    _require_assets()
    res = run_cylinder_grasp(
        cyl_xy=(0.45, 0.0),
        mass=0.30,
        friction=0.50,
    )
    assert res.lift_cm > 8.0, f"failed to lift cylinder: {res.lift_cm:.1f} cm"
    assert res.carry_dy_cm > 6.0, f"failed to carry sideways: {res.carry_dy_cm:.1f} cm"
    assert res.tilt_deg < 25.0, f"cylinder tilted excessively: {res.tilt_deg:.1f} deg"
    assert res.max_penetration_mm < 3.0, (
        f"excessive contact penetration: {res.max_penetration_mm:.2f} mm"
    )
    assert res.hydroelastic_contacts_seen > 0, "expected real hydroelastic contact patches"
    assert len(res.fingers_in_contact) >= 2, (
        f"expected multi-finger grasp, got contacts: {res.fingers_in_contact}"
    )
    assert np.all(res.peak_arm_torques_nm <= EFFORT_LIMITS_NM + 1e-9)


def test_drake_mcp_backend_seven_tools_without_ground_truth():
    """Verifies the shared 7-tool MCP interface on Drake using real RGB-D depth unprojection."""
    _require_assets()
    sess = DrakeRobotSession(object_kind="cylinder")

    jpeg, report = sess.look()
    assert jpeg[:2] == b"\xff\xd8" and len(jpeg) > 5_000
    assert "index" in report and "thumb_abd" in report

    # Unproject a lower-center table pixel using real RgbdSensor depth buffer (z ~ 0 m).
    hit = sess.pixel_to_table(320, 360)
    assert hit.startswith("x "), f"expected valid depth hit on table, got: {hit}"
    z_m = float(hit.split("z ")[1])
    assert abs(z_m) < 0.02, f"expected table surface near z=0, got {hit}"

    assert "thumb_abd" in sess.thumb_across()
    # Use the -45 deg roll thumb-backstop descent discovered by Blind Operator 1B.
    pre = sess.move_hand(0.44, -0.045, 0.17, pitch_deg=25.0, roll_deg=-45.0, seconds=0.6)
    assert pre.startswith("reached within"), f"pre-grasp failed: {pre}"
    moved = sess.move_hand(0.44, -0.045, 0.088, pitch_deg=25.0, roll_deg=-45.0, seconds=0.6)
    assert moved.startswith("reached within"), f"move_hand failed: {moved}"
    closed = sess.close_hand(current_limit=750.0)
    assert "of 4 fingers stopped on something" in closed
    assert not closed.startswith("0 of 4"), f"expected finger contact on cylinder, got: {closed}"
    assert "index" in sess.open_hand()
    assert sess.reset() == "reset"


def test_scanned_ramekin_loads_with_hydroelastic_and_depth():
    """Verifies the 3D-scanned 43 mm porcelain ramekin loads cleanly in DrakeRobotSession."""
    _require_assets()
    sess = DrakeRobotSession(object_kind="ramekin", object_xy=(0.43, 0.01))
    jpeg, report = sess.look()
    assert jpeg[:2] == b"\xff\xd8" and len(jpeg) > 5_000
    assert "index" in report
    hit = sess.pixel_to_table(320, 360)
    assert hit.startswith("x "), f"expected valid RGB-D hit on table, got: {hit}"
