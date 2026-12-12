"""Full 6-DOF reBot B601-RS + 5-finger Aero Hand hydroelastic grasp-and-lift scene in Drake.

Uses the exact shared cross-sim benchmark (table at z=0, cylinder at x=0.45 m,
r=4 cm, h=10 cm, 0.30 kg, mu=0.50) with:
- Rigid hydroelastic arm & 5-finger hand + compliant hydroelastic object.
- Smooth C2 cubic spline trajectories (natural curved approach & upside-down-U lift/carry).
- Strict RoboStride torque limits (+/-36 N·m on J1-J3, +/-14 N·m on J4-J6).
- Honest contact telemetry: geometric penetration depth (mm), hydroelastic patch area,
  contact forces, finger contact count, object lift/tilt, and peak arm torques.
"""

from __future__ import annotations

import subprocess
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from pydrake.all import (
    AddCompliantHydroelasticProperties,
    AddContactMaterial,
    AddMultibodyPlant,
    AddRigidHydroelasticProperties,
    BasicVector,
    Box,
    CameraInfo,
    ClippingRange,
    ColorRenderCamera,
    CoulombFriction,
    Cylinder,
    DepthRange,
    DepthRenderCamera,
    DiagramBuilder,
    InverseKinematics,
    LeafSystem,
    MakeRenderEngineVtk,
    MultibodyPlant,
    MultibodyPlantConfig,
    PiecewisePolynomial,
    ProximityProperties,
    RenderCameraCore,
    RenderEngineVtkParams,
    RgbdSensor,
    RigidTransform,
    RotationMatrix,
    SceneGraphConfig,
    Simulator,
    Solve,
    SpatialInertia,
    UnitInertia,
)

from .aero_hand import (
    AeroHandTendonController,
    FINGERS,
    add_aero_hand_to_flange,
    enable_rigid_hydroelastic_on_hand,
    lock_hand_spools,
)
from .rebot_arm import ARM_JOINTS, EFFORT_LIMITS_NM, add_rebot_arm
from .scene import _look_at_pose, add_table_and_mug

# Clean elbow-up forward posture with wrist rolled sideways (j6 = -90 deg: thumb + index on top).
GRASP_READY_Q = np.array([0.0, 0.85, 0.65, 0.40, 0.0, -np.pi / 2.0], dtype=float)

# Side-grasp flange orientation (j6 = -90 deg: right-side up, index + thumb on top, pinky
# on bottom, palm facing +Y, natural 15 deg downward tilt for clean elbow & table clearance).
SIDE_GRASP_ROT = RotationMatrix.MakeYRotation(np.deg2rad(15.0)) @ RotationMatrix(
    np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, -1.0, 0.0],
        ]
    )
)


def add_hydroelastic_table_and_cylinder(
    plant: MultibodyPlant,
    xy: tuple[float, float] = (0.45, 0.0),
    radius: float = 0.04,
    height: float = 0.10,
    mass: float = 0.30,
    friction: float = 0.50,
    hydroelastic_modulus: float = 2.2e7,
    resolution_hint: float = 0.018,
):
    """Adds a rigid table at z=0 and a compliant hydroelastic cylinder matching `arm-mujoco`."""
    if plant.geometry_source_is_registered():
        table_pose = RigidTransform([0.28, 0.0, -0.02])
        table_shape = Box(0.90, 0.80, 0.04)
        table_props = ProximityProperties()
        AddRigidHydroelasticProperties(table_props)
        AddContactMaterial(
            dissipation=2.0,
            friction=CoulombFriction(0.8, 0.6),
            properties=table_props,
        )
        plant.RegisterCollisionGeometry(
            plant.world_body(),
            table_pose,
            table_shape,
            "table_col",
            table_props,
        )
        plant.RegisterVisualGeometry(
            plant.world_body(),
            table_pose,
            table_shape,
            "table_vis",
            np.array([0.79, 0.66, 0.49, 1.0]),
        )

    cyl_model = plant.AddModelInstance("mug_cylinder")
    inertia = SpatialInertia(
        mass=mass,
        p_PScm_E=np.zeros(3),
        G_SP_E=UnitInertia.SolidCylinder(radius, height, np.array([0.0, 0.0, 1.0])),
    )
    body = plant.AddRigidBody("mug_body", cyl_model, inertia)
    if plant.geometry_source_is_registered():
        shape = Cylinder(radius, height)
        props = ProximityProperties()
        AddCompliantHydroelasticProperties(resolution_hint, hydroelastic_modulus, props)
        AddContactMaterial(
            dissipation=3.0,
            friction=CoulombFriction(friction, friction),
            properties=props,
        )
        plant.RegisterCollisionGeometry(body, RigidTransform(), shape, "cyl_col", props)
        plant.RegisterVisualGeometry(
            body, RigidTransform(), shape, "cyl_vis", np.array([0.88, 0.38, 0.12, 1.0])
        )
    return cyl_model, RigidTransform([xy[0], xy[1], 0.5 * height + 0.0005])


def solve_pose_ik(
    plant: MultibodyPlant,
    arm_model,
    flange_frame,
    target_xyz: np.ndarray,
    target_rot: RotationMatrix = SIDE_GRASP_ROT,
    q_seed: np.ndarray = GRASP_READY_Q,
    pos_tol: float = 0.002,
    rot_tol_deg: float = 4.0,
) -> np.ndarray:
    """Solves joint-limit-respecting 6-DOF IK for `flange_frame` position and orientation."""
    ik = InverseKinematics(plant)
    p = np.asarray(target_xyz, dtype=float)
    ik.AddPositionConstraint(
        flange_frame, np.zeros(3), plant.world_frame(), p - pos_tol, p + pos_tol
    )
    ik.AddOrientationConstraint(
        flange_frame,
        RotationMatrix(),
        plant.world_frame(),
        target_rot,
        np.deg2rad(rot_tol_deg),
    )

    prog = ik.get_mutable_prog()
    q_vars = ik.q()
    ctx = plant.CreateDefaultContext()
    plant.SetPositions(ctx, arm_model, q_seed)
    q_full_seed = plant.GetPositions(ctx)

    arm_indices = [
        plant.GetJointByName(name, arm_model).position_start() for name in ARM_JOINTS
    ]
    q_arm_vars = np.array([q_vars[i] for i in arm_indices])
    prog.AddQuadraticErrorCost(np.eye(len(ARM_JOINTS)), q_seed, q_arm_vars)
    prog.SetInitialGuess(q_vars, q_full_seed)

    result = Solve(prog)
    if not result.is_success():
        raise RuntimeError(f"Drake 6-DOF IK failed for target {target_xyz}")
    q_sol = result.GetSolution(q_vars)
    return np.array([q_sol[i] for i in arm_indices], dtype=float)


class SplineArmController(LeafSystem):
    """Tracks a smooth C2 joint spline with exact gravity compensation + torque clamping."""

    def __init__(
        self,
        plant: MultibodyPlant,
        arm_model,
        q_traj: PiecewisePolynomial,
        kp: np.ndarray | None = None,
        kd: np.ndarray | None = None,
    ):
        super().__init__()
        self._plant = plant
        self._arm_model = arm_model
        self._plant_ctx = plant.CreateDefaultContext()
        self._q_traj = q_traj
        self._v_traj = q_traj.derivative(1)
        self._t_end = q_traj.end_time()
        self._kp = (
            np.asarray(kp, dtype=float)
            if kp is not None
            else np.array([140.0, 180.0, 140.0, 45.0, 22.0, 12.0])
        )
        self._kd = (
            np.asarray(kd, dtype=float)
            if kd is not None
            else np.array([16.0, 22.0, 16.0, 5.5, 2.8, 1.6])
        )
        self.peak_torques = np.zeros(len(ARM_JOINTS))

        self._state_in = self.DeclareVectorInputPort("arm_state", 2 * len(ARM_JOINTS))
        self.DeclareVectorOutputPort("tau", len(ARM_JOINTS), self._calc_tau)

    def _calc_tau(self, context, output: BasicVector) -> None:
        x = self._state_in.Eval(context)
        n = len(ARM_JOINTS)
        q, v = x[:n], x[n:]
        t = min(max(context.get_time(), 0.0), self._t_end)
        q_des = self._q_traj.value(t).ravel()
        v_des = self._v_traj.value(t).ravel()

        self._plant.SetPositions(self._plant_ctx, self._arm_model, q)
        self._plant.SetVelocities(self._plant_ctx, self._arm_model, v)
        tau_g = -self._plant.CalcGravityGeneralizedForces(self._plant_ctx)
        tau_g_arm = self._plant.GetVelocitiesFromArray(self._arm_model, tau_g)

        tau = tau_g_arm + self._kp * (q_des - q) + self._kd * (v_des - v)
        tau = np.clip(tau, -EFFORT_LIMITS_NM, EFFORT_LIMITS_NM)
        self.peak_torques = np.maximum(self.peak_torques, np.abs(tau))
        output.SetFromVector(tau)


class ScheduledHandCommand(LeafSystem):
    """Smoothly ramps finger & thumb tendon tensions through approach -> grasp -> lift/carry."""

    def __init__(
        self,
        t_close_start: float,
        t_close_end: float,
        finger_tension_n: float = 42.0,
        thumb_tension_n: float = 36.0,
        thumb_abd_rad: float = 1.48,
    ):
        super().__init__()
        self._t0 = t_close_start
        self._t1 = t_close_end
        self._ft = finger_tension_n
        self._tt = thumb_tension_n
        self._abd = thumb_abd_rad
        self.DeclareVectorOutputPort("hand_cmd", 3, self._calc)

    def _calc(self, context, output: BasicVector) -> None:
        t = context.get_time()
        if t <= self._t0:
            s = 0.0
        elif t >= self._t1:
            s = 1.0
        else:
            u = (t - self._t0) / (self._t1 - self._t0)
            s = 3.0 * u * u - 2.0 * u * u * u
        output.SetFromVector(np.array([s * self._ft, self._abd, s * self._tt]))


@dataclass
class GraspMetrics:
    lift_cm: float
    carry_dy_cm: float
    tilt_deg: float
    max_penetration_mm: float
    peak_contact_force_n: float
    peak_contact_area_mm2: float
    hydroelastic_contacts_seen: int
    fingers_in_contact: list[str]
    peak_arm_torques_nm: np.ndarray
    phase_log: list[str] = field(default_factory=list)


def _body_finger_label(name: str) -> str | None:
    if "thumb" in name or name == "right_t_link":
        return "thumb"
    for f in FINGERS:
        if f"right_{f}_" in name:
            return f
    if name == "palm":
        return "palm"
    return None


def _draw_hud(
    rgb: np.ndarray,
    phase: str,
    t: float,
    lift_cm: float,
    tilt_deg: float,
    max_pen_mm: float,
    force_n: float,
    area_mm2: float,
    torque_pct: float,
    n_fingers: int,
) -> np.ndarray:
    """Draws a crisp, readable telemetry bar on top of a VTK frame."""
    bar_h = 56
    h, w, _ = rgb.shape
    canvas = Image.new("RGB", (w, h + bar_h), (18, 22, 30))
    canvas.paste(Image.fromarray(rgb), (0, bar_h))
    draw = ImageDraw.Draw(canvas)
    draw.rectangle([0, 0, w, 4], fill=(46, 204, 113) if max_pen_mm < 3.0 else (231, 76, 60))
    line1 = (
        f"DRAKE 1.59 HYDROELASTIC  |  reBot B601-RS + Aero Hand  |  "
        f"t = {t:4.2f}s  |  {phase}"
    )
    line2 = (
        f"LIFT {lift_cm:+5.1f} cm   TILT {tilt_deg:4.1f} deg   "
        f"MAX PEN {max_pen_mm:4.2f} mm   FORCE {force_n:4.1f} N   "
        f"AREA {area_mm2:5.0f} mm2   CONTACTS {n_fingers}   ARM PEAK {torque_pct:4.1f}%"
    )
    draw.text((12, 10), line1, fill=(235, 240, 248))
    draw.text((12, 31), line2, fill=(140, 225, 175) if max_pen_mm < 3.0 else (255, 140, 120))
    return np.asarray(canvas, dtype=np.uint8)


def run_grasp(
    object_kind: str = "cylinder",
    target_xy: tuple[float, float] = (0.45, 0.0),
    object_offset_xy: tuple[float, float] = (0.0, 0.0),
    mass: float = 0.30,
    friction: float = 0.50,
    hydroelastic_modulus: float = 3.0e7,
    finger_tension_n: float = 16.0,
    thumb_tension_n: float = 16.0,
    video_path: Path | None = None,
    contact_sheet_path: Path | None = None,
    fps: int = 25,
) -> GraspMetrics:
    """Runs the full curved approach -> hydroelastic grasp -> curved lift & carry sequence.

    `target_xy` is where the arm plans to grasp; `object_offset_xy` perturbs the actual
    object position without telling the arm (for honest +/-1 cm robustness tests).
    """
    # 1. Build kinematics-only plant first to solve smooth 6-DOF waypoints cleanly.
    kin_plant = MultibodyPlant(time_step=0.002)
    kin_arm, kin_flange = add_rebot_arm(kin_plant, payload_kg=0.0)
    add_aero_hand_to_flange(kin_plant, kin_flange)
    kin_plant.Finalize()

    cx, cy = target_xy
    # Right-side-up side grasp (j6 = -90 deg, 15 deg pitch):
    # - Palm is +3.7 cm along X, middle finger aligns with object COM, pinky clears table.
    # - Flange y = cy - 0.008 centers both 8 cm cylinders and 10.2 cm ceramic mugs inside
    #   the 13.4 cm open finger-to-thumb span without clipping the rim on approach.
    p_pre = np.array([cx - 0.210, cy - 0.018, 0.148])
    p_grasp = np.array([cx - 0.125, cy - 0.014, 0.122])
    p_apex = np.array([cx - 0.135, cy + 0.055, 0.255])
    p_carry = np.array([cx - 0.125, cy + 0.115, 0.225])

    q_pre = solve_pose_ik(kin_plant, kin_arm, kin_flange, p_pre, q_seed=GRASP_READY_Q)
    q_grasp = solve_pose_ik(kin_plant, kin_arm, kin_flange, p_grasp, q_seed=q_pre)
    q_apex = solve_pose_ik(kin_plant, kin_arm, kin_flange, p_apex, q_seed=q_grasp)
    q_carry = solve_pose_ik(kin_plant, kin_arm, kin_flange, p_carry, q_seed=q_apex)

    # Smooth C2 cubic spline with zero velocity at start, grasp pause, and carry end.
    times = [0.0, 0.65, 1.35, 2.35, 3.30, 4.25, 4.85]
    knots = np.column_stack([GRASP_READY_Q, q_pre, q_grasp, q_grasp, q_apex, q_carry, q_carry])
    q_traj = PiecewisePolynomial.CubicShapePreserving(times, knots, zero_end_point_derivatives=True)
    t_total = times[-1]

    # 2. Build full hydroelastic dynamics + optional headless VTK camera.
    builder = DiagramBuilder()
    plant_cfg = MultibodyPlantConfig(time_step=0.002, contact_model="hydroelastic_with_fallback")
    plant, sg = AddMultibodyPlant(plant_cfg, SceneGraphConfig(), builder)

    arm_model, flange_frame = add_rebot_arm(plant, payload_kg=0.0)
    hand_model, _ = add_aero_hand_to_flange(plant, flange_frame)
    enable_rigid_hydroelastic_on_hand(plant, sg, hand_model)
    actual_xy = (cx + object_offset_xy[0], cy + object_offset_xy[1])
    if object_kind == "cylinder":
        obj_model, obj_pose = add_hydroelastic_table_and_cylinder(
            plant,
            xy=actual_xy,
            mass=mass,
            friction=friction,
            hydroelastic_modulus=hydroelastic_modulus,
        )
    elif object_kind == "mug":
        # Scanned mug body center sits at (-0.017, -0.004) in mesh frame (handle points +X).
        obj_model, obj_pose = add_table_and_mug(
            plant,
            mug_xy=(actual_xy[0] + 0.017, actual_xy[1] + 0.004),
            mass=mass,
            friction=friction,
            hydroelastic_modulus=hydroelastic_modulus,
            yaw_rad=0.0,
        )
    else:
        raise ValueError(f"unknown object_kind: {object_kind!r}")
    plant.Finalize()

    arm_ctrl = builder.AddSystem(SplineArmController(plant, arm_model, q_traj))
    hand_ctrl = builder.AddSystem(AeroHandTendonController(plant, hand_model))
    hand_cmd = builder.AddSystem(
        ScheduledHandCommand(
            t_close_start=1.40,
            t_close_end=2.05,
            finger_tension_n=finger_tension_n,
            thumb_tension_n=thumb_tension_n,
            thumb_abd_rad=1.48,
        )
    )

    builder.Connect(plant.get_state_output_port(arm_model), arm_ctrl.GetInputPort("arm_state"))
    builder.Connect(arm_ctrl.GetOutputPort("tau"), plant.get_actuation_input_port(arm_model))
    builder.Connect(plant.get_state_output_port(), hand_ctrl.GetInputPort("plant_state"))
    builder.Connect(hand_cmd.get_output_port(), hand_ctrl.GetInputPort("hand_cmd"))
    builder.Connect(
        hand_ctrl.GetOutputPort("tau_gen"),
        plant.get_applied_generalized_force_input_port(),
    )

    cam = None
    want_render = video_path is not None or contact_sheet_path is not None
    if want_render:
        sg.AddRenderer("vtk", MakeRenderEngineVtk(RenderEngineVtkParams()))
        core = RenderCameraCore(
            "vtk",
            CameraInfo(width=768, height=512, fov_y=np.deg2rad(42.0)),
            ClippingRange(0.05, 5.0),
            RigidTransform(),
        )
        cam = builder.AddSystem(
            RgbdSensor(
                sg.world_frame_id(),
                _look_at_pose(
                    eye=np.array([0.98, -0.82, 0.52]),
                    target=np.array([0.34, 0.04, 0.18]),
                ),
                ColorRenderCamera(core, show_window=False),
                DepthRenderCamera(core, DepthRange(0.05, 4.0)),
            )
        )
        builder.Connect(sg.get_query_output_port(), cam.query_object_input_port())

    diagram = builder.Build()
    sim = Simulator(diagram)
    ctx = sim.get_mutable_context()
    plant_ctx = plant.GetMyMutableContextFromRoot(ctx)
    lock_hand_spools(plant, hand_model, plant_ctx)
    plant.SetPositions(plant_ctx, arm_model, GRASP_READY_Q)
    # Pre-abduct thumb cleanly from t=0 so approach glides wide around the cylinder.
    plant.GetJointByName("right_thumb_cmc_abd", hand_model).set_angle(plant_ctx, 1.48)
    mug_body = plant.GetBodyByName("mug_body", obj_model)
    plant.SetFreeBodyPose(plant_ctx, mug_body, obj_pose)
    sim.Initialize()

    inspector = sg.model_inspector()
    start_xyz = plant.EvalBodyPoseInWorld(plant_ctx, mug_body).translation().copy()

    max_pen_mm = 0.0
    peak_force_n = 0.0
    peak_area_mm2 = 0.0
    hydro_seen = 0
    contact_labels_carry: set[str] = set()
    frames: list[np.ndarray] = []
    phase_log: list[str] = []

    sample_dt = 1.0 / float(fps)
    n_steps = int(round(t_total / sample_dt))

    def phase_name(t: float) -> str:
        if t < 1.35:
            return "CURVED APPROACH"
        if t < 2.35:
            return "HYDROELASTIC GRASP"
        if t < 4.25:
            return "CURVED LIFT & CARRY"
        return "STABLE HOLD"

    for k in range(n_steps + 1):
        t_target = min(k * sample_dt, t_total)
        sim.AdvanceTo(t_target)

        X_WM = plant.EvalBodyPoseInWorld(plant_ctx, mug_body)
        pos = X_WM.translation()
        z_axis = X_WM.rotation().matrix()[:, 2]
        tilt_deg = float(np.rad2deg(np.arccos(np.clip(z_axis[2], -1.0, 1.0))))
        lift_cm = float((pos[2] - start_xyz[2]) * 100.0)

        # Measure honest geometric penetration depth across ALL hand <-> object pairs.
        sg_ctx = sg.GetMyContextFromRoot(ctx)
        query_obj = sg.get_query_output_port().Eval(sg_ctx)
        step_pen_mm = 0.0
        for p in query_obj.ComputePointPairPenetration():
            bA = plant.GetBodyFromFrameId(inspector.GetFrameId(p.id_A)).name()
            bB = plant.GetBodyFromFrameId(inspector.GetFrameId(p.id_B)).name()
            if "mug_body" in (bA, bB):
                other = bB if bA == "mug_body" else bA
                if other != "world":
                    step_pen_mm = max(step_pen_mm, float(p.depth * 1000.0))
        max_pen_mm = max(max_pen_mm, step_pen_mm)

        # Measure true hydroelastic contact patch area & 3D contact force.
        cr = plant.get_contact_results_output_port().Eval(plant_ctx)
        step_force = 0.0
        step_area_mm2 = 0.0
        step_labels: set[str] = set()
        for i in range(cr.num_hydroelastic_contacts()):
            info = cr.hydroelastic_contact_info(i)
            surf = info.contact_surface()
            bM = plant.GetBodyFromFrameId(inspector.GetFrameId(surf.id_M())).name()
            bN = plant.GetBodyFromFrameId(inspector.GetFrameId(surf.id_N())).name()
            if "mug_body" in (bM, bN):
                other = bN if bM == "mug_body" else bM
                if other != "world":
                    hydro_seen += 1
                    step_force += float(np.linalg.norm(info.F_Ac_W().translational()))
                    step_area_mm2 += float(surf.total_area() * 1e6)
                    lbl = _body_finger_label(other)
                    if lbl:
                        step_labels.add(lbl)
        for i in range(cr.num_point_pair_contacts()):
            info = cr.point_pair_contact_info(i)
            bA = plant.get_body(info.bodyA_index()).name()
            bB = plant.get_body(info.bodyB_index()).name()
            if "mug_body" in (bA, bB):
                other = bB if bA == "mug_body" else bA
                if other != "world":
                    step_force += float(np.linalg.norm(info.contact_force()))
                    lbl = _body_finger_label(other)
                    if lbl:
                        step_labels.add(lbl)

        peak_force_n = max(peak_force_n, step_force)
        peak_area_mm2 = max(peak_area_mm2, step_area_mm2)
        if t_target >= 3.0:
            contact_labels_carry.update(step_labels)

        if k % max(1, fps // 2) == 0 or k == n_steps:
            phase_log.append(
                f"t={t_target:4.2f}s [{phase_name(t_target):19s}] "
                f"lift={lift_cm:+5.1f}cm dy={(pos[1]-start_xyz[1])*100:+5.1f}cm "
                f"tilt={tilt_deg:4.1f}deg pen={step_pen_mm:4.2f}mm "
                f"F={step_force:4.1f}N A={step_area_mm2:4.0f}mm2 contacts={sorted(step_labels)}"
            )

        if cam is not None:
            rgba = cam.color_image_output_port().Eval(cam.GetMyContextFromRoot(ctx)).data
            rgb = np.array(rgba[:, :, :3], dtype=np.uint8)
            torque_pct = float(np.max(arm_ctrl.peak_torques / EFFORT_LIMITS_NM) * 100.0)
            hud = _draw_hud(
                rgb,
                phase=phase_name(t_target),
                t=t_target,
                lift_cm=lift_cm,
                tilt_deg=tilt_deg,
                max_pen_mm=max_pen_mm,
                force_n=step_force,
                area_mm2=step_area_mm2,
                torque_pct=torque_pct,
                n_fingers=len(step_labels),
            )
            frames.append(hud)

    # Save MP4 video via ffmpeg and/or 3x3 contact sheet for fast visual inspection.
    if video_path is not None and frames:
        video_path.parent.mkdir(parents=True, exist_ok=True)
        h, w, _ = frames[0].shape
        cmd = [
            "ffmpeg",
            "-y",
            "-f",
            "rawvideo",
            "-vcodec",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{w}x{h}",
            "-r",
            str(fps),
            "-i",
            "-",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "20",
            str(video_path),
        ]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
        assert proc.stdin is not None
        for fr in frames:
            proc.stdin.write(fr.tobytes())
        proc.stdin.close()
        proc.wait()

    if contact_sheet_path is not None and len(frames) >= 9:
        contact_sheet_path.parent.mkdir(parents=True, exist_ok=True)
        idxs = np.linspace(0, len(frames) - 1, 9, dtype=int)
        tiles = [Image.fromarray(frames[i]).resize((480, 355)) for i in idxs]
        sheet = Image.new("RGB", (480 * 3, 355 * 3))
        for idx, tile in enumerate(tiles):
            sheet.paste(tile, ((idx % 3) * 480, (idx // 3) * 355))
        sheet.save(contact_sheet_path)

    X_WM = plant.EvalBodyPoseInWorld(plant_ctx, mug_body)
    final_pos = X_WM.translation()
    final_tilt = float(np.rad2deg(np.arccos(np.clip(X_WM.rotation().matrix()[2, 2], -1.0, 1.0))))

    return GraspMetrics(
        lift_cm=float((final_pos[2] - start_xyz[2]) * 100.0),
        carry_dy_cm=float((final_pos[1] - start_xyz[1]) * 100.0),
        tilt_deg=final_tilt,
        max_penetration_mm=max_pen_mm,
        peak_contact_force_n=peak_force_n,
        peak_contact_area_mm2=peak_area_mm2,
        hydroelastic_contacts_seen=hydro_seen,
        fingers_in_contact=sorted(contact_labels_carry),
        peak_arm_torques_nm=arm_ctrl.peak_torques.copy(),
        phase_log=phase_log,
    )


def run_cylinder_grasp(
    cyl_xy: tuple[float, float] = (0.45, 0.0),
    object_offset_xy: tuple[float, float] = (0.0, 0.0),
    mass: float = 0.30,
    friction: float = 0.50,
    finger_tension_n: float = 16.0,
    thumb_tension_n: float = 16.0,
    video_path: Path | None = None,
    contact_sheet_path: Path | None = None,
    fps: int = 25,
) -> GraspMetrics:
    """Shared cross-sim benchmark: cylinder (r=4 cm, h=10 cm) on table at x=0.45 m."""
    return run_grasp(
        object_kind="cylinder",
        target_xy=cyl_xy,
        object_offset_xy=object_offset_xy,
        mass=mass,
        friction=friction,
        finger_tension_n=finger_tension_n,
        thumb_tension_n=thumb_tension_n,
        video_path=video_path,
        contact_sheet_path=contact_sheet_path,
        fps=fps,
    )


def run_mug_grasp(
    mug_xy: tuple[float, float] = (0.45, 0.0),
    object_offset_xy: tuple[float, float] = (0.0, 0.0),
    mass: float = 0.35,
    friction: float = 0.60,
    finger_tension_n: float = 18.0,
    thumb_tension_n: float = 18.0,
    video_path: Path | None = None,
    contact_sheet_path: Path | None = None,
    fps: int = 25,
) -> GraspMetrics:
    """Real 3D-scanned yellow-interior ceramic mug (`Room_Essentials_Mug_White_Yellow`)."""
    return run_grasp(
        object_kind="mug",
        target_xy=mug_xy,
        object_offset_xy=object_offset_xy,
        mass=mass,
        friction=friction,
        finger_tension_n=finger_tension_n,
        thumb_tension_n=thumb_tension_n,
        video_path=video_path,
        contact_sheet_path=contact_sheet_path,
        fps=fps,
    )
