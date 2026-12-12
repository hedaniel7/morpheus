"""Drake scene builder (reBot B601-RS + table + real scanned mug), IK, and torque-limited control."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image
from pydrake.all import (
    AddContactMaterial,
    AddMultibodyPlantSceneGraph,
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
    Parser,
    ProximityProperties,
    RenderCameraCore,
    RenderEngineVtkParams,
    RgbdSensor,
    RigidTransform,
    RotationMatrix,
    Simulator,
    Solve,
    SpatialInertia,
    UnitInertia,
)

from .rebot_arm import (
    ARM_JOINTS,
    EFFORT_LIMITS_NM,
    add_rebot_arm,
    default_cache_dir,
    export_obj_with_normals,
    repo_root,
)

# Natural upright "ready" posture hovering cleanly above the table.
READY_Q = np.array([0.0, 0.95, 1.45, 0.45, 0.0, 0.0], dtype=float)


class TorqueLimitedArmController(LeafSystem):
    """Joint-space PD + exact gravity compensation clamped to RoboStride motor limits."""

    def __init__(
        self,
        plant: MultibodyPlant,
        arm_model,
        q_start: np.ndarray,
        q_goal: np.ndarray,
        move_duration: float = 1.5,
        kp: np.ndarray | None = None,
        kd: np.ndarray | None = None,
    ):
        super().__init__()
        self._plant = plant
        self._arm_model = arm_model
        self._plant_ctx = plant.CreateDefaultContext()
        self._q_start = np.asarray(q_start, dtype=float)
        self._q_goal = np.asarray(q_goal, dtype=float)
        self._duration = max(float(move_duration), 1e-6)
        self._kp = (
            np.asarray(kp, dtype=float)
            if kp is not None
            else np.array([120.0, 150.0, 120.0, 35.0, 15.0, 6.0])
        )
        self._kd = (
            np.asarray(kd, dtype=float)
            if kd is not None
            else np.array([14.0, 18.0, 14.0, 4.0, 1.8, 0.8])
        )
        self.peak_torques = np.zeros(len(ARM_JOINTS))

        self._state_in = self.DeclareVectorInputPort("arm_state", 2 * len(ARM_JOINTS))
        self.DeclareVectorOutputPort("tau", len(ARM_JOINTS), self._calc_tau)

    def _desired(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        if t <= 0.0:
            return self._q_start, np.zeros_like(self._q_start)
        if t >= self._duration:
            return self._q_goal, np.zeros_like(self._q_goal)
        # Smooth cubic Hermite interpolation (zero velocity at start and end).
        u = t / self._duration
        s = 3.0 * u * u - 2.0 * u * u * u
        ds_dt = (6.0 * u - 6.0 * u * u) / self._duration
        dq = self._q_goal - self._q_start
        return self._q_start + s * dq, ds_dt * dq

    def _calc_tau(self, context, output: BasicVector) -> None:
        x = self._state_in.Eval(context)
        n = len(ARM_JOINTS)
        q, v = x[:n], x[n:]
        q_des, v_des = self._desired(context.get_time())

        self._plant.SetPositions(self._plant_ctx, self._arm_model, q)
        self._plant.SetVelocities(self._plant_ctx, self._arm_model, v)
        tau_g = -self._plant.CalcGravityGeneralizedForces(self._plant_ctx)
        tau_g_arm = self._plant.GetVelocitiesFromArray(self._arm_model, tau_g)

        tau = tau_g_arm + self._kp * (q_des - q) + self._kd * (v_des - v)
        tau = np.clip(tau, -EFFORT_LIMITS_NM, EFFORT_LIMITS_NM)
        self.peak_torques = np.maximum(self.peak_torques, np.abs(tau))
        output.SetFromVector(tau)


def _add_table(plant: MultibodyPlant, hydroelastic: bool) -> None:
    """Registers the wooden kitchen table at z = 0."""
    if not plant.geometry_source_is_registered():
        return
    table_pose = RigidTransform([0.28, 0.0, -0.02])
    table_shape = Box(0.90, 0.80, 0.04)
    if hydroelastic:
        table_props = ProximityProperties()
        AddRigidHydroelasticProperties(table_props)
        AddContactMaterial(
            dissipation=2.0,
            friction=CoulombFriction(0.8, 0.6),
            properties=table_props,
        )
        plant.RegisterCollisionGeometry(
            plant.world_body(), table_pose, table_shape, "table_col", table_props
        )
    else:
        plant.RegisterCollisionGeometry(
            plant.world_body(),
            table_pose,
            table_shape,
            "table_col",
            CoulombFriction(0.8, 0.6),
        )
    plant.RegisterVisualGeometry(
        plant.world_body(),
        table_pose,
        table_shape,
        "table_vis",
        np.array([0.79, 0.66, 0.49, 1.0]),
    )


def _prepare_scanned_object_sdf(
    obj_dir: Path,
    cache_dir: Path,
    slug: str,
    mass: float,
    friction: float,
    com_z: float,
    diffuse_rgba: str,
    hydroelastic_modulus: float | None = None,
) -> Path:
    """Wraps a 3D-scanned `.objects/` model (visual + convex collisions) into a Drake SDF."""
    vis_obj = obj_dir / "model.obj"
    if not vis_obj.is_file():
        raise FileNotFoundError(
            f"Scanned object not found at {vis_obj}; run scripts/setup-objects.sh first"
        )
    col_objs = sorted(obj_dir.glob("model_collision_*.obj"))
    cache_dir.mkdir(parents=True, exist_ok=True)
    tag = "hydro" if hydroelastic_modulus is not None else "rigid"
    sdf_path = cache_dir / f"{slug}_{tag}.sdf"

    root = ET.Element("sdf", version="1.7", **{"xmlns:drake": "http://drake.mit.edu"})
    model = ET.SubElement(root, "model", name=slug)
    link = ET.SubElement(model, "link", name="mug_body")
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "pose").text = f"0 0 {com_z:.4f} 0 0 0"
    ET.SubElement(inertial, "mass").text = f"{mass:.4f}"
    inertia = ET.SubElement(inertial, "inertia")
    scale = mass / 0.35
    for name, val in [
        ("ixx", 4.5e-4 * scale),
        ("iyy", 4.5e-4 * scale),
        ("izz", 3.5e-4 * scale),
        ("ixy", 0.0),
        ("ixz", 0.0),
        ("iyz", 0.0),
    ]:
        ET.SubElement(inertia, name).text = f"{val:.6g}"

    vis = ET.SubElement(link, "visual", name=f"{slug}_visual")
    vgeom = ET.SubElement(vis, "geometry")
    vmesh = ET.SubElement(vgeom, "mesh")
    vis_cached = cache_dir / f"{slug}_vis.obj"
    export_obj_with_normals(vis_obj, vis_cached)
    ET.SubElement(vmesh, "uri").text = str(vis_cached.resolve())
    vmat = ET.SubElement(vis, "material")
    ET.SubElement(vmat, "diffuse").text = diffuse_rgba

    for i, col in enumerate(col_objs):
        c_el = ET.SubElement(link, "collision", name=f"{slug}_col_{i}")
        cgeom = ET.SubElement(c_el, "geometry")
        cmesh = ET.SubElement(cgeom, "mesh")
        ET.SubElement(cmesh, "uri").text = str(col.resolve())
        if hydroelastic_modulus is not None:
            dp = ET.SubElement(c_el, "drake:proximity_properties")
            ET.SubElement(dp, "drake:compliant_hydroelastic")
            ET.SubElement(dp, "drake:hydroelastic_modulus").text = f"{hydroelastic_modulus:.6g}"
            ET.SubElement(dp, "drake:mesh_resolution_hint").text = "0.015"
            ET.SubElement(dp, "drake:hunt_crossley_dissipation").text = "3.0"
            ET.SubElement(dp, "drake:mu_dynamic").text = f"{friction:.4g}"
            ET.SubElement(dp, "drake:mu_static").text = f"{friction:.4g}"
        else:
            surf = ET.SubElement(c_el, "surface")
            fric = ET.SubElement(surf, "friction")
            ode = ET.SubElement(fric, "ode")
            ET.SubElement(ode, "mu").text = f"{friction:.4g}"
            ET.SubElement(ode, "mu2").text = f"{friction:.4g}"

    ET.ElementTree(root).write(sdf_path, encoding="utf-8", xml_declaration=True)
    return sdf_path


def add_table_and_mug(
    plant: MultibodyPlant,
    objects_dir: Path | None = None,
    cache_dir: Path | None = None,
    mug_xy: tuple[float, float] = (0.38, 0.0),
    mass: float = 0.35,
    friction: float = 0.7,
    hydroelastic_modulus: float | None = None,
    yaw_rad: float = 0.0,
):
    """Adds a wooden kitchen table at z=0 and the real 3D-scanned yellow mug resting on it."""
    obj_dir = Path(objects_dir) if objects_dir else repo_root() / ".objects"
    cache = Path(cache_dir) if cache_dir else default_cache_dir()
    _add_table(plant, hydroelastic=hydroelastic_modulus is not None)
    mug_sdf = _prepare_scanned_object_sdf(
        obj_dir / "Room_Essentials_Mug_White_Yellow",
        cache,
        slug="mug_white_yellow",
        mass=mass,
        friction=friction,
        com_z=0.052,
        diffuse_rgba="0.95 0.85 0.25 1.0",
        hydroelastic_modulus=hydroelastic_modulus,
    )
    (mug_model,) = Parser(plant).AddModels(str(mug_sdf))
    return mug_model, RigidTransform(
        RotationMatrix.MakeZRotation(yaw_rad), [mug_xy[0], mug_xy[1], 0.002]
    )


def add_table_and_ramekin(
    plant: MultibodyPlant,
    objects_dir: Path | None = None,
    cache_dir: Path | None = None,
    xy: tuple[float, float] = (0.43, 0.0),
    mass: float = 0.18,
    friction: float = 0.55,
    hydroelastic_modulus: float | None = 3.0e7,
):
    """Adds a wooden kitchen table at z=0 and the real 3D-scanned 43 mm ceramic ramekin."""
    obj_dir = Path(objects_dir) if objects_dir else repo_root() / ".objects"
    cache = Path(cache_dir) if cache_dir else default_cache_dir()
    _add_table(plant, hydroelastic=hydroelastic_modulus is not None)
    sdf = _prepare_scanned_object_sdf(
        obj_dir / "BIA_Porcelain_Ramekin_With_Glazed_Rim_35_45_oz_cup",
        cache,
        slug="ramekin_porcelain",
        mass=mass,
        friction=friction,
        com_z=0.022,
        diffuse_rgba="0.93 0.91 0.86 1.0",
        hydroelastic_modulus=hydroelastic_modulus,
    )
    (ram_model,) = Parser(plant).AddModels(str(sdf))
    return ram_model, RigidTransform([xy[0], xy[1], 0.001])


def add_table_and_cylinder(
    plant: MultibodyPlant,
    xy: tuple[float, float] = (0.45, 0.0),
    radius: float = 0.04,
    height: float = 0.10,
    mass: float = 0.30,
    friction: float = 0.50,
):
    """Shared cross-sim benchmark scene matching `arm-mujoco`: table + cylinder at x=0.45 m."""
    if plant.geometry_source_is_registered():
        table_pose = RigidTransform([0.28, 0.0, -0.02])
        table_shape = Box(0.90, 0.80, 0.04)
        plant.RegisterCollisionGeometry(
            plant.world_body(),
            table_pose,
            table_shape,
            "table_col",
            CoulombFriction(0.8, 0.6),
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
        plant.RegisterCollisionGeometry(
            body, RigidTransform(), shape, "cyl_col", CoulombFriction(friction, friction)
        )
        plant.RegisterVisualGeometry(
            body, RigidTransform(), shape, "cyl_vis", np.array([0.88, 0.38, 0.12, 1.0])
        )
    return cyl_model, RigidTransform([xy[0], xy[1], 0.5 * height + 0.001])


def solve_flange_ik(
    plant: MultibodyPlant,
    arm_model,
    flange_frame,
    target_xyz: np.ndarray,
    q_seed: np.ndarray = READY_Q,
    pos_tol: float = 0.002,
) -> np.ndarray:
    """Solves joint-limit-respecting IK to put `flange_frame` at `target_xyz`."""
    ik = InverseKinematics(plant)
    p = np.asarray(target_xyz, dtype=float)
    ik.AddPositionConstraint(
        flange_frame,
        np.zeros(3),
        plant.world_frame(),
        p - pos_tol,
        p + pos_tol,
    )
    prog = ik.get_mutable_prog()
    q_vars = ik.q()
    # Embed arm_model q_seed into full plant q (free mug stays at its default pose).
    ctx = plant.CreateDefaultContext()
    plant.SetPositions(ctx, arm_model, q_seed)
    q_full_seed = plant.GetPositions(ctx)
    # Prefer joint angles close to q_seed for natural elbow-up configurations.
    arm_indices = [
        plant.GetJointByName(name, arm_model).position_start() for name in ARM_JOINTS
    ]
    q_arm_vars = np.array([q_vars[i] for i in arm_indices])
    prog.AddQuadraticErrorCost(np.eye(len(ARM_JOINTS)), q_seed, q_arm_vars)
    prog.SetInitialGuess(q_vars, q_full_seed)

    result = Solve(prog)
    if not result.is_success():
        raise RuntimeError(f"Drake IK failed for target {target_xyz}")
    q_sol_full = result.GetSolution(q_vars)
    return np.array([q_sol_full[i] for i in arm_indices], dtype=float)


def static_gravity_torques(
    plant: MultibodyPlant,
    arm_model,
    q: np.ndarray,
) -> np.ndarray:
    """Exact static joint torques (N·m) required to hold posture `q` under gravity."""
    ctx = plant.CreateDefaultContext()
    plant.SetPositions(ctx, arm_model, q)
    plant.SetVelocities(ctx, arm_model, np.zeros(len(ARM_JOINTS)))
    tau_g = -plant.CalcGravityGeneralizedForces(ctx)
    return np.asarray(plant.GetVelocitiesFromArray(arm_model, tau_g), dtype=float)


def _look_at_pose(eye: np.ndarray, target: np.ndarray, up: np.ndarray = np.array([0.0, 0.0, 1.0])) -> RigidTransform:
    """Camera pose with Drake's optical convention (+Z forward, +X right, +Y down)."""
    z_axis = (target - eye) / np.linalg.norm(target - eye)
    x_axis = np.cross(z_axis, up)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    rot = RotationMatrix(np.column_stack([x_axis, y_axis, z_axis]))
    return RigidTransform(rot, eye)


@dataclass
class RunResult:
    q_final: np.ndarray
    flange_final_xyz: np.ndarray
    mug_start_xyz: np.ndarray
    mug_final_xyz: np.ndarray
    peak_torques_nm: np.ndarray
    rgb_start: np.ndarray | None
    rgb_end: np.ndarray | None


def simulate_arm_move(
    q_start: np.ndarray,
    q_goal: np.ndarray,
    move_duration: float = 1.5,
    hold_duration: float = 0.5,
    payload_kg: float = 0.389,
    mug_xy: tuple[float, float] = (0.38, 0.0),
    render_png: Path | None = None,
) -> RunResult:
    """Builds and simulates the reBot B601-RS + table + scanned mug scene in Drake."""
    builder = DiagramBuilder()
    plant, sg = AddMultibodyPlantSceneGraph(builder, time_step=0.002)

    arm_model, flange_frame = add_rebot_arm(plant, payload_kg=payload_kg)
    mug_model, mug_pose = add_table_and_mug(plant, mug_xy=mug_xy)
    plant.Finalize()

    controller = builder.AddSystem(
        TorqueLimitedArmController(
            plant, arm_model, q_start=q_start, q_goal=q_goal, move_duration=move_duration
        )
    )
    builder.Connect(
        plant.get_state_output_port(arm_model),
        controller.GetInputPort("arm_state"),
    )
    builder.Connect(
        controller.GetOutputPort("tau"),
        plant.get_actuation_input_port(arm_model),
    )

    cam = None
    if render_png is not None:
        sg.AddRenderer("vtk", MakeRenderEngineVtk(RenderEngineVtkParams()))
        cam_pose = _look_at_pose(
            eye=np.array([0.96, -0.92, 0.66]),
            target=np.array([0.20, 0.0, 0.22]),
        )
        core = RenderCameraCore(
            "vtk",
            CameraInfo(width=640, height=480, fov_y=np.deg2rad(45.0)),
            ClippingRange(0.05, 5.0),
            RigidTransform(),
        )
        cam = builder.AddSystem(
            RgbdSensor(
                sg.world_frame_id(),
                cam_pose,
                ColorRenderCamera(core, show_window=False),
                DepthRenderCamera(core, DepthRange(0.05, 4.0)),
            )
        )
        builder.Connect(sg.get_query_output_port(), cam.query_object_input_port())

    diagram = builder.Build()
    sim = Simulator(diagram)
    ctx = sim.get_mutable_context()
    plant_ctx = plant.GetMyMutableContextFromRoot(ctx)
    plant.SetPositions(plant_ctx, arm_model, q_start)
    plant.SetFreeBodyPose(plant_ctx, plant.GetBodyByName("mug_body", mug_model), mug_pose)
    sim.Initialize()

    mug_body = plant.GetBodyByName("mug_body", mug_model)
    mug_start_xyz = plant.EvalBodyPoseInWorld(plant_ctx, mug_body).translation().copy()

    def snap() -> np.ndarray | None:
        if cam is None:
            return None
        rgba = cam.color_image_output_port().Eval(cam.GetMyContextFromRoot(ctx)).data
        return np.array(rgba[:, :, :3], dtype=np.uint8)

    rgb_start = snap()
    sim.AdvanceTo(move_duration + hold_duration)
    rgb_end = snap()

    if render_png is not None and rgb_start is not None and rgb_end is not None:
        render_png.parent.mkdir(parents=True, exist_ok=True)
        side_by_side = np.concatenate([rgb_start, rgb_end], axis=1)
        Image.fromarray(side_by_side).save(render_png)

    q_final = plant.GetPositions(plant_ctx, arm_model).copy()
    flange_final_xyz = plant.CalcRelativeTransform(
        plant_ctx, plant.world_frame(), flange_frame
    ).translation().copy()
    mug_final_xyz = plant.EvalBodyPoseInWorld(plant_ctx, mug_body).translation().copy()

    return RunResult(
        q_final=q_final,
        flange_final_xyz=flange_final_xyz,
        mug_start_xyz=mug_start_xyz,
        mug_final_xyz=mug_final_xyz,
        peak_torques_nm=controller.peak_torques.copy(),
        rgb_start=rgb_start,
        rgb_end=rgb_end,
    )
