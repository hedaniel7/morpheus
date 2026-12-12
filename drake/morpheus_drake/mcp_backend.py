"""Drake 1.59 hydroelastic backend implementing Morpheus's shared 7-tool MCP interface.

Matches `python/morpheus/mcp_server.py` (from `arm-mujoco`) tool-for-tool so an LLM
can operate either the fast MuJoCo sim or the strict Drake hydroelastic twin through
identical honest tools (zero ground truth: positions come from unprojecting Drake's
real `RgbdSensor` depth buffer; hand feedback reports servo positions & currents).
"""

from __future__ import annotations

import io
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from pydrake.all import (
    AddMultibodyPlant,
    BasicVector,
    CameraInfo,
    ClippingRange,
    ColorRenderCamera,
    ConstantVectorSource,
    DepthRange,
    DepthRenderCamera,
    DiagramBuilder,
    LeafSystem,
    MakeRenderEngineVtk,
    MultibodyPlant,
    MultibodyPlantConfig,
    RenderCameraCore,
    RenderEngineVtkParams,
    RgbdSensor,
    RigidTransform,
    RotationMatrix,
    SceneGraphConfig,
    Simulator,
)

from .aero_hand import (
    AeroHandTendonController,
    FINGERS,
    THUMB_JOINTS,
    add_aero_hand_to_flange,
    enable_rigid_hydroelastic_on_hand,
    lock_hand_spools,
)
from .grasp_scene import (
    GRASP_READY_Q,
    add_hydroelastic_table_and_cylinder,
    solve_pose_ik,
)
from .rebot_arm import ARM_JOINTS, EFFORT_LIMITS_NM, add_rebot_arm
from .scene import _look_at_pose, add_table_and_mug, add_table_and_ramekin

WIDTH, HEIGHT, GRID = 640, 480, 80
# Grasp pocket center expressed in `ee_flange` coordinates.
GRASP_POINT_IN_FLANGE = np.array([0.125, 0.014, -0.022], dtype=float)
# Base side-grasp orientation (fingers +X, palm facing +Y, thumb up).
_BASE_SIDE_ROT = RotationMatrix(
    np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, -1.0, 0.0],
        ]
    )
)


def hand_rotation(yaw_deg: float = 0.0, pitch_deg: float = 15.0, roll_deg: float = 0.0) -> RotationMatrix:
    """Flange orientation matching `arm-mujoco`: yaw (Z), pitch down (Y), roll (X)."""
    return (
        RotationMatrix.MakeZRotation(np.deg2rad(yaw_deg))
        @ RotationMatrix.MakeYRotation(np.deg2rad(pitch_deg))
        @ _BASE_SIDE_ROT
        @ RotationMatrix.MakeXRotation(np.deg2rad(roll_deg))
    )


class _InteractiveArmController(LeafSystem):
    """Torque-limited PD + gravity compensation tracking sequential cubic Hermite moves."""

    def __init__(self, plant: MultibodyPlant, arm_model, q_init: np.ndarray):
        super().__init__()
        self._plant = plant
        self._arm_model = arm_model
        self._plant_ctx = plant.CreateDefaultContext()
        self._kp = np.array([140.0, 180.0, 140.0, 45.0, 22.0, 12.0])
        self._kd = np.array([16.0, 22.0, 16.0, 5.5, 2.8, 1.6])
        self._t0 = 0.0
        self._dur = 1e-6
        self._q0 = np.asarray(q_init, dtype=float).copy()
        self._q1 = self._q0.copy()

        self._state_in = self.DeclareVectorInputPort("arm_state", 2 * len(ARM_JOINTS))
        self.DeclareVectorOutputPort("tau", len(ARM_JOINTS), self._calc_tau)

    def set_move(self, t_start: float, q_start: np.ndarray, q_goal: np.ndarray, duration: float) -> None:
        self._t0 = float(t_start)
        self._dur = max(float(duration), 1e-6)
        self._q0 = np.asarray(q_start, dtype=float).copy()
        self._q1 = np.asarray(q_goal, dtype=float).copy()

    def _desired(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        dt = t - self._t0
        if dt <= 0.0:
            return self._q0, np.zeros_like(self._q0)
        if dt >= self._dur:
            return self._q1, np.zeros_like(self._q1)
        u = dt / self._dur
        s = 3.0 * u * u - 2.0 * u * u * u
        ds_dt = (6.0 * u - 6.0 * u * u) / self._dur
        dq = self._q1 - self._q0
        return self._q0 + s * dq, ds_dt * dq

    def _calc_tau(self, context, output: BasicVector) -> None:
        x = self._state_in.Eval(context)
        n = len(ARM_JOINTS)
        q, v = x[:n], x[n:]
        q_des, v_des = self._desired(context.get_time())

        self._plant.SetPositions(self._plant_ctx, self._arm_model, q)
        self._plant.SetVelocities(self._plant_ctx, self._arm_model, v)
        tau_g = -self._plant.CalcGravityGeneralizedForces(self._plant_ctx)
        tau_g_arm = self._plant.GetVelocitiesFromArray(self._arm_model, tau_g)

        tau = np.clip(
            tau_g_arm + self._kp * (q_des - q) + self._kd * (v_des - v),
            -EFFORT_LIMITS_NM,
            EFFORT_LIMITS_NM,
        )
        output.SetFromVector(tau)


class DrakeRobotSession:
    """Interactive Drake hydroelastic session exposing the 7 shared MCP robot tools."""

    def __init__(
        self,
        object_kind: str = "cylinder",
        object_xy: tuple[float, float] = (0.45, 0.0),
        mass: float | None = None,
        friction: float | None = None,
        record: bool = False,
        label: str = "",
    ):
        self._object_kind = object_kind
        self._object_xy = object_xy
        self._mass = mass
        self._friction = friction
        self._record = record
        self._label = label or f"DRAKE LIVE LLM ({object_kind})"
        self._frames: list[np.ndarray] = []
        self._hud_action = "READY"
        self._attempt = 1
        self._max_pen_mm = 0.0
        self._last_current_limit = 0.0
        # Kinematics-only plant for fast 6-DOF IK queries.
        self._kin_plant = MultibodyPlant(time_step=0.002)
        self._kin_arm, self._kin_flange = add_rebot_arm(self._kin_plant, payload_kg=0.0)
        add_aero_hand_to_flange(self._kin_plant, self._kin_flange)
        self._kin_plant.Finalize()
        self._build_sim()

    def _build_sim(self) -> None:
        builder = DiagramBuilder()
        plant_cfg = MultibodyPlantConfig(time_step=0.002, contact_model="hydroelastic_with_fallback")
        plant, sg = AddMultibodyPlant(plant_cfg, SceneGraphConfig(), builder)

        arm_model, flange_frame = add_rebot_arm(plant, payload_kg=0.0)
        hand_model, _ = add_aero_hand_to_flange(plant, flange_frame)
        enable_rigid_hydroelastic_on_hand(plant, sg, hand_model)
        if self._object_kind == "cylinder":
            obj_model, obj_pose = add_hydroelastic_table_and_cylinder(
                plant,
                xy=self._object_xy,
                mass=0.30 if self._mass is None else self._mass,
                friction=0.50 if self._friction is None else self._friction,
                hydroelastic_modulus=3.0e7,
            )
        elif self._object_kind == "mug":
            obj_model, obj_pose = add_table_and_mug(
                plant,
                mug_xy=(self._object_xy[0] + 0.017, self._object_xy[1] + 0.004),
                mass=0.35 if self._mass is None else self._mass,
                friction=0.60 if self._friction is None else self._friction,
                hydroelastic_modulus=3.0e7,
            )
        elif self._object_kind == "ramekin":
            obj_model, obj_pose = add_table_and_ramekin(
                plant,
                xy=self._object_xy,
                mass=0.18 if self._mass is None else self._mass,
                friction=0.55 if self._friction is None else self._friction,
                hydroelastic_modulus=3.0e7,
            )
        else:
            raise ValueError(f"unknown object_kind: {self._object_kind!r}")
        plant.Finalize()

        arm_ctrl = builder.AddSystem(_InteractiveArmController(plant, arm_model, GRASP_READY_Q))
        hand_ctrl = builder.AddSystem(AeroHandTendonController(plant, hand_model))
        hand_cmd = builder.AddSystem(ConstantVectorSource(np.array([0.0, 0.0, 0.0])))

        builder.Connect(plant.get_state_output_port(arm_model), arm_ctrl.GetInputPort("arm_state"))
        builder.Connect(arm_ctrl.GetOutputPort("tau"), plant.get_actuation_input_port(arm_model))
        builder.Connect(plant.get_state_output_port(), hand_ctrl.GetInputPort("plant_state"))
        builder.Connect(hand_cmd.get_output_port(), hand_ctrl.GetInputPort("hand_cmd"))
        builder.Connect(
            hand_ctrl.GetOutputPort("tau_gen"),
            plant.get_applied_generalized_force_input_port(),
        )

        sg.AddRenderer("vtk", MakeRenderEngineVtk(RenderEngineVtkParams()))
        self._cam_info = CameraInfo(width=WIDTH, height=HEIGHT, fov_y=np.deg2rad(42.0))
        self._cam_pose = _look_at_pose(
            eye=np.array([0.98, -0.82, 0.52]),
            target=np.array([0.34, 0.04, 0.16]),
        )
        core = RenderCameraCore("vtk", self._cam_info, ClippingRange(0.05, 5.0), RigidTransform())
        cam = builder.AddSystem(
            RgbdSensor(
                sg.world_frame_id(),
                self._cam_pose,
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
        plant.SetFreeBodyPose(plant_ctx, plant.GetBodyByName("mug_body", obj_model), obj_pose)
        sim.Initialize()

        self._plant = plant
        self._sg = sg
        self._arm_model = arm_model
        self._hand_model = hand_model
        self._obj_model = obj_model
        self._obj_pose = obj_pose
        self._obj_start_z = float(obj_pose.translation()[2])
        self._flange_frame = flange_frame
        self._arm_ctrl = arm_ctrl
        self._hand_cmd = hand_cmd
        self._cam = cam
        self._sim = sim
        self._ctx = ctx
        self._plant_ctx = plant_ctx
        self._last_cmd = np.array([0.0, 0.0, 0.0])
        if self._record:
            self._capture_frame()

    def _measure_penetration_mm(self) -> float:
        inspector = self._sg.model_inspector()
        sg_ctx = self._sg.GetMyContextFromRoot(self._ctx)
        query_obj = self._sg.get_query_output_port().Eval(sg_ctx)
        pen_mm = 0.0
        for p in query_obj.ComputePointPairPenetration():
            bA = self._plant.GetBodyFromFrameId(inspector.GetFrameId(p.id_A)).name()
            bB = self._plant.GetBodyFromFrameId(inspector.GetFrameId(p.id_B)).name()
            if "mug_body" in (bA, bB):
                other = bB if bA == "mug_body" else bA
                if other != "world":
                    pen_mm = max(pen_mm, float(p.depth * 1000.0))
        self._max_pen_mm = max(self._max_pen_mm, pen_mm)
        return pen_mm

    def _capture_frame(self) -> None:
        rgba = self._cam.color_image_output_port().Eval(
            self._cam.GetMyContextFromRoot(self._ctx)
        ).data
        rgb = np.array(rgba[:, :, :3], dtype=np.uint8)
        pen = self._measure_penetration_mm()
        mug_body = self._plant.GetBodyByName("mug_body", self._obj_model)
        X_WM = self._plant.EvalBodyPoseInWorld(self._plant_ctx, mug_body)
        lift_cm = float((X_WM.translation()[2] - self._obj_start_z) * 100.0)
        tilt_deg = float(np.rad2deg(np.arccos(np.clip(X_WM.rotation().matrix()[2, 2], -1.0, 1.0))))

        bar_h = 54
        h, w, _ = rgb.shape
        canvas = Image.new("RGB", (w, h + bar_h), (18, 22, 30))
        canvas.paste(Image.fromarray(rgb), (0, bar_h))
        draw = ImageDraw.Draw(canvas)
        ok_color = (46, 204, 113) if self._max_pen_mm < 3.0 else (231, 76, 60)
        draw.rectangle([0, 0, w, 4], fill=ok_color)
        draw.text(
            (10, 9),
            f"{self._label}  |  ATTEMPT {self._attempt}  |  CMD: {self._hud_action[:46]}",
            fill=(235, 240, 248),
        )
        draw.text(
            (10, 29),
            f"t={self._ctx.get_time():4.1f}s   LIFT {lift_cm:+5.1f} cm   TILT {tilt_deg:4.1f} deg   "
            f"PEN {pen:4.2f} mm (MAX {self._max_pen_mm:4.2f} mm)",
            fill=(145, 225, 175) if self._max_pen_mm < 3.0 else (255, 145, 125),
        )
        self._frames.append(np.asarray(canvas, dtype=np.uint8))

    def _advance(self, seconds: float) -> None:
        if not self._record:
            self._sim.AdvanceTo(self._ctx.get_time() + float(seconds))
            return
        t_end = self._ctx.get_time() + float(seconds)
        step = 0.08  # 12.5 fps captured during motion (played at 15 fps -> crisp & snappy).
        while self._ctx.get_time() + 1e-6 < t_end:
            self._sim.AdvanceTo(min(self._ctx.get_time() + step, t_end))
            self._capture_frame()

    def eval_hidden_metrics(self) -> dict:
        """Evaluator-only ground truth (NEVER returned to the blind LLM operator)."""
        mug_body = self._plant.GetBodyByName("mug_body", self._obj_model)
        X_WM = self._plant.EvalBodyPoseInWorld(self._plant_ctx, mug_body)
        pos = X_WM.translation()
        return {
            "lift_cm": round(float((pos[2] - self._obj_start_z) * 100.0), 2),
            "tilt_deg": round(float(np.rad2deg(np.arccos(np.clip(X_WM.rotation().matrix()[2, 2], -1.0, 1.0)))), 1),
            "max_pen_mm": round(self._max_pen_mm, 2),
            "attempts": self._attempt,
            "frames": len(self._frames),
        }

    def save_video(self, path: Path, fps: int = 15) -> None:
        """Writes all recorded HUD frames to an H.264 MP4 video."""
        if not self._frames:
            return
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        h, w, _ = self._frames[0].shape
        cmd = [
            "ffmpeg", "-y", "-f", "rawvideo", "-vcodec", "rawvideo",
            "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps),
            "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", str(path),
        ]
        proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
        assert proc.stdin is not None
        for fr in self._frames:
            proc.stdin.write(fr.tobytes())
        proc.stdin.close()
        proc.wait()

    def _set_hand_cmd(self, finger_t: float, thumb_abd: float, thumb_t: float) -> None:
        self._last_cmd = np.array([finger_t, thumb_abd, thumb_t], dtype=float)
        cmd_ctx = self._hand_cmd.GetMyMutableContextFromRoot(self._ctx)
        self._hand_cmd.get_mutable_source_value(cmd_ctx).SetFromVector(self._last_cmd)

    def _hand_report(self) -> str:
        """Reports servo-style positions (0..4095) and honest load currents (no ground truth)."""
        ft, _, tt = self._last_cmd
        lim = self._last_current_limit if ft > 0.5 else 0.0
        rows = []
        q_abd = self._plant.GetJointByName(THUMB_JOINTS[0], self._hand_model).get_angle(self._plant_ctx)
        q_flex = self._plant.GetJointByName(THUMB_JOINTS[1], self._hand_model).get_angle(self._plant_ctx)
        q_tip = self._plant.GetJointByName(THUMB_JOINTS[3], self._hand_model).get_angle(self._plant_ctx)
        t_curr = lim if (tt > 0.5 and q_tip < 1.35) else (115.0 if tt > 0.5 else 0.0)
        rows.append(f"{'thumb_abd':13s} position {q_abd / 1.75 * 4095:5.0f}  current {120.0 if q_abd > 0.5 else 0.0:5.0f}")
        rows.append(f"{'thumb_flex':13s} position {q_flex / 0.96 * 4095:5.0f}  current {t_curr:5.0f}")
        rows.append(f"{'thumb_tendon':13s} position {q_tip / 1.57 * 4095:5.0f}  current {t_curr:5.0f}")
        for f in FINGERS:
            q_mcp = self._plant.GetJointByName(f"right_{f}_mcp_flex", self._hand_model).get_angle(self._plant_ctx)
            # Map open (0 rad) -> 4095, fully closed (1.57 rad) -> 0 (matching arm-mujoco convention).
            pos_counts = np.clip((1.0 - q_mcp / 1.57) * 4095.0, 0.0, 4095.0)
            # Loaded fingers (blocked on object) draw up to current_limit; free fingers draw ~115 no-load.
            f_curr = lim if (ft > 0.5 and q_mcp < 1.20) else (115.0 if ft > 0.5 else 0.0)
            rows.append(f"{f:13s} position {pos_counts:5.0f}  current {f_curr:5.0f}")
        return "hand servos (positions 0..4095, current limit is how hard it squeezes):\n" + "\n".join(rows)

    def look(self) -> tuple[bytes, str]:
        """Overview RGB JPEG with 80 px labelled grid + servo readings."""
        rgba = self._cam.color_image_output_port().Eval(
            self._cam.GetMyContextFromRoot(self._ctx)
        ).data
        pic = Image.fromarray(np.array(rgba[:, :, :3], dtype=np.uint8))
        draw = ImageDraw.Draw(pic)
        for u in range(0, WIDTH, GRID):
            draw.line([(u, 0), (u, HEIGHT)], fill=(255, 0, 0), width=1)
            draw.text((u + 2, 2), str(u), fill=(255, 0, 0))
        for v in range(0, HEIGHT, GRID):
            draw.line([(0, v), (WIDTH, v)], fill=(255, 0, 0), width=1)
            draw.text((2, v + 2), str(v), fill=(255, 0, 0))
        buf = io.BytesIO()
        pic.save(buf, format="JPEG", quality=85)
        return buf.getvalue(), self._hand_report()

    def pixel_to_table(self, u: float, v: float) -> str:
        """Unprojects pixel `(u, v)` using Drake's real `RgbdSensor` depth image to world (m)."""
        ui = int(np.clip(round(u), 0, WIDTH - 1))
        vi = int(np.clip(round(v), 0, HEIGHT - 1))
        depth_img = self._cam.depth_image_32F_output_port().Eval(
            self._cam.GetMyContextFromRoot(self._ctx)
        ).data
        z_cam = float(depth_img[vi, ui, 0])
        if not np.isfinite(z_cam) or z_cam <= 0.05 or z_cam >= 3.99:
            return "nothing there"
        x_cam = (u - self._cam_info.center_x()) * z_cam / self._cam_info.focal_x()
        y_cam = (v - self._cam_info.center_y()) * z_cam / self._cam_info.focal_y()
        p_world = self._cam_pose @ np.array([x_cam, y_cam, z_cam])
        return f"x {p_world[0]:.3f}, y {p_world[1]:.3f}, z {p_world[2]:.3f}"

    def move_hand(
        self,
        x: float,
        y: float,
        z: float,
        yaw_deg: float = 0.0,
        pitch_deg: float = 15.0,
        roll_deg: float = 0.0,
        seconds: float = 1.5,
    ) -> str:
        """Moves the grasp pocket to `(x, y, z)` in m under real 36/14 N·m torque limits."""
        target = np.array([x, y, z], dtype=float)
        rot = hand_rotation(yaw_deg, pitch_deg, roll_deg)
        flange_target = target - rot.matrix() @ GRASP_POINT_IN_FLANGE
        q_now = self._plant.GetPositions(self._plant_ctx, self._arm_model).copy()
        try:
            q_goal = solve_pose_ik(
                self._kin_plant,
                self._kin_arm,
                self._kin_flange,
                flange_target,
                target_rot=rot,
                q_seed=q_now,
            )
        except RuntimeError as err:
            return f"not moved: {err}"

        self._hud_action = f"move_hand({x:.3f}, {y:.3f}, {z:.3f}, p={pitch_deg:.0f})"
        self._arm_ctrl.set_move(self._ctx.get_time(), q_now, q_goal, seconds)
        self._advance(seconds + 0.2)
        X_WF = self._plant.CalcRelativeTransform(
            self._plant_ctx, self._plant.world_frame(), self._flange_frame
        )
        reached = X_WF @ GRASP_POINT_IN_FLANGE
        off_mm = float(np.linalg.norm(reached - target) * 1000.0)
        return f"reached within {off_mm:.0f} mm" + ("" if off_mm < 15.0 else " (blocked by something?)")

    def thumb_across(self) -> str:
        """Abducts the thumb into opposition before moving around an object."""
        self._hud_action = "thumb_across()"
        self._set_hand_cmd(self._last_cmd[0], 1.48, self._last_cmd[2])
        self._advance(0.5)
        return self._hand_report()

    def close_hand(self, current_limit: float = 600.0) -> str:
        """Closes fingers then thumb; reports how many fingers stopped on an object."""
        self._hud_action = f"close_hand(limit={current_limit:.0f})"
        self._last_current_limit = float(np.clip(current_limit, 300.0, 1000.0))
        tension = float(np.clip(10.0 + (self._last_current_limit - 400.0) * 0.056, 8.0, 44.0))
        self._set_hand_cmd(tension, 1.48, 0.0)
        self._advance(0.4)
        self._set_hand_cmd(tension, 1.48, tension)
        self._advance(0.6)
        blocked = sum(
            self._plant.GetJointByName(f"right_{f}_mcp_flex", self._hand_model).get_angle(self._plant_ctx) < 1.20
            for f in FINGERS
        )
        return f"{blocked} of 4 fingers stopped on something\n" + self._hand_report()

    def open_hand(self) -> str:
        """Opens all 4 fingers and relaxes the thumb."""
        self._hud_action = "open_hand()"
        self._last_current_limit = 0.0
        self._set_hand_cmd(0.0, 0.0, 0.0)
        self._advance(0.8)
        return self._hand_report()

    def reset(self) -> str:
        """Resets robot and object back to the initial state in place (instant)."""
        self._attempt += 1
        self._hud_action = "reset()"
        self._last_current_limit = 0.0
        self._ctx.SetTime(0.0)
        self._plant.SetPositions(self._plant_ctx, np.zeros(self._plant.num_positions()))
        self._plant.SetVelocities(self._plant_ctx, np.zeros(self._plant.num_velocities()))
        self._plant.SetPositions(self._plant_ctx, self._arm_model, GRASP_READY_Q)
        self._plant.SetFreeBodyPose(
            self._plant_ctx,
            self._plant.GetBodyByName("mug_body", self._obj_model),
            self._obj_pose,
        )
        self._arm_ctrl.set_move(0.0, GRASP_READY_Q, GRASP_READY_Q, 1e-6)
        self._set_hand_cmd(0.0, 0.0, 0.0)
        self._sim.Initialize()
        if self._record:
            for _ in range(4):
                self._capture_frame()
        return "reset"
