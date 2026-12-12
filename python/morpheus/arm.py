"""Moves the reBot arm like the real one: joint torques, capped at the motor limits.

The real arm's RoboStride motors take a joint goal and produce at most 36 N·m
(joints 1–3) or 14 N·m (joints 4–6). We do the same here: a PD controller with
gravity compensation, clipped to those limits. Nothing teleports the hand.
"""

import mujoco
import numpy as np

JOINTS = [f"joint{i}" for i in range(1, 7)]
MOTORS = [f"joint{i}_motor" for i in range(1, 7)]
TCP = "hand/grasp_site"  # point in front of the palm where an object sits

# PD gains per joint (N·m/rad, N·m·s/rad). Stiff enough to track, soft enough
# that a collision saturates the motor instead of crushing through.
KP = np.array([150.0, 150.0, 150.0, 40.0, 40.0, 20.0])
KD = np.array([15.0, 15.0, 15.0, 3.0, 3.0, 1.5])


class Arm:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model, self.data = model, data
        self.qpos = np.array([model.joint(j).qposadr[0] for j in JOINTS])
        self.dofs = np.array([model.joint(j).dofadr[0] for j in JOINTS])
        self.motors = np.array([model.actuator(a).id for a in MOTORS])
        self.limit = model.actuator_ctrlrange[self.motors, 1]
        self.low = np.array([model.joint(j).range[0] for j in JOINTS])
        self.high = np.array([model.joint(j).range[1] for j in JOINTS])
        self.goal = self.q.copy()

    @property
    def q(self) -> np.ndarray:
        return self.data.qpos[self.qpos].copy()

    def tcp(self) -> tuple[np.ndarray, np.ndarray]:
        """Position and rotation matrix of the TCP."""
        site = self.data.site(TCP)
        return site.xpos.copy(), site.xmat.reshape(3, 3).copy()

    def control(self) -> None:
        """Sets the motor torques towards `self.goal`. Call once per physics step."""
        q = self.data.qpos[self.qpos]
        qd = self.data.qvel[self.dofs]
        gravity = self.data.qfrc_bias[self.dofs]
        torque = KP * (self.goal - q) - KD * qd + gravity
        self.data.ctrl[self.motors] = np.clip(torque, -self.limit, self.limit)

    def step(self, steps: int = 1) -> None:
        for _ in range(steps):
            self.control()
            mujoco.mj_step(self.model, self.data)

    def move(self, q_goal: np.ndarray, seconds: float, on_step=None) -> None:
        """Moves smoothly to `q_goal` in joint space (min-jerk), then lets it settle."""
        start = self.q
        n = max(1, int(seconds / self.model.opt.timestep))
        for i in range(1, n + 1):
            s = i / n
            blend = 10 * s**3 - 15 * s**4 + 6 * s**5
            self.goal = start + blend * (q_goal - start)
            self.step()
            if on_step:
                on_step()

    def solve(self, pos, rot, restarts: int = 40) -> np.ndarray:
        """Joint angles that put the TCP at `pos` with rotation `rot`.

        Starts from the current pose, then from random poses, and keeps the first
        that reaches the target (or the closest). Raises if none comes within 5 mm.
        """
        rng = np.random.default_rng(0)
        best, best_error = None, np.inf
        for attempt in range(restarts + 1):
            start = self.q if attempt == 0 else rng.uniform(self.low, self.high)
            q, error = self._solve_from(start, np.asarray(pos), rot)
            if error < best_error:
                best, best_error = q, error
            if error < 1e-3:
                break
        if best_error > 5e-3:
            raise ValueError(f"cannot reach {pos} (closest {best_error * 1000:.0f} mm/mrad off)")
        return best

    def _solve_from(self, start, pos, rot, iterations: int = 500) -> tuple[np.ndarray, float]:
        """Damped least squares from `start`. Returns the joints and the remaining error."""
        scratch = mujoco.MjData(self.model)
        scratch.qpos[:] = self.data.qpos
        scratch.qpos[self.qpos] = start
        site = self.model.site(TCP).id
        jac_p = np.zeros((3, self.model.nv))
        jac_r = np.zeros((3, self.model.nv))
        for _ in range(iterations):
            mujoco.mj_kinematics(self.model, scratch)
            mujoco.mj_comPos(self.model, scratch)
            x = scratch.site_xpos[site]
            r = scratch.site_xmat[site].reshape(3, 3)
            error = np.concatenate([pos - x, _rotation_error(rot, r)])
            if np.linalg.norm(error) < 1e-4:
                break
            mujoco.mj_jacSite(self.model, scratch, jac_p, jac_r, site)
            jac = np.vstack([jac_p, jac_r])[:, self.dofs]
            step = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), error)
            step *= min(1.0, 0.2 / np.abs(step).max())  # at most 0.2 rad per iteration
            scratch.qpos[self.qpos] = np.clip(scratch.qpos[self.qpos] + step, self.low, self.high)
        return scratch.qpos[self.qpos].copy(), float(np.linalg.norm(error))


def hand_pose(pitch_deg: float) -> np.ndarray:
    """Hand rotation for reaching forward (+x) with the palm facing +y,
    fingers tipped down by `pitch_deg`."""
    side = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])
    a = np.radians(pitch_deg)
    tip_down = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    return tip_down @ side


def _rotation_error(target: np.ndarray, current: np.ndarray) -> np.ndarray:
    """Axis × angle that turns `current` into `target` (world frame)."""
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, (target @ current.T).flatten())
    error = np.zeros(3)
    mujoco.mju_quat2Vel(error, quat, 1.0)
    return error
