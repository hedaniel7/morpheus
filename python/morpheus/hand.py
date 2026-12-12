"""The Aero Hand's seven Feetech servos, ported from the Rust `servo` crate.

Each servo runs the firmware's position loop with a current limit: it pulls
towards its goal, but never with more current than the limit. That limit is
how hard the hand grips. Units are the firmware's: positions in counts
(4096 per turn), currents in raw units (stall ≈ 1000).
"""

import math

import mujoco
import numpy as np

COUNTS_PER_RAD = 4096 / (2 * math.pi)
SPOOL_RADIUS = 0.009  # m

# Servo (HLS3606M) constants, same as servo/src/lib.rs.
STALL_TORQUE = 0.59  # N·m
STALL_CURRENT = 1000.0
NO_LOAD_CURRENT = 115.0
NO_LOAD_SPEED = 11.6  # rad/s
POSITION_GAIN = 20.0  # current per count of error
VELOCITY_GAIN = 0.5  # current per count/s
TORQUE_PER_CURRENT = STALL_TORQUE / (STALL_CURRENT - NO_LOAD_CURRENT)
FREE_SPEED = NO_LOAD_SPEED / (1 - NO_LOAD_CURRENT / STALL_CURRENT)

# (servo, joint it turns, cable or None, position open, position closed)
CHANNELS = [
    ("thumb_abd", "right_thumb_cmc_abd", None, 2048, 910),
    ("thumb_flex", "thumb_flex_spool", "th_tendon1", 3231, 2048),
    ("thumb_tendon", "thumb_tendon_spool", "th_tendon2", 1115, 4095),
    ("index", "index_spool", "if_tendon0", 3278, 0),
    ("middle", "middle_spool", "mf_tendon0", 3278, 0),
    ("ring", "ring_spool", "rf_tendon0", 3278, 0),
    ("pinky", "pinky_spool", "pf_tendon0", 3278, 0),
]
FINGERS = [3, 4, 5, 6]
THUMB = [0, 1, 2]


class Hand:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, prefix: str = "hand/"):
        self.model, self.data = model, data
        mujoco.mj_forward(model, data)
        self.qpos, self.dofs, self.motors, self.ratio, self.open = [], [], [], [], []
        self.extend = np.array([c[3] for c in CHANNELS], float)
        self.grasp = np.array([c[4] for c in CHANNELS], float)
        for name, joint, cable, extend, grasp in CHANNELS:
            j = model.joint(prefix + joint)
            direction = math.copysign(1.0, grasp - extend)
            self.qpos.append(j.qposadr[0])
            self.dofs.append(j.dofadr[0])
            self.motors.append(model.actuator(prefix + name).id)
            if cable is None:
                self.ratio.append(direction)
                self.open.append(0.0)
            else:
                # Wind up the slack so the cable is just taut with the hand open,
                # like homing does on the real hand.
                t = model.tendon(prefix + cable)
                self.ratio.append(direction * SPOOL_RADIUS)
                self.open.append(model.tendon_range[t.id, 1] - data.ten_length[t.id])
        self.qpos, self.dofs, self.ratio, self.open = map(np.array, (self.qpos, self.dofs, self.ratio, self.open))
        data.qpos[self.qpos] = self.open
        mujoco.mj_forward(model, data)

        self.goal = self.extend.copy()
        self.current_limit = np.full(len(CHANNELS), 500.0)
        self.current = np.zeros(len(CHANNELS))

    def positions(self) -> np.ndarray:
        """Servo positions in counts, as the firmware reports them."""
        turned = (self.data.qpos[self.qpos] - self.open) / self.ratio
        return self.extend + turned * COUNTS_PER_RAD

    def set(self, channels, closed: float, current_limit: float) -> None:
        """Sends channels towards `closed` (0 = open, 1 = closed) with a current limit."""
        channels = list(channels)
        self.goal[channels] = self.extend[channels] + closed * (self.grasp[channels] - self.extend[channels])
        self.current_limit[channels] = current_limit

    def control(self) -> None:
        """Steps the seven servo loops and applies their torques. Once per physics step."""
        position = self.positions()
        speed = self.data.qvel[self.dofs] / self.ratio * COUNTS_PER_RAD
        wanted = np.clip(POSITION_GAIN * (self.goal - position) - VELOCITY_GAIN * speed,
                         -self.current_limit, self.current_limit)
        # Back-EMF leaves less current in the direction the shaft is turning.
        back_emf = STALL_CURRENT * (speed / COUNTS_PER_RAD) / FREE_SPEED
        self.current = np.clip(wanted, -STALL_CURRENT - back_emf, STALL_CURRENT - back_emf)
        self.data.ctrl[self.motors] = TORQUE_PER_CURRENT * self.current / self.ratio
