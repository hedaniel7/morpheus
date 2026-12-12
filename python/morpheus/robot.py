"""The whole robot: reBot arm + Aero Hand, stepped together."""

import mujoco
import numpy as np

from morpheus import scene
from morpheus.arm import Arm
from morpheus.hand import Hand

READY = [0.0, 1.0, 1.0, 0.0, 0.0, 0.0]  # hand raised above the table


class Robot:
    def __init__(self, model: mujoco.MjModel | None = None):
        self.model = model or scene.build()
        self.data = mujoco.MjData(self.model)
        self.data.qpos[[self.model.joint(f"joint{i}").qposadr[0] for i in range(1, 7)]] = READY
        self.arm = Arm(self.model, self.data)
        self.hand = Hand(self.model, self.data)
        self.watchers = []  # called after every physics step, e.g. to record

    def step(self, steps: int = 1) -> None:
        for _ in range(steps):
            self.arm.control()
            self.hand.control()
            mujoco.mj_step(self.model, self.data)
            for watch in self.watchers:
                watch()

    def wait(self, seconds: float) -> None:
        self.step(int(seconds / self.model.opt.timestep))

    def move(self, q_goal, seconds: float) -> None:
        """Moves the arm smoothly to `q_goal` in joint space (min-jerk)."""
        start = self.arm.q
        n = max(1, int(seconds / self.model.opt.timestep))
        for i in range(1, n + 1):
            s = i / n
            self.arm.goal = start + (10 * s**3 - 15 * s**4 + 6 * s**5) * (np.asarray(q_goal) - start)
            self.step()

    def reach(self, pos, rot, seconds: float) -> None:
        """Moves the hand's grasp point to `pos` with rotation `rot`."""
        self.move(self.arm.solve(pos, rot), seconds)
