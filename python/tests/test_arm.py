"""The reBot arm carries the hand with real motor limits: it holds still, reaches
the mug without pushing into anything, and never exceeds its torques."""

import mujoco
import numpy as np
import pytest

from morpheus import scene
from morpheus.arm import Arm, hand_pose

READY = [0.0, 1.0, 1.0, 0.0, 0.0, 0.0]


@pytest.fixture
def arm():
    model = scene.build()
    data = mujoco.MjData(model)
    arm = Arm(model, data)
    data.qpos[arm.qpos] = READY
    arm.goal = arm.q
    mujoco.mj_forward(model, data)
    return arm


def deepest_contact(arm, bodies=("mug", "world")) -> float:
    """Deepest penetration in m between the hand/arm and the given bodies."""
    model, data = arm.model, arm.data
    deepest = 0.0
    for c in data.contact[: data.ncon]:
        names = {model.body(model.geom_bodyid[g]).name for g in (c.geom1, c.geom2)}
        if names & set(bodies) and names != {"mug", "world"}:
            deepest = max(deepest, -c.dist)
    return deepest


def test_holds_its_pose_against_gravity(arm):
    start, _ = arm.tcp()
    arm.step(2000)
    end, _ = arm.tcp()
    assert np.linalg.norm(end - start) < 0.001


def test_reaches_beside_the_mug_without_pushing(arm):
    mug = arm.data.body("mug").xpos.copy()
    deepest = 0.0

    def watch():
        nonlocal deepest
        deepest = max(deepest, deepest_contact(arm))
        assert np.all(np.abs(arm.data.ctrl[arm.motors]) <= arm.limit + 1e-9)

    for target in (mug + [-0.10, 0, 0.15], mug + [-0.09, 0, 0.035]):
        arm.move(arm.solve(target, hand_pose(15)), 1.5, watch)
        arm.step(500)
        reached, _ = arm.tcp()
        assert np.linalg.norm(reached - target) < 0.005

    assert deepest < 0.003
    assert np.linalg.norm(arm.data.body("mug").xpos - mug) < 0.002
