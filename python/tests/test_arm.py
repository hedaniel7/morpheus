"""The reBot arm carries the hand with real motor limits: it holds still, reaches
the mug without pushing into anything, and never exceeds its torques."""

import numpy as np

from morpheus.arm import hand_pose
from morpheus.robot import Robot


def deepest_contact(robot, bodies=("mug", "world")) -> float:
    """Deepest penetration in m between the robot and the given bodies."""
    model, data = robot.model, robot.data
    deepest = 0.0
    for c in data.contact[: data.ncon]:
        names = {model.body(model.geom_bodyid[g]).name for g in (c.geom1, c.geom2)}
        if names & set(bodies) and names != {"mug", "world"}:
            deepest = max(deepest, -c.dist)
    return deepest


def test_holds_its_pose_against_gravity():
    robot = Robot()
    start, _ = robot.arm.tcp()
    robot.wait(2.0)
    end, _ = robot.arm.tcp()
    assert np.linalg.norm(end - start) < 0.001


def test_reaches_beside_the_mug_without_pushing():
    robot = Robot()
    mug = robot.data.body("mug").xpos.copy()
    deepest = 0.0

    def watch():
        nonlocal deepest
        deepest = max(deepest, deepest_contact(robot))
        assert np.all(np.abs(robot.data.ctrl[robot.arm.motors]) <= robot.arm.limit + 1e-9)

    robot.watchers.append(watch)
    # Above, then beside the mug with the palm facing it.
    for target in (mug + [0, -0.08, 0.10], mug + [0, -0.08, 0.01]):
        robot.reach(target, hand_pose(15), 1.5)
        robot.wait(0.5)
        reached, _ = robot.arm.tcp()
        assert np.linalg.norm(reached - target) < 0.005

    assert deepest < 0.003
    assert np.linalg.norm(robot.data.body("mug").xpos - mug) < 0.002
