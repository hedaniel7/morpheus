"""Finds a grasp by dreaming: try many in simulation, keep what lifts the mug.

A grasp is ten numbers (`KNOBS`). One `episode` runs it with the real arm and
hand limits: reach above, come in, close, lift 15 cm, hold. `search` is a
cross-entropy method: sample grasps, keep the best quarter, sample around them
again. No grasp is designed by hand; we only choose what the knobs are.
"""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass

import mujoco
import numpy as np

from morpheus import scene
from morpheus.hand import FINGERS
from morpheus.robot import Robot

LIFT = 0.15  # m

# name, low, high
KNOBS = [
    ("yaw_deg", -60.0, 60.0),       # hand turned about the vertical
    ("pitch_deg", 0.0, 60.0),       # fingers tipped down
    ("roll_deg", -90.0, 90.0),      # hand turned about the fingers (thumb up .. sideways)
    ("height", 0.0, 0.05),          # grasp point above the mug's centre, m
    ("forward", -0.03, 0.03),       # grasp point shifted along the fingers, m
    ("toward_palm", -0.03, 0.03),   # grasp point shifted along the palm normal, m
    ("back_along_fingers", 0.0, 0.12),  # start of the approach, m
    ("back_from_palm", 0.0, 0.10),      # start of the approach, m
    ("thumb_first", 0.0, 1.0),      # > 0.5: thumb across before approaching
    ("current_limit", 400.0, 900.0),
]
LOW = np.array([k[1] for k in KNOBS])
HIGH = np.array([k[2] for k in KNOBS])


@dataclass
class Result:
    knobs: np.ndarray
    score: float
    lift: float = 0.0  # m the mug rose
    tilt_deg: float = 0.0
    deepest: float = 0.0  # m, deepest contact between robot and world/mug
    note: str = ""


def hand_rotation(yaw_deg, pitch_deg, roll_deg) -> np.ndarray:
    """Rotation of the hand mount. At zero: fingers +x, palm facing +y, thumb up."""
    side = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])
    y, p, r = np.radians([yaw_deg, pitch_deg, roll_deg])
    rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    return rz @ ry @ side @ rx


def episode(model: mujoco.MjModel, knobs: np.ndarray, recorder=None, mug_error=(0.0, 0.0)) -> Result:
    """Runs one grasp. `recorder(robot)` is called every physics step if given.

    `mug_error` moves the real mug (x, y in m) without telling the grasp, like
    a camera that is off by that much.
    """
    k = dict(zip([n for n, _, _ in KNOBS], knobs))
    robot = Robot(model)
    data = robot.data
    mug = data.body("mug").xpos.copy()  # where the robot believes the mug is
    data.qpos[model.joint("mug").qposadr[0] : model.joint("mug").qposadr[0] + 2] += mug_error
    mujoco.mj_forward(model, data)
    true_mug = data.body("mug").xpos.copy()
    deepest = 0.0

    def watch():
        nonlocal deepest
        for c in data.contact[: data.ncon]:
            bodies = {model.body(model.geom_bodyid[g]).name for g in (c.geom1, c.geom2)}
            if bodies & {"mug", "world"} and bodies != {"mug", "world"}:
                deepest = max(deepest, -c.dist)
        if recorder:
            recorder(robot)

    robot.watchers.append(watch)
    rot = hand_rotation(k["yaw_deg"], k["pitch_deg"], k["roll_deg"])
    fingers, palm = rot[:, 0], rot[:, 2]
    grasp = mug + [0, 0, k["height"]] + k["forward"] * fingers + k["toward_palm"] * palm
    start = grasp - k["back_along_fingers"] * fingers - k["back_from_palm"] * palm
    limit = k["current_limit"]

    try:
        if k["thumb_first"] > 0.5:
            robot.hand.set([0], 1.0, 500)
        robot.reach(start + [0, 0, 0.08], rot, 1.5)
        robot.reach(start, rot, 0.8)
        robot.reach(grasp, rot, 1.0)
        robot.hand.set(FINGERS + [0], 1.0, limit)
        robot.wait(0.4)
        robot.hand.set([1, 2], 1.0, limit)
        robot.wait(0.6)
        robot.reach(grasp + [0, 0, LIFT], rot, 1.5)
        robot.wait(0.5)
    except ValueError as unreachable:
        return Result(knobs, -1.0, note=str(unreachable))

    lift = data.body("mug").xpos[2] - true_mug[2]
    up = data.body("mug").xmat.reshape(3, 3)[:, 2]
    tilt = float(np.degrees(np.arccos(np.clip(up[2], -1, 1))))
    # Lifted share of the 15 cm, minus penalties for tipping and for pushing into things.
    score = lift / LIFT - max(0.0, tilt - 15) / 45 - max(0.0, deepest - 0.003) * 100
    return Result(knobs, score, lift, tilt, deepest)


_model = None

# Dreamed worlds: the mug where the camera says, and 1 cm off in four directions.
MUG_ERRORS = [(0.0, 0.0), (0.01, 0.0), (-0.01, 0.0), (0.0, 0.01), (0.0, -0.01)]


def _run(job):
    global _model
    if _model is None:
        _model = scene.build()
    knobs, mug_error = job
    return episode(_model, knobs, mug_error=mug_error)


def search(rounds=6, per_round=48, keep=12, seed=0, errors=MUG_ERRORS, report=print) -> list[Result]:
    """Cross-entropy search over `KNOBS`. A grasp's score is its average over
    the dreamed `errors`, so only grasps that work in all of them win.
    Returns every grasp, best first; `lift` is its worst lift."""
    rng = np.random.default_rng(seed)
    mean, spread = (LOW + HIGH) / 2, (HIGH - LOW) / 2
    everything = []
    with ProcessPoolExecutor() as pool:
        for r in range(rounds):
            samples = np.clip(rng.normal(mean, spread, (per_round, len(KNOBS))), LOW, HIGH)
            runs = list(pool.map(_run, [(k, e) for k in samples for e in errors]))
            results = []
            for i, knobs in enumerate(samples):
                mine = runs[i * len(errors) : (i + 1) * len(errors)]
                results.append(Result(
                    knobs,
                    score=float(np.mean([x.score for x in mine])),
                    lift=min(x.lift for x in mine),
                    tilt_deg=max(x.tilt_deg for x in mine),
                    deepest=max(x.deepest for x in mine),
                    note=mine[0].note,
                ))
            everything += results
            # Elite from everything so far, so a rare good grasp is not forgotten.
            elite = sorted(everything, key=lambda x: -x.score)[:keep]
            knobs = np.array([e.knobs for e in elite])
            mean, spread = knobs.mean(0), np.maximum(knobs.std(0), (HIGH - LOW) / 40)
            best = elite[0]
            report(f"round {r + 1}: best so far score {best.score:.2f}, worst-case lift "
                   f"{best.lift * 100:.1f} cm, tilt {best.tilt_deg:.0f}°, deepest "
                   f"{best.deepest * 1000:.1f} mm; reachable {sum(x.note == '' for x in results)}/{per_round}")
    return sorted(everything, key=lambda x: -x.score)


def describe(knobs) -> str:
    return ", ".join(f"{n} {v:.3g}" for (n, _, _), v in zip(KNOBS, knobs))
