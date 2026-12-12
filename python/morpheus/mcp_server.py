"""MCP tools for operating the simulated robot, like the hackathon winner's.

A language model looks through the camera, picks pixels, and calls a few big,
safe tools. The tools do the geometry, the arm limits and the hand's servo
loops. Physics runs only during a tool call, so the world waits while the
model thinks. Nothing here returns the simulator's ground truth: positions
come from the camera ray (a depth camera on the real robot), the hand reports
only servo positions and currents.

    uv run python -m morpheus.mcp_server
"""

import io

import mujoco
import numpy as np
from mcp.server.fastmcp import FastMCP, Image
from PIL import Image as Picture, ImageDraw

from morpheus import scene
from morpheus.grasp_search import hand_rotation
from morpheus.hand import CHANNELS, FINGERS
from morpheus.robot import Robot

WIDTH, HEIGHT, GRID = 640, 480, 80
CAMERA = "overview"

server = FastMCP("morpheus")


def load(obj: str = "cylinder") -> None:
    """Build the world with `obj` (one of scene.OBJECTS) to grasp."""
    global model, robot, renderer
    model = scene.build(obj)
    robot = Robot(model)
    renderer = mujoco.Renderer(model, HEIGHT, WIDTH)


load()


def _hand_report() -> str:
    lines = [f"{name:13s} position {p:5.0f}  current {c:5.0f}"
             for (name, *_), p, c in zip(CHANNELS, robot.hand.positions(), robot.hand.current)]
    return "hand servos (positions 0..4095, current limit is how hard it squeezes):\n" + "\n".join(lines)


@server.tool()
def look() -> list:
    """Camera image with a labelled pixel grid, plus the hand's servo readings.
    Use pixel_to_table on a pixel to get its position on the table."""
    renderer.update_scene(robot.data, CAMERA)
    picture = Picture.fromarray(renderer.render())
    draw = ImageDraw.Draw(picture)
    for u in range(0, WIDTH, GRID):
        draw.line([(u, 0), (u, HEIGHT)], fill=(255, 0, 0), width=1)
        draw.text((u + 2, 2), str(u), fill=(255, 0, 0))
    for v in range(0, HEIGHT, GRID):
        draw.line([(0, v), (WIDTH, v)], fill=(255, 0, 0), width=1)
        draw.text((2, v + 2), str(v), fill=(255, 0, 0))
    jpeg = io.BytesIO()
    picture.save(jpeg, format="JPEG", quality=85)
    return [Image(data=jpeg.getvalue(), format="jpeg"), _hand_report()]


@server.tool()
def pixel_to_table(u: float, v: float) -> str:
    """World position (m) of the surface seen at pixel (u, v): x forward from
    the arm's base, y to the left, z up (table top is z = 0)."""
    cam = model.camera(CAMERA).id
    half = np.tan(np.radians(model.cam_fovy[cam]) / 2)
    ray = np.array([(2 * (u + 0.5) / WIDTH - 1) * half * WIDTH / HEIGHT,
                    (1 - 2 * (v + 0.5) / HEIGHT) * half, -1.0])
    direction = robot.data.cam_xmat[cam].reshape(3, 3) @ ray
    hit = np.array([-1], dtype=np.int32)
    groups = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)  # table and objects, not the robot
    distance = mujoco.mj_ray(model, robot.data, robot.data.cam_xpos[cam], direction, groups, 1, -1, hit)
    if distance < 0:
        return "nothing there"
    x, y, z = robot.data.cam_xpos[cam] + distance * direction
    return f"x {x:.3f}, y {y:.3f}, z {z:.3f}"


@server.tool()
def move_hand(x: float, y: float, z: float, yaw_deg: float = 0, pitch_deg: float = 15,
              roll_deg: float = 0, seconds: float = 1.5) -> str:
    """Moves the hand's grasp point (in front of the palm) to (x, y, z) in m.
    At zero angles the fingers point forward (+x), the palm faces left (+y),
    the thumb is up. yaw turns about the vertical, pitch tips the fingers
    down, roll turns the hand about the fingers. The arm moves with its real
    motor limits, so it may stop short if something is in the way."""
    target = np.array([x, y, z])
    try:
        robot.reach(target, hand_rotation(yaw_deg, pitch_deg, roll_deg), seconds)
    except ValueError as unreachable:
        return f"not moved: {unreachable}"
    robot.wait(0.2)
    reached, _ = robot.arm.tcp()
    off = np.linalg.norm(reached - target) * 1000
    return f"reached within {off:.0f} mm" + ("" if off < 10 else " (blocked by something?)")


@server.tool()
def thumb_across() -> str:
    """Swings the thumb in front of the palm, opening a C with the fingers.
    Do this before moving around an object you want to hold."""
    robot.hand.set([0], 1.0, 500)
    robot.wait(0.5)
    return _hand_report()


@server.tool()
def close_hand(current_limit: float = 600) -> str:
    """Closes fingers, then the thumb, squeezing with at most `current_limit`
    (400 gentle .. 900 firm). Fingers that stop well short of fully closed
    (position above ~300) are pressing on something."""
    robot.hand.set(FINGERS + [0], 1.0, current_limit)
    robot.wait(0.4)
    robot.hand.set([1, 2], 1.0, current_limit)
    robot.wait(0.6)
    blocked = sum(robot.hand.positions()[f] > 300 for f in FINGERS)
    return f"{blocked} of 4 fingers stopped on something\n" + _hand_report()


@server.tool()
def open_hand() -> str:
    """Opens all fingers and the thumb."""
    robot.hand.set(range(len(CHANNELS)), 0.0, 500)
    robot.wait(0.8)
    return _hand_report()


@server.tool()
def reset() -> str:
    """Puts robot and objects back to the start."""
    global robot
    robot = Robot(model)
    return "reset"


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--object", choices=scene.OBJECTS, default="cylinder")
    load(parser.parse_args().object)
    server.run()
