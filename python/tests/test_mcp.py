"""The MCP tools see and move the robot without reading the simulator's truth."""

import numpy as np
import pytest

from morpheus import mcp_server as tools
from morpheus import scene


def _pixel(point):
    """Where `point` appears in the camera image (only to choose a pixel)."""
    data, model = tools.robot.data, tools.model
    cam = model.camera(tools.CAMERA).id
    seen = data.cam_xmat[cam].reshape(3, 3).T @ (np.array(point) - data.cam_xpos[cam])
    half = np.tan(np.radians(model.cam_fovy[cam]) / 2)
    u = (seen[0] / -seen[2] / (half * tools.WIDTH / tools.HEIGHT) + 1) / 2 * tools.WIDTH - 0.5
    v = (1 - seen[1] / -seen[2] / half) / 2 * tools.HEIGHT - 0.5
    return u, v


def test_a_pixel_on_the_mug_gives_the_mug_top():
    tools.reset()
    assert tools.pixel_to_table(*_pixel([0.45, 0, 0.10])) == "x 0.450, y -0.000, z 0.100"


@pytest.mark.parametrize("obj", list(scene.SCANNED))
def test_the_camera_ray_sees_scanned_objects(obj):
    tools.load(obj)
    try:
        x, y, z = (float(part.split()[1]) for part in tools.pixel_to_table(*_pixel([0.45, 0, 0.02])).split(","))
        assert abs(x - 0.45) < 0.06 and abs(y) < 0.06 and z > 0.005  # on the object (table is at 0)
    finally:
        tools.load()


def test_look_returns_an_image_and_servo_readings():
    image, readings = tools.look()
    assert image.data[:2] == b"\xff\xd8"  # JPEG
    assert "thumb_abd" in readings


def test_move_hand_reaches_or_says_why_not():
    tools.reset()
    assert tools.move_hand(0.40, -0.10, 0.15).startswith("reached")
    assert tools.move_hand(2.0, 0, 0).startswith("not moved")
