"""The MCP tools see and move the robot without reading the simulator's truth."""

import numpy as np

from morpheus import mcp_server as tools


def test_a_pixel_on_the_mug_gives_the_mug_top():
    tools.reset()
    data, model = tools.robot.data, tools.model
    cam = model.camera(tools.CAMERA).id
    # Project the mug's top centre into the image (only to choose a pixel).
    seen = data.cam_xmat[cam].reshape(3, 3).T @ (np.array([0.45, 0, 0.10]) - data.cam_xpos[cam])
    half = np.tan(np.radians(model.cam_fovy[cam]) / 2)
    u = (seen[0] / -seen[2] / (half * tools.WIDTH / tools.HEIGHT) + 1) / 2 * tools.WIDTH - 0.5
    v = (1 - seen[1] / -seen[2] / half) / 2 * tools.HEIGHT - 0.5
    assert tools.pixel_to_table(u, v) == "x 0.450, y -0.000, z 0.100"


def test_look_returns_an_image_and_servo_readings():
    image, readings = tools.look()
    assert image.data[:2] == b"\xff\xd8"  # JPEG
    assert "thumb_abd" in readings


def test_move_hand_reaches_or_says_why_not():
    tools.reset()
    assert tools.move_hand(0.40, -0.10, 0.15).startswith("reached")
    assert tools.move_hand(2.0, 0, 0).startswith("not moved")
