"""Dreams up a grasp for the mug, then films the best one.

    uv run python examples/search_grasp.py [video.mp4] [rounds]
"""

import json
import subprocess
import sys

import mujoco
import numpy as np

from morpheus import scene
from morpheus.grasp_search import KNOBS, describe, episode, search

WIDTH, HEIGHT, FPS = 640, 480, 30


def film(knobs, path):
    model = scene.build()
    renderer = mujoco.Renderer(model, HEIGHT, WIDTH)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = np.add(scene.MUG_POS, [-0.05, 0, 0.05])
    camera.distance, camera.azimuth, camera.elevation = 0.75, 225, -20
    every = round(1 / FPS / model.opt.timestep)
    ffmpeg = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", path],
        stdin=subprocess.PIPE)
    steps = 0

    def record(robot):
        nonlocal steps
        steps += 1
        if steps % every == 0:
            renderer.update_scene(robot.data, camera)
            ffmpeg.stdin.write(renderer.render().tobytes())

    result = episode(model, knobs, record)
    ffmpeg.stdin.close()
    ffmpeg.wait()
    return result


if __name__ == "__main__":
    results = search(rounds=int(sys.argv[2]) if len(sys.argv) > 2 else 6)
    print("\nbest three:")
    for r in results[:3]:
        print(f"  score {r.score:.2f}, worst lift {r.lift * 100:.1f} cm, tilt {r.tilt_deg:.0f}°, "
              f"deepest {r.deepest * 1000:.1f} mm\n    {describe(r.knobs)}")
    best = results[0]
    with open("best_grasp.json", "w") as f:
        json.dump({n: float(v) for (n, _, _), v in zip(KNOBS, best.knobs)}, f, indent=2)
    if len(sys.argv) > 1:
        again = film(best.knobs, sys.argv[1])
        print(f"filmed {sys.argv[1]}: lift {again.lift * 100:.1f} cm")
