"""A grasp found by `examples/search_grasp.py` lifts the mug with the real arm."""

import numpy as np

from morpheus import scene
from morpheus.grasp_search import KNOBS, episode

# Found by the single-world search on 2026-12-12. Fragile: rounding these to
# three digits already makes it fail, which is why the search now dreams over
# several mug positions.
FOUND = {
    "yaw_deg": 52.551128047505536,
    "pitch_deg": 18.44673075996428,
    "roll_deg": -33.63583822772112,
    "height": 0.007189768032933128,
    "forward": -0.004520831376253507,
    "toward_palm": -0.005103249903036552,
    "back_along_fingers": 0.05694715181514181,
    "back_from_palm": 0.07922085586467997,
    "thumb_first": 0.4111768055845986,
    "current_limit": 627.6739028495714,
}


def test_found_grasp_lifts_the_mug():
    knobs = np.array([FOUND[name] for name, _, _ in KNOBS])
    result = episode(scene.build(), knobs)
    assert result.lift > 0.10
    assert result.tilt_deg < 25
    assert result.deepest < 0.003
