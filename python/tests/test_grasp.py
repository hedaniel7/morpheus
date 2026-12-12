"""A grasp found by `examples/search_grasp.py` lifts the mug with the real arm,
also when the mug is 1 cm away from where the arm expects it."""

import numpy as np
import pytest

from morpheus import scene
from morpheus.grasp_search import KNOBS, MUG_ERRORS, episode

# Found by the search over five dreamed mug positions on 2026-12-12.
FOUND = {
    "yaw_deg": 30.42242691022049,
    "pitch_deg": 9.201637963289084,
    "roll_deg": -29.487028486491084,
    "height": 0.00892281443398504,
    "forward": -3.329871247734206e-05,
    "toward_palm": -0.019537389245516297,
    "back_along_fingers": 0.02703367359587512,
    "back_from_palm": 0.031103607078211967,
    "thumb_first": 0.37253746003483706,
    "current_limit": 812.8535271378153,
}


@pytest.mark.parametrize("mug_error", MUG_ERRORS)
def test_found_grasp_lifts_the_mug(mug_error):
    knobs = np.array([FOUND[name] for name, _, _ in KNOBS])
    result = episode(scene.build(), knobs, mug_error=mug_error)
    assert result.lift > 0.10
    assert result.tilt_deg < 25
    assert result.deepest < 0.003
