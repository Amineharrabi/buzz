"""The drawn drone has to be the one that is specified."""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np
import pytest

from sim.airframes.spec import load
from sim.pictures import design
from sim.worldgen.scene import rotation

FRAMES = Path(__file__).parents[2] / "config" / "airframes"


@pytest.mark.parametrize("name", ["buzz_100", "buzz_150"])
def test_the_drawing_fits_the_specified_size(name: str) -> None:
    """Everything but the antenna, which bends."""
    frame = load(FRAMES / f"{name}.toml")
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for text in design(frame).text:
        pose = [float(v) for v in re.search(r"<pose>(.*?)</pose>", text)[1].split()]  # type: ignore[index]
        if box := re.search(r"<box><size>(.*?)</size>", text):
            half = np.array([float(v) for v in box[1].split()]) / 2
        else:
            radius, length = (float(re.search(rf"<{k}>(.*?)</{k}>", text)[1]) for k in ("radius", "length"))  # type: ignore[index]
            half = np.array([radius, radius, length / 2])
            if radius < 0.0005:
                continue
        reach = np.abs(np.array(rotation(tuple(pose[3:])))) @ half  # type: ignore[arg-type]
        low, high = np.minimum(low, pose[:3] - reach), np.maximum(high, pose[:3] + reach)
    g = frame.geometry
    assert (high - low)[:2] == pytest.approx([g.outer_width_m] * 2, abs=0.0015)
    assert max(high[:2].max(), -low[:2].min()) <= g.outer_width_m / 2 + 0.0008
    assert high[2] - low[2] <= g.body_height_m
