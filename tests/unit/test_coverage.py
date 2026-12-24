"""How much of a building counts as explored."""

from __future__ import annotations

import numpy as np
import pytest
from test_map_report import _house, _layout, _plan

from eval.coverage import explored
from sim.worldgen.scene import Solid
from station.mapping.layout import Cell


def test_a_complete_map_covers_everything_and_half_a_map_half() -> None:
    share, levels = explored(_house(), _layout((0.0, _plan())))
    assert share == pytest.approx(1.0, abs=0.02) and len(levels) == 1
    half = _plan()
    half[40:] = Cell.UNKNOWN
    assert explored(_house(), _layout((0.0, half)))[0] == pytest.approx(0.5, abs=0.05)


def test_storeys_out_of_reach_do_not_count() -> None:
    """The upper room has no way up, so nobody can be asked to explore it."""
    house = _house(2)
    house.solids.append(Solid("ceiling", "box", (3, 3, 2.7), (6, 6, 0.2), "concrete", (0, 0, 0)))  # type: ignore[arg-type]
    share, levels = explored(house, _layout((0.0, _plan())))
    assert share == pytest.approx(1.0, abs=0.02) and levels[1] == 0.0


def test_an_empty_map_covers_nothing() -> None:
    assert explored(_house(), _layout((0.0, np.zeros((80, 80), dtype=np.uint8))))[0] == 0.0
