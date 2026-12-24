"""Rubble must block the way the drone came, and must leave it another way home."""

from __future__ import annotations

import numpy as np
import pytest

from sim.worldgen.rubble import RubbleFinder
from sim.worldgen.scene import Scene, Solid
from sim.worldgen.voxels import distance_to

START = np.array([1.0, 3.0, 0.0])
TRAIL = [np.array([x, 1.5, 1.0]) for x in np.arange(1.0, 9.0, 0.1)]


def _house(second_door: bool) -> Scene:
    """Two rooms of 5 x 6 m side by side, joined by a door 0.8 m wide at y = 1.5, and perhaps another one at y = 4.5."""
    def wall(x: float, y0: float, y1: float) -> Solid:
        return Solid("wall", "box", (x, (y0 + y1) / 2, 1.4), (0.1, y1 - y0, 2.8), "wall", (0, 0, 0))  # type: ignore[arg-type]

    middle = [wall(5, 0, 1.1), wall(5, 1.9, 4.1), wall(5, 4.9, 6)] if second_door else [wall(5, 0, 1.1), wall(5, 1.9, 6)]
    sides = [wall(0.05, 0, 6), wall(9.95, 0, 6),
             *(Solid("wall", "box", (5, y, 1.4), (10, 0.1, 2.8), "wall", (0, 0, 0)) for y in (0.05, 5.95)),  # type: ignore[arg-type]
             Solid("ceiling", "box", (5, 3, 2.7), (10, 6, 0.2), "concrete", (0, 0, 0))]  # type: ignore[arg-type]
    return Scene(0, 10.0, 6.0, 1, 2.8, (1.0, 3.0, 0.0), 0.0, 0.3, 0.0, solids=[*middle, *sides], smoke=[])


def test_blocks_the_door_it_came_through() -> None:
    rubble = RubbleFinder(_house(second_door=True)).find(TRAIL, START)
    assert rubble is not None
    assert abs(rubble.centre[0] - 5) < 0.7 and rubble.centre[1] == pytest.approx(1.5)
    pile = Solid("furniture", "box", tuple(rubble.centre), tuple(rubble.size), "wood", (0, 0, 0))  # type: ignore[arg-type]
    gaps = np.array([[rubble.centre[0], y, z] for y in np.arange(1.15, 1.9, 0.05) for z in np.arange(0.2, 2.4, 0.1)])
    assert distance_to(pile, gaps).max() < 0.1  # the drone, 10 cm wide, does not fit past it


def test_never_traps_the_drone() -> None:
    assert RubbleFinder(_house(second_door=False)).find(TRAIL, START) is None


def test_does_not_fall_on_the_drone() -> None:
    assert RubbleFinder(_house(second_door=True)).find([p for p in TRAIL if p[0] < 5.8], START) is None


def test_a_wall_on_one_side_is_not_a_narrow_place() -> None:
    along_the_wall = [np.array([x, 0.35, 1.0]) for x in np.arange(1.0, 4.5, 0.1)]
    assert RubbleFinder(_house(second_door=True)).find(along_the_wall, START) is None
