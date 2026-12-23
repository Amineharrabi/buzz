"""The judge of the maps must notice shifted walls, missing storeys and invented ones."""

from __future__ import annotations

import math

import numpy as np
import pytest

from eval.goals import pick_goal
from eval.map_report import judge_map, levels_visited, to_world
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample
from sim.worldgen.scene import Scene, Solid
from station.mapping.layout import Cell, Layout

SIZE, CELL, HEIGHT = 6.0, 0.1, 2.8


def _house(levels: int = 1) -> Scene:
    """One square room per storey, walls 10 cm thick. The drone starts in the middle, looking along x."""
    solids = [Solid("wall", "box", centre, size, "wall", (0, 0, 0))  # type: ignore[arg-type]
              for n in range(levels) for z in [n * HEIGHT + 1.4]
              for centre, size in [((0.05, 3, z), (0.1, 6, 2.8)), ((5.95, 3, z), (0.1, 6, 2.8)), ((3, 0.05, z), (6, 0.1, 2.8)), ((3, 5.95, z), (6, 0.1, 2.8))]]
    return Scene(0, SIZE, SIZE, levels, HEIGHT, (3.0, 3.0, 1.0), 0.0, 0.3, 0.0, solids=solids, smoke=[])


def _plan(shift: float = 0.0) -> np.ndarray:
    """The floor plan of that room as the station would draw it, moved along x by an error."""
    cells = np.full((80, 80), Cell.UNKNOWN, dtype=np.uint8)
    first, last, moved = 10, 69, round(shift / CELL)
    cells[first + moved:last + 1 + moved, first:last + 1] = Cell.WALL
    cells[first + 1 + moved:last + moved, first + 1:last] = Cell.FREE
    return cells


def _layout(*floors: tuple[float, np.ndarray]) -> Layout:
    layout = Layout(CELL, (-4.0, -4.0), (80, 80))
    layout.update(list(floors))
    return layout


def test_a_perfect_map_passes() -> None:
    report = judge_map(_house(2), _layout((0.0, _plan()), (2.8, _plan())), {0, 1})
    assert report.problems == [] and report.walls_right == 1.0 and report.walls_found == 1.0
    assert [s.level for s in report.storeys] == [0, 1]


def test_shifted_walls_are_wrong() -> None:
    """Nothing is fitted before comparing. The two walls along the shift still lie on the true ones."""
    report = judge_map(_house(), _layout((0.0, _plan(shift=0.4))), {0})
    assert report.walls_right == pytest.approx(0.5, abs=0.05)
    assert any("within 15 cm" in p for p in report.problems)


def test_storeys_must_be_neither_missing_nor_invented() -> None:
    house = _house(2)
    assert judge_map(house, _layout((0.0, _plan())), {0, 1}).problems == ["storeys missing: [1]"]
    assert any("wrong storeys" in p for p in judge_map(house, _layout((0.0, _plan()), (1.4, _plan())), {0}).problems)
    assert any("wrong storeys" in p for p in judge_map(house, _layout((0.0, _plan()), (5.6, _plan())), {0}).problems)


def test_an_empty_map_does_not_pass() -> None:
    assert judge_map(_house(), _layout((0.0, np.full((80, 80), Cell.FREE, dtype=np.uint8))), {0}).problems


def test_a_storey_counts_once_the_drone_has_flown_there() -> None:
    path = np.zeros((300, 3))
    path[:, 2] = np.repeat([1.0, 2.9, 3.9], 100)  # on the first storey it is only at flying height in the last part
    assert levels_visited(_house(2), path) == {0, 1}
    assert levels_visited(_house(2), path[:200]) == {0}


def test_the_drones_frame_starts_at_the_dock() -> None:
    house = _house()
    turned = Scene(0, SIZE, SIZE, 1, HEIGHT, (3.0, 1.0, 1.0), math.pi / 2, 0.3, 0.0, solids=house.solids, smoke=[])
    assert to_world(turned, np.array([[2.0, 0.5]])) == pytest.approx(np.array([[2.5, 3.0]]))


def test_goals_upstairs_are_upstairs() -> None:
    scene = make_world(sample(4)).scene
    goal = pick_goal(scene, 4, level=1)
    assert scene.level_height + 0.5 < goal[2] < 2 * scene.level_height
    assert 0 < goal[0] < scene.width and 0 < goal[1] < scene.depth
