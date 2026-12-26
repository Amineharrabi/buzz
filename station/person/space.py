"""What the station's map can say about the operator's surroundings: which space the drone has seen, and what lies between the two radios.

A range through walls is too long by an amount nobody knows. From the ranges alone that is hard to tell from an operator who
is further away. But the drone has mapped the building, so the station can look whether there are walls on the line.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from station.mapping.mapper import SOLID, UNKNOWN, Mapper


@dataclass(frozen=True)
class SightConfig:
    step_m: float = 0.05             # between the places on the line that are looked up. Half a cell of the map
    body_m: float = 0.5              # around the dock. What the drone sees there is the operator
    drone_m: float = 0.2             # around the drone
    wall_m: float = 0.3              # solid cells closer together than this are the two faces of one wall, or its unseen inside
    slanting_m: float = 0.5          # a longer way through one wall weakens the radio as much as two walls
    slanting: float = 0.25           # share of single walls that are crossed so slanted all the same (estimate)
    least_aside_m: float = 0.15      # look past both sides of the line as well, by the uncertainty of the operator's place, but at least so far
    most_aside_m: float = 1.0
    wall_every_m: float = 4.5        # in space that nobody has seen (rooms of usual size, guess)
    wrong: float = 0.1               # how often the map is wrong about it: doors that have moved, false echoes, thin walls (guess)


class SeenSpace:
    """The cells of the map, each unseen, free or solid."""

    def __init__(self, cells: np.ndarray, first: np.ndarray, cell_m: float) -> None:
        self.cells, self.first, self.cell_m = cells, first, cell_m

    @classmethod
    def of(cls, mapper: Mapper) -> SeenSpace:
        return cls(mapper.state, mapper.first, mapper.config.resolution)

    def at(self, places: np.ndarray) -> np.ndarray:
        """The cells at these places, (..., 3). Outside of the map everything is unseen."""
        index = np.floor(places / self.cell_m).astype(int) - self.first
        inside = np.all((index >= 0) & (index < self.cells.shape), axis=-1)
        x, y, z = np.moveaxis(np.where(inside[..., None], index, 0), -1, 0)
        return np.where(inside, self.cells[x, y, z], UNKNOWN)


def walls_at_random(way_m: float, every_m: float) -> np.ndarray:
    """How likely no wall, one, or more are on a way of this length through unseen space."""
    expected = way_m / every_m
    none = math.exp(-expected)
    return np.array([none, expected * none, max(1 - none - expected * none, 0.0)])


def walls_between(space: SeenSpace, operator: np.ndarray, sigma_m: float, drone: np.ndarray, config: SightConfig | None = None) -> np.ndarray:
    """How likely nothing, one wall, or more are between the operator, whose place is only known so well, and the drone."""
    c, way = config or SightConfig(), drone - operator
    far, level = float(np.linalg.norm(way)), math.hypot(way[0], way[1])
    blind = walls_at_random(far, c.wall_every_m)
    along = np.arange(c.body_m, far - c.drone_m, c.step_m)
    if not len(along) or level < 1e-6:
        return (1 - c.wrong) * np.array([1.0, 0.0, 0.0]) + c.wrong * blind
    aside = np.array([-way[1], way[0], 0.0]) / level * min(max(sigma_m, c.least_aside_m), c.most_aside_m)
    likely = np.zeros(3)
    for side, weight in ((-1.0, 0.25), (0.0, 0.5), (1.0, 0.25)):
        start = operator + side * aside
        likely += weight * _on_one_line(space.at(start + (along / far)[:, None] * (drone - start)), c)
    return (1 - c.wrong) * likely + c.wrong * blind


def _on_one_line(cells: np.ndarray, c: SightConfig) -> np.ndarray:
    solid, unseen, near = np.flatnonzero(cells == SOLID), cells == UNKNOWN, round(c.wall_m / c.step_m)
    walls = 0.0
    if len(solid):
        runs = np.split(solid, np.flatnonzero(np.diff(solid) > near) + 1)
        walls = float(sum(2 if (run[-1] - run[0]) * c.step_m > c.slanting_m else 1 for run in runs))
        for run in runs:
            unseen[max(0, run[0] - near):run[-1] + near] = False  # the inside of a wall, which nobody can see
    none, one, more = walls_at_random(float(np.count_nonzero(unseen)) * c.step_m, c.wall_every_m)
    if walls == 0:
        return np.array([none, one, more])
    if walls == 1:
        return np.array([0.0, none * (1 - c.slanting), 1 - none * (1 - c.slanting)])
    return np.array([0.0, 0.0, 1.0])
