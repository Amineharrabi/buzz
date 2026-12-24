"""Rubble that comes down behind the drone: finds a narrow place on its way back that can be blocked without trapping it."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim.worldgen.scene import Scene
from sim.worldgen.voxels import VOXEL, Grid, distance_to, flood, half_extent

SIZE = np.array([1.1, 1.1, 2.4])
ROOM = 0.25          # the other way must be this wide around the drone's centre, more than it needs
NARROW = 0.75        # something solid within this distance to the left and to the right, as in a doorway
APART = 1.5          # from the drone and from its start


@dataclass(frozen=True)
class Rubble:
    centre: np.ndarray
    size: np.ndarray


class RubbleFinder:
    def __init__(self, scene: Scene) -> None:
        self.scene = scene
        self.grid = Grid(scene)
        for solid in scene.solids:
            self.grid.fill(solid, ROOM)
        self.tried: list[np.ndarray] = []
        self.wide: set[tuple[float, ...]] = set()  # places on the trail that are not narrow

    def find(self, trail: list[np.ndarray], start: np.ndarray) -> Rubble | None:
        """The newest suitable place on the trail, whose last point is where the drone is now. Places it refused once are not tried again."""
        here = trail[-1]
        for before, at, after in zip(trail[-3::-1], trail[-2::-1], trail[::-1], strict=False):
            if np.linalg.norm(at - here) < APART or np.linalg.norm(at - start) < APART or any(np.linalg.norm(at - t) < 0.4 for t in self.tried):
                continue
            if tuple(at) in self.wide:
                continue
            if not self._narrow(at, after - before):
                self.wide.add(tuple(at))
                continue
            floor = math.floor(at[2] / self.scene.level_height) * self.scene.level_height
            rubble = Rubble(np.array([at[0], at[1], floor + 0.05 + SIZE[2] / 2]), SIZE)
            if self._another_way(rubble, here, start):
                return rubble
            self.tried.append(at)
        return None

    def _narrow(self, at: np.ndarray, way: np.ndarray) -> bool:
        """Something solid on both sides of the way through here. A wall on one side only would be easy to avoid."""
        level = float(np.hypot(way[0], way[1]))
        if level < 1e-3:
            return False
        side = np.array([-way[1], way[0], 0.0]) / level
        near = [s for s in self.scene.solids if np.all(np.abs(at - np.array(s.centre)) <= half_extent(s) + 1.0)]
        reach = np.arange(0.05, NARROW, 0.05)[:, None]
        return all(any(np.any(distance_to(s, at + sign * reach * side) == 0.0) for s in near) for sign in (1, -1))

    def _another_way(self, rubble: Rubble, here: np.ndarray, start: np.ndarray) -> bool:
        free = ~self.grid.blocked
        reach = rubble.size / 2 + ROOM
        low = np.maximum(np.floor((rubble.centre - reach - self.grid.origin) / VOXEL).astype(int), 0)
        high = np.ceil((rubble.centre + reach - self.grid.origin) / VOXEL).astype(int)
        free[low[0]:high[0], low[1]:high[1], low[2]:high[2]] = False
        a, b = self._free_near(free, here), self._free_near(free, start + np.array([0.0, 0.0, 1.0]))
        return a is not None and b is not None and bool(flood(free, a)[b])

    def _free_near(self, free: np.ndarray, at: np.ndarray) -> tuple[int, int, int] | None:
        middle = np.array(self.grid.index((float(at[0]), float(at[1]), float(at[2]))))
        low, high = np.maximum(middle - 3, 0), middle + 4
        cells = np.argwhere(free[low[0]:high[0], low[1]:high[1], low[2]:high[2]]) + low
        if not len(cells):
            return None
        x, y, z = cells[np.argmin(np.linalg.norm(cells - middle, axis=1))].tolist()
        return x, y, z
