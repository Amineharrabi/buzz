"""Pick test goals inside a generated building, and convert between the building and the drone's own frame."""

from __future__ import annotations

import math
import random

import numpy as np

from sim.worldgen.scene import Scene
from sim.worldgen.voxels import OUTSIDE, VOXEL, Grid

ROOM_TO_FLY = 0.25       # clearance a goal and the way to it must have at least
GOAL_CLEARANCE = 0.40
NEAREST_M, FURTHEST_M = 4.0, 9.0
UPSTAIRS_M = 16.0        # the furthest goal on an upper storey, measured along the shortest way


def _distances(free: np.ndarray, start: tuple[int, int, int]) -> np.ndarray:
    """Steps from the start through free voxels, -1 where there is no way."""
    steps = np.full(free.shape, -1, dtype=int)
    if not free[start]:
        return steps
    frontier = np.zeros_like(free)
    frontier[start] = True
    steps[start] = 0
    n = 0
    while frontier.any():
        n += 1
        grown = np.zeros_like(free)
        for axis in range(3):
            for shift in (1, -1):
                moved = np.roll(frontier, shift, axis)
                edge = [slice(None)] * 3
                edge[axis] = slice(0, 1) if shift == 1 else slice(-1, None)
                moved[tuple(edge)] = False
                grown |= moved
        frontier = grown & free & (steps < 0)
        steps[frontier] = n
    return steps


def pick_goal(scene: Scene, seed: int, height: float = 1.1, level: int = 0) -> tuple[float, float, float]:
    """A spot that a 10 cm drone can reach, some metres into the building."""
    way, spot = Grid(scene), Grid(scene)
    for solid in scene.solids:
        way.fill(solid, ROOM_TO_FLY)
        spot.fill(solid, GOAL_CLEARANCE)
    start = way.index((scene.start[0], scene.start[1], height))
    steps = _distances(~way.blocked, start)
    margin = round(OUTSIDE / VOXEL)
    layer, furthest = way.index((scene.start[0], scene.start[1], level * scene.level_height + height))[2], UPSTAIRS_M if level else FURTHEST_M
    good = (steps[:, :, layer] * VOXEL >= NEAREST_M) & (steps[:, :, layer] * VOXEL <= furthest) & ~spot.blocked[:, :, layer]
    good[:margin + 5] = good[-margin - 5:] = False
    good[:, :margin + 5] = good[:, -margin - 5:] = False
    cells = np.argwhere(good)
    if len(cells) == 0:
        raise ValueError(f"seed {scene.seed}: no goal on level {level} between {NEAREST_M} and {furthest} m")
    x, y = cells[random.Random(f"goal-{seed}").randrange(len(cells))]
    return tuple(float(v) for v in way.origin + (np.array([x, y, layer]) + 0.5) * VOXEL)  # type: ignore[return-value]


def to_drone_frame(scene: Scene, point: tuple[float, float, float]) -> tuple[float, float, float]:
    """The drone's frame starts on the ground below the start pose, with x along its nose."""
    dx, dy = point[0] - scene.start[0], point[1] - scene.start[1]
    c, s = math.cos(scene.start_yaw), math.sin(scene.start_yaw)
    return round(c * dx + s * dy, 3), round(-s * dx + c * dy, 3), round(point[2], 3)
