"""Where can the drone fly? Fills a voxel grid with the solids, then floods it from the start pose."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim.worldgen.scene import Scene, Solid, rotation

VOXEL = 0.1
# Half the diagonal of a 10 cm wide drone is 7.1 cm. The rest is a flying margin.
CLEARANCE = 0.10
OUTSIDE = 2.0     # metres of space kept around the building
FLY_LOW, FLY_HIGH = 0.3, 1.8  # heights above a floor that count as "over this floor"


@dataclass(frozen=True)
class Reach:
    share: float                  # of all floor the drone could physically hover over
    per_level: tuple[float, ...]
    columns: list[np.ndarray]     # per level: True where the drone can get to, indexed [x, y]


def distance_to(solid: Solid, points: np.ndarray) -> np.ndarray:
    """Distance from points (n, 3) to the surface of a solid, 0 inside."""
    local = np.abs((points - np.array(solid.centre)) @ np.array(rotation(solid.rpy)))
    if solid.shape == "cylinder":
        radial = np.hypot(local[:, 0], local[:, 1]) - solid.size[0] / 2
        return np.hypot(np.maximum(radial, 0), np.maximum(local[:, 2] - solid.size[2] / 2, 0))
    return np.linalg.norm(np.maximum(local - np.array(solid.size) / 2, 0), axis=1)


def half_extent(solid: Solid) -> np.ndarray:
    """Half the size of the axis-aligned box around a solid."""
    return np.abs(np.array(rotation(solid.rpy))) @ (np.array(solid.size) / 2)


class Grid:
    """Voxel centres sit at origin + (index + 0.5) * VOXEL."""

    def __init__(self, scene: Scene) -> None:
        self.origin = np.array([-OUTSIDE, -OUTSIDE, 0.0])
        size = np.array([scene.width + 2 * OUTSIDE, scene.depth + 2 * OUTSIDE, scene.levels * scene.level_height])
        self.shape = tuple(int(n) for n in np.ceil(size / VOXEL - 1e-6))
        self.blocked = np.zeros(self.shape, dtype=bool)
        self.blocked[:, :, 0] = True  # touching the ground

    def index(self, point: tuple[float, float, float]) -> tuple[int, int, int]:
        i = np.floor((np.array(point) - self.origin) / VOXEL).astype(int)
        return int(i[0]), int(i[1]), int(i[2])

    def fill(self, solid: Solid, clearance: float) -> None:
        reach = half_extent(solid) + clearance
        lo = np.clip(np.floor((np.array(solid.centre) - reach - self.origin) / VOXEL).astype(int), 0, self.shape)
        hi = np.clip(np.ceil((np.array(solid.centre) + reach - self.origin) / VOXEL).astype(int) + 1, 0, self.shape)
        if np.any(hi <= lo):
            return
        axes = [self.origin[k] + (np.arange(lo[k], hi[k]) + 0.5) * VOXEL for k in range(3)]
        points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
        near = distance_to(solid, points) < clearance
        self.blocked[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]] |= near.reshape(tuple(hi - lo))


def flood(free: np.ndarray, start: tuple[int, int, int]) -> np.ndarray:
    """All free voxels connected to the start through shared faces."""
    padded = np.pad(free, 1)
    reached = np.zeros(padded.size, dtype=bool)
    flat = padded.ravel()
    _, ny, nz = padded.shape
    first = ((start[0] + 1) * ny + start[1] + 1) * nz + start[2] + 1
    if not flat[first]:
        return np.zeros_like(free)
    steps = np.array([1, -1, nz, -nz, ny * nz, -ny * nz])
    reached[first] = True
    frontier = np.array([first])
    while frontier.size:
        candidates = np.unique((frontier[:, None] + steps).ravel())
        frontier = candidates[flat[candidates] & ~reached[candidates]]
        reached[frontier] = True
    return reached.reshape(padded.shape)[1:-1, 1:-1, 1:-1]


def reach(scene: Scene) -> Reach:
    """Flood from the start pose. The drone may only enter by the front, not fly around outside."""
    grid = Grid(scene)
    for solid in scene.solids:
        grid.fill(solid, CLEARANCE)
    free = ~grid.blocked
    margin = round(OUTSIDE / VOXEL)
    inside = np.zeros(grid.shape[:2], dtype=bool)
    inside[margin:-margin, margin:-margin] = True
    porch = np.zeros_like(inside)
    door = grid.index(scene.start)[0]
    porch[max(0, door - 8):door + 9, :margin] = True
    allowed = np.repeat((inside | porch)[:, :, None], grid.shape[2], axis=2)
    allowed[:, :margin, math.floor(2.0 / VOXEL):] = False  # no climbing outside the front wall
    reached = flood(free & allowed, grid.index(scene.start))
    columns, shares, total, got = [], [], 0, 0
    for level in range(scene.levels):
        z0 = level * scene.level_height
        band = slice(math.floor((z0 + FLY_LOW) / VOXEL), math.floor((z0 + FLY_HIGH) / VOXEL))
        can_hover = free[:, :, band].any(axis=2) & inside
        here = reached[:, :, band].any(axis=2) & inside
        columns.append(here[margin:-margin, margin:-margin])
        shares.append(round(float(here.sum() / max(1, can_hover.sum())), 4))
        total, got = total + int(can_hover.sum()), got + int(here.sum())
    return Reach(round(got / max(1, total), 4), tuple(shares), columns)
