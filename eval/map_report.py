"""Compares the station's floor plans with the true building."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np

from sim.worldgen.scene import Scene, Solid
from sim.worldgen.voxels import distance_to, half_extent
from station.mapping.layout import Cell, Layout, Storey

WALL_TOLERANCE_M = 0.15
WALL_KINDS = ("wall", "door", "glass", "mirror", "street")  # upright surfaces that belong on a floor plan
LOOK_AT_M = (0.5, 0.8, 1.1, 1.4, 1.7)                       # heights above the floor where walls are compared
BAND_M = (0.3, 1.9)
LEAST_CELLS = 25                                              # fewer wall cells than this say nothing


@dataclass(frozen=True)
class StoreyReport:
    level: int                  # true level, or -1 if there is no floor at this height
    floor_error_m: float
    wall_cells: int
    walls_right: float          # share of drawn wall cells within 15 cm of a true one
    walls_found: float          # share of the true walls next to seen space that are drawn
    free_m2: float


@dataclass(frozen=True)
class MapReport:
    storeys: list[StoreyReport]
    walls_right: float
    walls_found: float
    problems: list[str] = field(default_factory=list)

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def to_world(scene: Scene, points: np.ndarray) -> np.ndarray:
    """From the drone's frame, which starts on the ground at the start pose, to the building's. Points are (n, 2)."""
    c, s = math.cos(scene.start_yaw), math.sin(scene.start_yaw)
    return np.stack([scene.start[0] + c * points[:, 0] - s * points[:, 1], scene.start[1] + s * points[:, 0] + c * points[:, 1]], axis=-1)


def _centres(layout: Layout, cells: np.ndarray) -> np.ndarray:
    return np.array(layout.origin) + (cells + 0.5) * layout.resolution


def _upright(scene: Scene, floor: float) -> list[Solid]:
    """Solids that cover at least half of the height walls are looked for in."""
    out = []
    for solid in scene.solids:
        if solid.kind not in WALL_KINDS:
            continue
        reach = float(half_extent(solid)[2])
        overlap = min(solid.centre[2] + reach, floor + BAND_M[1]) - max(solid.centre[2] - reach, floor + BAND_M[0])
        if overlap > 0:
            out.append(solid)
    return out


def _wall_distance(solids: list[Solid], xy: np.ndarray, floor: float) -> np.ndarray:
    """Per point on the plan, the distance to the nearest true upright surface at any of the heights looked at."""
    best = np.full(len(xy), np.inf)
    for solid in solids:
        reach = half_extent(solid)[:2] + 1.0
        near = np.flatnonzero(np.all(np.abs(xy - np.array(solid.centre[:2])) <= reach, axis=1))
        if not near.size:
            continue
        for height in LOOK_AT_M:
            points = np.column_stack([xy[near], np.full(near.size, floor + height)])
            best[near] = np.minimum(best[near], distance_to(solid, points))
    return best


def _true_wall_cells(solids: list[Solid], xy: np.ndarray, floor: float) -> np.ndarray:
    """Points on the plan that are inside something solid at three or more of the five heights."""
    count = np.zeros(len(xy), dtype=int)
    for height in LOOK_AT_M:
        inside = np.zeros(len(xy), dtype=bool)
        for solid in solids:
            near = np.flatnonzero(np.all(np.abs(xy - np.array(solid.centre[:2])) <= half_extent(solid)[:2] + 0.1, axis=1))
            if near.size:
                points = np.column_stack([xy[near], np.full(near.size, floor + height)])
                inside[near] |= distance_to(solid, points) <= 0.03
        count += inside
    return count >= 3


def _near(mask: np.ndarray, cells: int) -> np.ndarray:
    """Grow a mask by a number of cells in every direction."""
    out = mask.copy()
    for _ in range(cells):
        grown = out.copy()
        grown[1:] |= out[:-1]
        grown[:-1] |= out[1:]
        grown[:, 1:] |= out[:, :-1]
        grown[:, :-1] |= out[:, 1:]
        out = grown
    return out


def judge_storey(scene: Scene, layout: Layout, storey: Storey) -> StoreyReport:
    level = round(storey.floor_z / scene.level_height)
    floor = level * scene.level_height
    exists = 0 <= level < scene.levels and abs(storey.floor_z - floor) < 0.6
    if not exists:
        return StoreyReport(-1, round(storey.floor_z - floor, 2), 0, 0.0, 0.0, 0.0)
    solids = [s for s in _upright(scene, floor) if s.material != "glass"]  # a missed pane is judged by what lies behind it
    drawn = storey.cells == Cell.WALL
    distance = _wall_distance(_upright(scene, floor), to_world(scene, _centres(layout, np.argwhere(drawn))), floor)
    seen = _near(np.isin(storey.cells, (Cell.FREE, Cell.HOLE)), 2)
    candidates = np.argwhere(seen)
    truly = candidates[_true_wall_cells(solids, to_world(scene, _centres(layout, candidates)), floor)]
    found = _near(drawn, 2)[truly[:, 0], truly[:, 1]] if len(truly) else np.zeros(0, dtype=bool)
    return StoreyReport(level, round(storey.floor_z - floor, 2), int(drawn.sum()),
                        round(float(np.mean(distance <= WALL_TOLERANCE_M)), 4) if drawn.any() else 0.0,
                        round(float(np.mean(found)), 4) if found.size else 0.0,
                        round(float(np.count_nonzero(storey.cells == Cell.FREE)) * layout.resolution**2, 1))


def levels_visited(scene: Scene, positions: np.ndarray) -> set[int]:
    """Storeys on which the drone was at flying height for a while. Positions are in the building's frame."""
    level = np.floor(positions[:, 2] / scene.level_height).astype(int)
    above = positions[:, 2] - level * scene.level_height
    return {int(n) for n in np.unique(level) if np.count_nonzero((level == n) & (above > 0.4)) > 50}


def judge_map(scene: Scene, layout: Layout, levels_visited: set[int], least_right: float = 0.9) -> MapReport:
    """Every storey the drone was on must be there, no storey may be invented, and the walls must be in the right place."""
    storeys = [judge_storey(scene, layout, s) for s in layout.storeys]
    total = sum(s.wall_cells for s in storeys)
    right = sum(s.walls_right * s.wall_cells for s in storeys) / total if total else 0.0
    found = sum(s.walls_found * s.wall_cells for s in storeys) / total if total else 0.0
    problems = []
    levels = [s.level for s in storeys]
    if missing := sorted(levels_visited - set(levels)):
        problems.append(f"storeys missing: {missing}")
    if -1 in levels or len(set(levels)) != len(levels):
        problems.append(f"wrong storeys: floors at {[s.floor_z for s in layout.storeys]} m")
    if total < LEAST_CELLS:
        problems.append(f"only {total} wall cells")
    if right < least_right:
        problems.append(f"only {100 * right:.0f}% of the walls within {100 * WALL_TOLERANCE_M:.0f} cm")
    return MapReport(storeys, round(right, 4), round(found, 4), problems)
