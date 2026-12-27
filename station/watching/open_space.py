"""Finds the places where a group can stand together: the middle of the largest circles of floor that nothing stands on.

Only floor that the drone has seen counts, and only inside the building. Pure logic: floor plans go in, places come out.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace

import numpy as np
from scipy.ndimage import distance_transform_edt, uniform_filter

from station.exploring.scout import ScoutConfig, building_mask
from station.mapping.layout import Cell, Layout, Storey
from station.mapping.mapper import SOLID, Mapper


@dataclass(frozen=True)
class OpenSpaceConfig:
    least_radius_m: float = 1.5   # room for about ten people (assumed)
    most: int = 3                 # per storey, so the map stays readable (assumed)
    apart_m: float = 4.0          # between two of them (assumed)
    worth_moving: float = 1.25    # a place on the operator's map only moves to one with so much more room (assumed)
    floor_layers: tuple[int, int] = (-2, 1)  # of the map, around the height of the storey's floor. Heights are a little uncertain, as in storeys.draw_storey
    patch: int = 5                # cells on a side. In the middle of a floor that was seen well, rays that only graze it leave single cells without one,
    patch_share: float = 0.5      # so a cell has floor if this share of the patch around it has. A gap wider than 30 cm stays a gap


@dataclass(frozen=True)
class OpenSpace:
    storey: int
    at: tuple[float, float]  # on the map
    radius_m: float          # nothing stands closer than this


def find(layout: Layout, ground: Mapping[int, np.ndarray] | None = None, before: Sequence[OpenSpace] = (), config: OpenSpaceConfig | None = None) -> list[OpenSpace]:
    """The open spaces of all storeys, on each of them the largest first.

    ground: per number of a storey, where there is floor inside the building, see good_ground. Without it every free cell counts.
    before: what was found the last time. It stays where it is unless there is much more room somewhere else.
    """
    out = []
    for storey in layout.storeys:
        ok = storey.cells == Cell.FREE
        if ground is not None:
            ok &= ground.get(storey.number, False)
        out += _on_one_storey(layout, storey.number, ok, [b for b in before if b.storey == storey.number], config or OpenSpaceConfig())
    return out


def _on_one_storey(layout: Layout, number: int, ok: np.ndarray, before: list[OpenSpace], c: OpenSpaceConfig) -> list[OpenSpace]:
    r = layout.resolution
    columns, rows = np.flatnonzero(ok.any(axis=1)), np.flatnonzero(ok.any(axis=0))
    if not columns.size:
        return []
    first = np.array([columns[0], rows[0]]) - 1  # with a rim, because beyond the known floor nothing is open
    part = np.pad(ok[columns[0]:columns[-1] + 1, rows[0]:rows[-1] + 1], 1)
    room = (distance_transform_edt(part) - 0.5) * r  # from the middle of a cell to the edge of the nearest one that is not open
    worth = np.where(room >= c.least_radius_m, room, 0.0)
    for place in before:
        cell = tuple(np.floor((np.array(place.at) - layout.origin) / r).astype(int) - first)
        if all(0 <= k < n for k, n in zip(cell, part.shape, strict=True)):
            worth[cell] *= c.worth_moving
    x, y = np.ogrid[:part.shape[0], :part.shape[1]]
    out: list[OpenSpace] = []
    while len(out) < c.most and worth.max() > 0:
        i, j = np.unravel_index(int(worth.argmax()), worth.shape)
        middle = (np.array([i, j]) + first + 0.5) * r + layout.origin
        out.append(OpenSpace(number, (round(float(middle[0]), 3), round(float(middle[1]), 3)), float(room[i, j])))
        worth[(x - i) ** 2 + (y - j) ** 2 < (c.apart_m / r) ** 2] = 0.0
    return out


def good_ground(mapper: Mapper, config: OpenSpaceConfig | None = None) -> dict[int, np.ndarray]:
    """Per storey, where its floor was really seen and is inside the building. On the floor plan free only means that nothing is in the way of a drone.

    Where the building is, the scout decides: everything between the ceilings seen so far. But where the scout only expects it to go on does not count.
    """
    c, r = config or OpenSpaceConfig(), mapper.config.resolution
    if not mapper.touched:
        return {}
    (x0, y0), (x1, y1) = mapper.touched
    window = (slice(x0, x1 + 1), slice(y0, y1 + 1))
    part = mapper.state[window]
    inside = building_mask(part, r, replace(ScoutConfig(), building_margin_m=0.0))
    if inside is None:
        return {}
    out = {}
    for storey in mapper.layout.storeys:
        layer, ground = _layer(storey, mapper), np.zeros(mapper.shape[:2], dtype=bool)
        seen = np.any(part[:, :, max(0, layer + c.floor_layers[0]):layer + c.floor_layers[1] + 1] == SOLID, axis=2)
        ground[window] = inside & (uniform_filter(seen.astype(np.float32), c.patch, mode="constant") >= c.patch_share)
        out[storey.number] = ground
    return out


def _layer(storey: Storey, mapper: Mapper) -> int:
    """The layer of the voxel map that holds this floor: the opposite of what Mapper.refresh does."""
    return round(storey.floor_z / mapper.config.resolution - 0.5) - int(mapper.first[2])
