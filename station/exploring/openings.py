"""Which parts of the map lie behind an opening: a door, a hole in a wall, or a gap between two rooms.

An opening is a place with a wall close by on both sides, that gets wider in front of it and behind it. A corridor does not. If all such
places are taken out of the free space at the height of the drone, what is left falls apart into rooms.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt, label

from station.mapping.mapper import FREE, SOLID


@dataclass(frozen=True)
class OpeningConfig:
    widest_m: float = 1.6      # from wall to wall. Doors have 0.8 to 1.2 m, and a map of 10 cm cells may add some
    passed_m: float = 0.7      # so far in front of it and behind it, it has to be wider: walls are up to 0.4 m thick (assumed)
    wider_m: float = 0.3       # by at least this much
    drone_m: float = 0.1       # this much above and below the drone has to be free
    wall_m: tuple[float, float] = (0.5, 0.9)  # a wall also stands so far above the drone. Tables and rubble do not
    ways: int = 8              # directions that are tried, over half a turn
    least_room_m2: float = 1.0  # smaller pieces are corners between an opening and the wall beside it
    beside_m: float = 0.5      # in an opening itself, or beside a false echo, the drone counts to the nearest room so far away


def rooms_at(state: np.ndarray, height: int, r: float, config: OpeningConfig | None = None) -> np.ndarray:
    """For every column of the map the number of the room it belongs to, at this height (a cell). 0 in openings and where nothing is known to be free."""
    c = config or OpeningConfig()
    near = max(1, round(c.drone_m / r))
    level = state[:, :, max(0, height - near):height + near + 1]
    solid = np.any(level == SOLID, axis=2)
    above = state[:, :, height + round(c.wall_m[0] / r):height + round(c.wall_m[1] / r) + 1]
    walls = solid & np.any(above == SOLID, axis=2)
    free = np.any(level == FREE, axis=2) & ~solid
    rooms = np.asarray(label(free & ~_openings(walls, r, c))[0])
    large = np.bincount(rooms.ravel()) * r * r >= c.least_room_m2
    return np.where(large[rooms], rooms, 0)


def room_of(rooms: np.ndarray, column: tuple[int, int], r: float, config: OpeningConfig | None = None) -> int:
    """The room this column belongs to, or the nearest one if it is close enough. 0 if there is none."""
    c = config or OpeningConfig()
    away, nearest = distance_transform_edt(rooms == 0, return_indices=True)
    x, y = column
    return int(rooms[nearest[0, x, y], nearest[1, x, y]]) if away[x, y] * r <= c.beside_m else 0


def _openings(walls: np.ndarray, r: float, c: OpeningConfig) -> np.ndarray:
    found, passed = np.zeros_like(walls), c.passed_m / r
    for k in range(c.ways):
        angle = k * math.pi / c.ways
        x, y = math.cos(angle), math.sin(angle)
        wide = _width(walls, x, y, round(c.widest_m / r))
        around = [_moved(wide, round(side * passed * -y), round(side * passed * x), np.inf) for side in (-1, 1)]
        found |= np.isfinite(wide) & (np.minimum(*around) >= wide + c.wider_m / r)
    return found & ~walls


def _width(walls: np.ndarray, x: float, y: float, most: int) -> np.ndarray:
    """Cells from wall to wall across every place, in one direction. Infinite if there is none on one of the sides, or if they are too far apart."""
    sides = []
    for sign in (-1, 1):
        far = np.full(walls.shape, np.inf)
        for k in range(most, 0, -1):
            far[_moved(walls, round(sign * k * x), round(sign * k * y), False)] = k
        sides.append(far)
    wide = sides[0] + sides[1] - 1
    return np.where(wide <= most, wide, np.inf)


def _moved(cells: np.ndarray, dx: int, dy: int, outside: float) -> np.ndarray:
    """What every cell finds at this offset."""
    out = np.full_like(cells, outside)
    nx, ny = cells.shape
    here = slice(max(0, -dx), min(nx, nx - dx)), slice(max(0, -dy), min(ny, ny - dy))
    there = slice(max(0, dx), min(nx, nx + dx)), slice(max(0, dy), min(ny, ny + dy))
    out[here] = cells[there]
    return out
