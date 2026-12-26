"""Where a person can walk on the ground floor, and a smooth way from one place to another.

Everything between two heights is reduced to its outline seen from above. Distances to these outlines are exact. The grid is
only used to find a way, never to decide whether a person fits.
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass

import numpy as np

from sim.worldgen.scene import Rect, Solid, rotation
from sim.worldgen.voxels import flood

CELL = 0.05
FAR = 0.6             # metres. Beyond this it does not matter how far away the nearest thing is
SPACING = 0.1         # metres between the points of a way while it is smoothed
SIGNS = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], dtype=float)
EDGES = [(a, b) for a in range(8) for b in range(a + 1, 8) if np.abs(SIGNS[a] - SIGNS[b]).sum() == 2]


class NoWay(ValueError):
    """A person cannot walk there."""


def hull(points: np.ndarray) -> np.ndarray:
    """The convex outline around points (n, 2), counter-clockwise."""
    rows = sorted({(round(float(x), 6), round(float(y), 6)) for x, y in points})
    if len(rows) < 3:
        return np.array(rows)

    def half(ordered: Iterable[tuple[float, float]]) -> list[tuple[float, float]]:
        chain: list[tuple[float, float]] = []
        for p in ordered:
            while len(chain) > 1 and ((chain[-1][0] - chain[-2][0]) * (p[1] - chain[-2][1])
                                      - (chain[-1][1] - chain[-2][1]) * (p[0] - chain[-2][0])) <= 0:
                chain.pop()
            chain.append(p)
        return chain[:-1]

    return np.array(half(rows) + half(reversed(rows)))


def outline(solid: Solid, low: float, high: float) -> np.ndarray | None:
    """Seen from above, the part of a solid between two heights. Cylinders count as square rods, as in ray casting."""
    corners = np.array(solid.centre) + (SIGNS * np.array(solid.size) / 2) @ np.array(rotation(solid.rpy)).T
    z = corners[:, 2]
    points = [c[:2] for c in corners if low < c[2] < high]
    for a, b in EDGES:
        for level in (low, high):
            if (z[a] - level) * (z[b] - level) < 0:
                points.append((corners[a] + (corners[b] - corners[a]) * (level - z[a]) / (z[b] - z[a]))[:2])
    return hull(np.array(points)) if points else None


def gap(shape: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Distance from points (n, 2) to a convex outline, 0 inside."""
    along = np.roll(shape, -1, axis=0) - shape
    away = points[:, None, :] - shape[None]
    t = np.clip((away * along).sum(axis=2) / np.maximum((along**2).sum(axis=1), 1e-12), 0, 1)
    nearest = np.linalg.norm(away - t[..., None] * along, axis=2).min(axis=1)
    inside = np.all(along[:, 0] * away[..., 1] - along[:, 1] * away[..., 0] >= 0, axis=1) & (len(shape) > 2)
    return np.where(inside, 0.0, nearest)


class Obstacles:
    """Everything between two heights, seen from above."""

    def __init__(self, solids: Sequence[Solid], low: float, high: float) -> None:
        self.shapes = [shape for shape in (outline(s, low, high) for s in solids) if shape is not None]

    def room(self, points: np.ndarray, far: float = FAR) -> np.ndarray:
        """Distance from points (n, 2) to whatever is nearest, at most far."""
        out = np.full(len(points), far)
        for shape in self.shapes:
            close = np.flatnonzero(np.all((points > shape.min(axis=0) - far) & (points < shape.max(axis=0) + far), axis=1))
            if close.size:
                out[close] = np.minimum(out[close], gap(shape, points[close]))
        return out


@dataclass(frozen=True)
class Need:
    """How much room a person wants around the middle of the body, in metres."""

    least: float
    wanted: float


class Ground:
    """The ground as a grid. Each cell knows how far the nearest thing is."""

    def __init__(self, obstacles: Obstacles, area: Rect, need: Need) -> None:
        self.obstacles, self.area, self.need = obstacles, area, need
        nx, ny = math.ceil(area.width / CELL), math.ceil(area.depth / CELL)
        self.x, self.y = area.x0 + (np.arange(nx) + 0.5) * CELL, area.y0 + (np.arange(ny) + 0.5) * CELL
        self.room = np.full((nx, ny), FAR)
        for shape in obstacles.shapes:
            (i0, j0), (i1, j1) = (self._clip(shape.min(axis=0) - FAR), self._clip(shape.max(axis=0) + FAR + CELL))
            if i1 > i0 and j1 > j0:
                part = np.stack(np.meshgrid(self.x[i0:i1], self.y[j0:j1], indexing="ij"), axis=-1)
                near = gap(shape, part.reshape(-1, 2)).reshape(part.shape[:2])
                self.room[i0:i1, j0:j1] = np.minimum(self.room[i0:i1, j0:j1], near)
        self.uphill = np.stack(np.gradient(self.room, CELL), axis=-1)

    def _clip(self, place: np.ndarray) -> tuple[int, int]:
        i, j = np.floor((place - [self.area.x0, self.area.y0]) / CELL).astype(int)
        return int(np.clip(i, 0, len(self.x))), int(np.clip(j, 0, len(self.y)))

    def cell(self, place: Sequence[float]) -> tuple[int, int]:
        i, j = self._clip(np.asarray(place, dtype=float))
        return min(i, len(self.x) - 1), min(j, len(self.y) - 1)

    def inside(self, rect: Rect) -> np.ndarray:
        """Cells whose middle lies in a rectangle."""
        return ((self.x > rect.x0) & (self.x < rect.x1))[:, None] & ((self.y > rect.y0) & (self.y < rect.y1))[None, :]

    def reached(self, start: Sequence[float], allowed: np.ndarray) -> np.ndarray:
        """Every cell a person can walk to."""
        i, j = self.cell(start)
        return flood(((self.room >= self.need.least) & allowed)[:, :, None], (i, j, 0))[:, :, 0]

    def _sample(self, field: np.ndarray, points: np.ndarray) -> np.ndarray:
        at = np.clip((points - [self.x[0], self.y[0]]) / CELL, 0, [len(self.x) - 1.001, len(self.y) - 1.001])
        i, j = at.astype(int).T
        fx, fy = ((at - np.floor(at))[:, k].reshape(-1, *[1] * (field.ndim - 2)) for k in (0, 1))
        return (field[i, j] * (1 - fx) + field[i + 1, j] * fx) * (1 - fy) + (field[i, j + 1] * (1 - fx) + field[i + 1, j + 1] * fx) * fy

    def way(self, start: Sequence[float], end: Sequence[float], allowed: np.ndarray) -> np.ndarray:
        """A smooth way (n, 2) from start to end that keeps clear of everything. Raises NoWay."""
        rough = even(self._search(start, end, allowed), SPACING)
        for rounds in (300, 100, 30, 10, 0):
            smooth = self._straighten(rough, rounds)
            if self.obstacles.room(even(smooth, CELL)).min() >= self.need.least - 0.01:
                return smooth
        raise NoWay("the way is too narrow for a person")

    def _search(self, start: Sequence[float], end: Sequence[float], allowed: np.ndarray) -> np.ndarray:
        """A* over the cells. Close to walls a step costs more, so the way keeps to the middle of doors and rooms."""
        width = self.room.shape[1]
        open_ = ((self.room >= self.need.least) & allowed).copy()
        open_[[0, -1], :] = open_[:, [0, -1]] = False
        cost = (1 + 3 * np.clip((self.need.wanted - self.room) / (self.need.wanted - self.need.least), 0, 1)).ravel().tolist()
        free = open_.ravel().tolist()
        (si, sj), (ei, ej) = self.cell(start), self.cell(end)
        first, last = si * width + sj, ei * width + ej
        steps = [(di * width + dj, math.hypot(di, dj)) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
        spent, came, queue = {first: 0.0}, {first: first}, [(0.0, first)]
        done: set[int] = set()
        while queue:
            _, here = heapq.heappop(queue)
            if here == last:
                break
            if here in done:
                continue
            done.add(here)
            for step, length in steps:
                there = here + step
                if free[there]:
                    total = spent[here] + length * cost[there]
                    if total < spent.get(there, math.inf):
                        spent[there], came[there] = total, here
                        heapq.heappush(queue, (total + math.hypot(there // width - ei, there % width - ej), there))
        if last not in came:
            raise NoWay("there is no way through that is wide enough for a person")
        cells = [last]
        while cells[-1] != first:
            cells.append(came[cells[-1]])
        path = np.array([(self.x[c // width], self.y[c % width]) for c in reversed(cells)])
        return np.vstack([start, path[1:-1], end])

    def _straighten(self, path: np.ndarray, rounds: int) -> np.ndarray:
        """Pull the way tight like a rubber band that is pushed away from walls."""
        path = path.copy()
        for _ in range(rounds if len(path) > 2 else 0):
            here = path[1:-1]
            short = np.clip(self.need.wanted - self._sample(self.room, here), 0, None)
            moved = here + 0.5 * ((path[:-2] + path[2:]) / 2 - here) + 0.1 * short[:, None] * self._sample(self.uphill, here)
            fits = self._sample(self.room, moved) >= self.need.least
            path[1:-1] = np.where(fits[:, None], moved, here)
        return path


def even(path: np.ndarray, spacing: float) -> np.ndarray:
    """The same way with points at even distances."""
    along = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    at = np.linspace(0.0, along[-1], max(2, round(along[-1] / spacing) + 1))
    return np.stack([np.interp(at, along, path[:, k]) for k in (0, 1)], axis=1)

