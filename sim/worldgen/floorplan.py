"""Rooms, walls and doorways of one level. Damage is added later, in building.py."""

from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Literal

from sim.worldgen.scene import Rect

GRID = 0.5  # rooms, floor tiles and stairs all sit on this grid
MIN_ROOM = 2.5
DOOR_WIDTH = 0.9
DOOR_HEIGHT = 2.05


@dataclass(frozen=True)
class Cut:
    """A rectangular piece missing from a wall: a = distance along the wall, z = height above its base."""

    a0: float
    a1: float
    z0: float
    z1: float
    kind: str

    def __post_init__(self) -> None:
        # Whole centimetres, so neighbouring cuts meet exactly instead of leaving slivers of wall.
        for name in ("a0", "a1", "z0", "z1"):
            object.__setattr__(self, name, round(getattr(self, name), 2))


@dataclass
class Wall:
    """A straight wall. axis 'x' runs along x at y = offset, axis 'y' runs along y at x = offset."""

    axis: Literal["x", "y"]
    offset: float
    a0: float
    a1: float
    exterior: bool
    cuts: list[Cut] = field(default_factory=list)

    def is_free(self, a0: float, a1: float, margin: float = 0.1) -> bool:
        """True if nothing has been cut out of this stretch yet."""
        inside = self.a0 + margin <= a0 and a1 <= self.a1 - margin
        return inside and all(a1 + margin <= c.a0 or c.a1 + margin <= a0 for c in self.cuts)


@dataclass
class FloorPlan:
    rooms: list[Rect]
    walls: list[Wall]


def _snap(value: float) -> float:
    return round(value / GRID) * GRID


def split_rooms(rng: random.Random, area: Rect, target_m2: float) -> tuple[list[Rect], list[Wall]]:
    """Divide an area into rooms by repeated straight cuts. Returns the rooms and the cut walls."""
    can_x, can_y = area.width >= 2 * MIN_ROOM, area.depth >= 2 * MIN_ROOM
    if area.width * area.depth <= target_m2 * rng.uniform(0.8, 1.6) or not (can_x or can_y):
        return [area], []
    along_x = can_x and (not can_y or area.width >= area.depth)
    if along_x:
        c = _snap(rng.uniform(area.x0 + MIN_ROOM, area.x1 - MIN_ROOM))
        parts = Rect(area.x0, area.y0, c, area.y1), Rect(c, area.y0, area.x1, area.y1)
        wall = Wall("y", c, area.y0, area.y1, exterior=False)
    else:
        c = _snap(rng.uniform(area.y0 + MIN_ROOM, area.y1 - MIN_ROOM))
        parts = Rect(area.x0, area.y0, area.x1, c), Rect(area.x0, c, area.x1, area.y1)
        wall = Wall("x", c, area.x0, area.x1, exterior=False)
    rooms, walls = [], [wall]
    for part in parts:
        sub_rooms, sub_walls = split_rooms(rng, part, target_m2)
        rooms += sub_rooms
        walls += sub_walls
    return rooms, walls


def _shared_edge(a: Rect, b: Rect, wall: Wall) -> tuple[float, float] | None:
    """The stretch of a wall that separates two rooms, if there is one."""
    e = 1e-6
    if wall.axis == "y":
        touching = (abs(a.x1 - wall.offset) < e and abs(b.x0 - wall.offset) < e) or (abs(b.x1 - wall.offset) < e and abs(a.x0 - wall.offset) < e)
        lo, hi = max(a.y0, b.y0, wall.a0), min(a.y1, b.y1, wall.a1)
    else:
        touching = (abs(a.y1 - wall.offset) < e and abs(b.y0 - wall.offset) < e) or (abs(b.y1 - wall.offset) < e and abs(a.y0 - wall.offset) < e)
        lo, hi = max(a.x0, b.x0, wall.a0), min(a.x1, b.x1, wall.a1)
    return (lo, hi) if touching and hi - lo > DOOR_WIDTH + 0.5 else None


def make_plan(rng: random.Random, footprint: Rect, target_m2: float, extra_door_chance: float) -> FloorPlan:
    """Rooms joined by enough doorways that every room can be reached."""
    rooms, walls = split_rooms(rng, footprint, target_m2)
    links = [(i, j, wall, edge) for wall in walls for i in range(len(rooms)) for j in range(i + 1, len(rooms))
             if (edge := _shared_edge(rooms[i], rooms[j], wall)) is not None]
    rng.shuffle(links)
    group = list(range(len(rooms)))

    def root(i: int) -> int:
        while group[i] != i:
            i = group[i]
        return i

    for i, j, wall, (lo, hi) in links:
        joins_new_rooms = root(i) != root(j)
        if not joins_new_rooms and rng.random() >= extra_door_chance:
            continue
        a0 = rng.uniform(lo + 0.2, hi - DOOR_WIDTH - 0.2)
        if wall.is_free(a0, a0 + DOOR_WIDTH):
            wall.cuts.append(Cut(a0, a0 + DOOR_WIDTH, 0.0, DOOR_HEIGHT, "doorway"))
            group[root(i)] = root(j)
    f = footprint
    walls += [Wall("x", f.y0, f.x0, f.x1, True), Wall("x", f.y1, f.x0, f.x1, True),
              Wall("y", f.x0, f.y0, f.y1, True), Wall("y", f.x1, f.y0, f.y1, True)]
    return FloorPlan(rooms, walls)


def solid_pieces(wall: Wall, height: float) -> list[tuple[float, float, float, float]]:
    """Rectangles (a0, a1, z0, z1) of the wall that remain once every cut is removed."""
    edges = sorted({wall.a0, wall.a1, *(min(max(v, wall.a0), wall.a1) for c in wall.cuts for v in (c.a0, c.a1))})
    pieces: list[tuple[float, float, float, float]] = []
    open_runs: dict[tuple[float, float], float] = {}  # height range -> where that run started
    for left, right in zip(edges, edges[1:], strict=False):
        middle = (left + right) / 2
        spans = [(0.0, height)]
        for cut in wall.cuts:
            if cut.a0 < middle < cut.a1:
                spans = [part for lo, hi in spans for part in ((lo, min(hi, cut.z0)), (max(lo, cut.z1), hi)) if part[1] - part[0] > 1e-6]
        for span in [s for s in open_runs if s not in spans]:
            pieces.append((open_runs.pop(span), left, *span))
        for span in spans:
            open_runs.setdefault(span, left)
    pieces += [(start, wall.a1, *span) for span, start in open_runs.items()]
    return sorted(pieces)
