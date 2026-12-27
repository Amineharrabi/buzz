"""Warm things for the thermal camera to find: an ember, a machine still running, a warm body, and a wall that the sun has warmed.

They are put into a finished building, with dice of their own. So the rest of it stays bit for bit the same, and flights through the same
building before and after can still be compared. They stand against walls and never in the way: whatever the drone could reach without them it
still can, because all around them and above them there is room.
"""

from __future__ import annotations

import random
from dataclasses import dataclass
from typing import Literal

from sim.worldgen.building import WALL_T
from sim.worldgen.floorplan import FloorPlan
from sim.worldgen.scene import Heat, Material, Rect, Room, Scene, Solid, Vec3
from sim.worldgen.voxels import CLEARANCE, VOXEL, Reach, half_extent


@dataclass(frozen=True)
class WarmKind:
    name: str
    sizes: tuple[Vec3, ...]  # along the wall, out from it, upwards. One of them is drawn
    kelvin: float            # above the surroundings
    material: Material       # what it looks like in Gazebo, and to the radio


# Sizes and temperatures are guesses (assumed). They only have to be different enough to try the threshold of buzz::WarmSpots on both sides.
STANDING = (
    WarmKind("ember", ((0.4, 0.4, 0.4),), 60.0, "concrete"),
    WarmKind("warm_body", ((0.5, 0.4, 0.9), (0.9, 0.5, 0.4)), 9.0, "wood"),  # sitting or lying
    WarmKind("machine", ((0.6, 0.6, 0.6),), 25.0, "metal"),
)
SUN_PATCH = WarmKind("sun_patch", ((1.2, 0.02, 0.8),), 4.0, "wall")  # must not become a marker

OPEN = ("doorway", "entrance", "broken_wall")  # kinds of floorplan.Cut that one can walk or fly through
SAME_M = 1e-6  # metres, or square metres: closer together than this is the same


@dataclass(frozen=True)
class HeatRules:
    fewest: int = 2               # in one building, as far as there is room
    most: int = 5
    sunny: float = 0.5            # share of the buildings with a wall in the sun (assumed)
    clear_m: float = 1.0          # around everything that stands: no passage gets narrower than this, and doorways and stairs stay free
    head_m: float = 2.0           # up to here nothing hangs above it either. The drone may fly over it, up to voxels.FLY_HIGH
    corner_m: float = 0.1         # to the next wall
    sun_m: tuple[float, float] = (0.9, 1.5)  # height of the middle of a sun patch (assumed)
    tries: int = 300              # places looked at for each thing


@dataclass(frozen=True)
class Side:
    """One wall of a room, seen from inside."""

    axis: Literal["x", "y"]       # it runs along
    offset: float                 # middle of the wall
    inward: int                   # 1 or -1
    a0: float
    a1: float

    def rect(self, a0: float, a1: float, near: float, far: float) -> Rect:
        """The floor between two distances from the surface of the wall."""
        b0, b1 = sorted(self.offset + self.inward * (WALL_T / 2 + out) for out in (near, far))
        return Rect(a0, b0, a1, b1) if self.axis == "x" else Rect(b0, a0, b1, a1)


def sides(room: Rect) -> tuple[Side, Side, Side, Side]:
    return (Side("x", room.y0, 1, room.x0, room.x1), Side("x", room.y1, -1, room.x0, room.x1),
            Side("y", room.x0, 1, room.y0, room.y1), Side("y", room.x1, -1, room.y0, room.y1))


def _common(a: Rect, b: Rect) -> float:
    """Area that two rectangles share."""
    return max(0.0, min(a.x1, b.x1) - max(a.x0, b.x0)) * max(0.0, min(a.y1, b.y1) - max(a.y0, b.y0))


def _outline(solid: Solid) -> Rect:
    """The floor under it."""
    half = half_extent(solid)
    return Rect(solid.centre[0] - half[0], solid.centre[1] - half[1], solid.centre[0] + half[0], solid.centre[1] + half[1])


def _openings(plan: FloorPlan) -> list[Rect]:
    """Every place where one can walk or fly through a wall."""
    out = []
    for wall in plan.walls:
        near, far = wall.offset - WALL_T / 2, wall.offset + WALL_T / 2
        out += [Rect(c.a0, near, c.a1, far) if wall.axis == "x" else Rect(near, c.a0, far, c.a1) for c in wall.cuts if c.kind in OPEN]
    return out


class HeatPlacer:
    """Tries places until one is good. Walls are not looked at as solids, because every room ends at them anyway."""

    def __init__(self, scene: Scene, plans: list[FloorPlan], reached: Reach, rules: HeatRules) -> None:
        self.scene, self.plans, self.reached, self.rules = scene, plans, reached, rules
        self.rng = random.Random(f"heat-{scene.seed}")
        levels = range(scene.levels)
        self.floor = [[_outline(s) for s in scene.solids if s.kind == "slab" and s.level == level - 1] for level in levels]
        self.keep_free = [[*_openings(plans[level]), *(_outline(s) for s in scene.solids if self._is_in_the_way(s, level))] for level in levels]

    def run(self) -> None:
        for kind in self._draw():
            for _ in range(self.rules.tries):
                room = self.rng.choice(self.scene.rooms)
                side, size = self.rng.choice(sides(room.rect)), self.rng.choice(kind.sizes)
                if (a0 := self._along(side, size[0])) is None:
                    continue
                heat = self._sunny(room, side, a0, size, kind) if kind is SUN_PATCH else self._standing(room, side, a0, size, kind)
                if heat:
                    self.scene.heat.append(heat)
                    break

    def _draw(self) -> list[WarmKind]:
        """At least one thing that has to be found, and at most one wall in the sun, which must not be."""
        count, sunny = self.rng.randint(self.rules.fewest, self.rules.most), self.rng.random() < self.rules.sunny
        return [self.rng.choice(STANDING) for _ in range(count - sunny)] + [SUN_PATCH] * sunny

    def _along(self, side: Side, width: float) -> float | None:
        """Where along the wall it begins."""
        edge = WALL_T / 2 + self.rules.corner_m
        low, high = side.a0 + edge, side.a1 - edge - width
        return self.rng.uniform(low, high) if low < high else None

    def _standing(self, room: Room, side: Side, a0: float, size: Vec3, kind: WarmKind) -> Heat | None:
        """A box on the floor, with its back to the wall."""
        width, out, height = size
        place, in_front = side.rect(a0, a0 + width, 0.0, out), side.rect(a0, a0 + width, out, out + self.rules.clear_m)
        if not (self._whole_wall(room.level, side, a0, a0 + width) and room.rect.shrink(WALL_T / 2).contains(in_front)
                and self._on_floor(room.level, place) and self._gets_there(room.level, in_front) and self._out_of_the_way(room, place)):
            return None
        centre, box = (*place.centre, room.level * self.scene.level_height + height / 2), (place.width, place.depth, height)
        # At the very end, because names and textures in Gazebo follow from the place in this list.
        self.scene.solids.append(Solid(kind.name, "box", centre, box, kind.material, level=room.level))
        self.keep_free[room.level].append(place)
        return Heat(kind.name, centre, box, kind.kelvin, room.level)

    def _sunny(self, room: Room, side: Side, a0: float, size: Vec3, kind: WarmKind) -> Heat | None:
        """Warmth on the surface of a wall: a thin box, half of it inside the wall. It is not a solid."""
        width, thick, height = size
        middle = room.level * self.scene.level_height + self.rng.uniform(*self.rules.sun_m)
        place, in_front = side.rect(a0, a0 + width, -thick / 2, thick / 2), side.rect(a0, a0 + width, 0.0, self.rules.clear_m)
        if not (self._whole_wall(room.level, side, a0, a0 + width) and self._gets_there(room.level, in_front)) or any(in_front.overlaps(r) for r in self.keep_free[room.level]):
            return None
        return Heat(kind.name, (*place.centre, middle), (place.width, place.depth, height), kind.kelvin, room.level)

    def _whole_wall(self, level: int, side: Side, a0: float, a1: float) -> bool:
        """Behind it is nothing but wall: no window, no hole, no mirror."""
        return any(w.axis == side.axis and abs(w.offset - side.offset) < SAME_M and w.is_free(a0, a1, 0.0) for w in self.plans[level].walls)

    def _on_floor(self, level: int, place: Rect) -> bool:
        """Not over a hole in the floor. The ground has none."""
        return level == 0 or sum(_common(place, slab) for slab in self.floor[level]) > place.width * place.depth - SAME_M

    def _gets_there(self, level: int, in_front: Rect) -> bool:
        """The drone can fly to the floor in front of it, so it can be seen. Next to walls it cannot, so the rim does not count."""
        inner, columns = in_front.shrink(CLEARANCE + VOXEL), self.reached.columns[level]
        cells = columns[int(inner.x0 / VOXEL):int(inner.x1 / VOXEL) + 1, int(inner.y0 / VOXEL):int(inner.y1 / VOXEL) + 1]
        return bool(cells.size and cells.all())

    def _is_in_the_way(self, solid: Solid, level: int) -> bool:
        """Could the drone bump into it on this storey? Stairs count on both of the storeys that they join."""
        if solid.kind in ("wall", "mirror", "glass", "slab", "street"):
            return False
        if solid.kind == "stair":
            return solid.level in (level, level - 1)
        floor, half = level * self.scene.level_height, float(half_extent(solid)[2])
        return solid.centre[2] - half < floor + self.rules.head_m and solid.centre[2] + half > floor

    def _out_of_the_way(self, room: Room, place: Rect) -> bool:
        """Nothing else within reach on this side of the walls. So every way past it is as wide as it has to be."""
        grown, inside = place.shrink(-self.rules.clear_m), room.rect
        around = Rect(max(grown.x0, inside.x0), max(grown.y0, inside.y0), min(grown.x1, inside.x1), min(grown.y1, inside.y1))
        return not any(around.overlaps(r) for r in self.keep_free[room.level])


def place_heat(scene: Scene, plans: list[FloorPlan], reached: Reach, rules: HeatRules = HeatRules()) -> None:
    """Add the warm things to a finished building. What the drone can reach stays the same, so reached is still right afterwards."""
    HeatPlacer(scene, plans, reached, rules).run()
