"""Build a damaged building: structure first, then openings, then hazards."""

from __future__ import annotations

import math
import random

from sim.worldgen.floorplan import DOOR_HEIGHT, DOOR_WIDTH, GRID, Cut, FloorPlan, Wall, make_plan, solid_pieces
from sim.worldgen.params import WorldParams
from sim.worldgen.scene import Material, Rect, Room, Scene, Smoke, Solid

WALL_T = 0.12
SLAB_T = 0.15
STAIR_LENGTH, STAIR_WIDTH, STEPS = 4.0, 1.0, 14
DOCK_HEIGHT = 1.35  # the dock sits on the operator's chest
Tile = tuple[int, int]


class LayoutError(Exception):
    """This random draw cannot make a valid building. The caller tries the next one."""


def _wall_solid(wall: Wall, a0: float, a1: float, z0: float, z1: float, base: float, thickness: float,
                kind: str, material: Material, level: int, shift: float = 0.0) -> Solid:
    along, z = (a0 + a1) / 2, base + (z0 + z1) / 2
    if wall.axis == "x":
        return Solid(kind, "box", (along, wall.offset + shift, z), (a1 - a0, thickness, z1 - z0), material, level=level)
    return Solid(kind, "box", (wall.offset + shift, along, z), (thickness, a1 - a0, z1 - z0), material, level=level)


def _find_stretch(rng: random.Random, wall: Wall, length: float, margin: float = 0.2) -> float | None:
    """A random free stretch of wall, or None if there is no room."""
    if wall.a1 - wall.a0 < length + 2 * margin + 0.2:
        return None
    for _ in range(12):
        a0 = rng.uniform(wall.a0 + margin, wall.a1 - length - margin)
        if wall.is_free(a0, a0 + length, margin):
            return a0
    return None


def _merge_tiles(tiles: set[Tile]) -> list[tuple[int, int, int, int]]:
    """Cover a set of floor tiles with few rectangles (i0, j0, i1, j1)."""
    left, out = set(tiles), []
    while left:
        i0, j0 = min(left, key=lambda t: (t[1], t[0]))
        i1 = i0
        while (i1 + 1, j0) in left:
            i1 += 1
        j1 = j0
        while all((i, j1 + 1) in left for i in range(i0, i1 + 1)):
            j1 += 1
        left -= {(i, j) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1)}
        out.append((i0, j0, i1 + 1, j1 + 1))
    return out


class Builder:
    """Holds the state of one attempt. Every random choice comes from its own generator."""

    def __init__(self, params: WorldParams, attempt: int) -> None:
        params.validate()
        self.p = params
        self.rng = random.Random(f"building-{params.seed}-{attempt}")
        self.footprint = Rect(0.0, 0.0, params.width, params.depth)
        self.plans = [make_plan(self.rng, self.footprint, params.room_target_m2, params.extra_door_chance) for _ in range(params.levels)]
        self.scene = Scene(params.seed, params.width, params.depth, params.levels, params.level_height,
                           (0.0, 0.0, DOCK_HEIGHT), 0.0, params.ambient, params.dust)
        self.holes: list[set[Tile]] = [set() for _ in range(params.levels + 1)]  # missing tiles per slab
        self.stairs: list[Rect] = []

    def build(self) -> Scene:
        self._rooms()
        self._entrance()
        self._stairs()
        for level, plan in enumerate(self.plans):
            self._windows(plan)
            self._partitions(plan)
            self._break_walls(plan)
            self._mirrors(level, plan)
        self._collapse_floors()
        for level, plan in enumerate(self.plans):
            self._emit_walls(level, plan)
        self._emit_slabs()
        self._rubble()
        self._wires()
        self._air()
        self._street()
        return self.scene

    def _base(self, level: int) -> float:
        return level * self.p.level_height

    def _random_room(self) -> Room:
        return self.rng.choice(self.scene.rooms)

    def _rooms(self) -> None:
        for level, plan in enumerate(self.plans):
            for rect in plan.rooms:
                lamp = round(self.rng.uniform(0.4, 1.0), 2) if self.rng.random() < self.p.lamp_chance else 0.0
                self.scene.rooms.append(Room(level, rect, lamp, self.rng.random() >= self.p.plain_room_chance))
        self.scene.note("plain_room", sum(not r.textured for r in self.scene.rooms))
        self.scene.note("dark_room", sum(r.lamp == 0 for r in self.scene.rooms) if self.p.ambient < 0.1 else 0)
        self.scene.note("level", self.p.levels)

    def _entrance(self) -> None:
        """The operator stands outside, 1.5 m in front of an open doorway."""
        wall = next(w for w in self.plans[0].walls if w.exterior and w.axis == "x" and w.offset == 0.0)
        a0 = _find_stretch(self.rng, wall, DOOR_WIDTH, 0.3)
        # A doorway that opens onto the end of an inner wall would be useless.
        inner = [w.offset for w in self.plans[0].walls if w.axis == "y" and not w.exterior and w.a0 == 0.0]
        if a0 is None or any(a0 - 0.1 < x < a0 + DOOR_WIDTH + 0.1 for x in inner):
            raise LayoutError("no room for an entrance")
        wall.cuts.append(Cut(a0, a0 + DOOR_WIDTH, 0.0, DOOR_HEIGHT, "entrance"))
        self.scene.start = (round(a0 + DOOR_WIDTH / 2, 4), -1.5, DOCK_HEIGHT)
        self.scene.start_yaw = round(math.pi / 2, 4)

    def _stairs(self) -> None:
        """One straight flight between each pair of levels, clear of walls on both."""
        for level in range(self.p.levels - 1):
            spots = []
            for lower in self.plans[level].rooms:
                for upper in self.plans[level + 1].rooms:
                    for along_x in (True, False):
                        w, d = (STAIR_LENGTH, STAIR_WIDTH) if along_x else (STAIR_WIDTH, STAIR_LENGTH)
                        x = lower.x0
                        while x + w <= lower.x1:
                            y = lower.y0
                            while y + d <= lower.y1:
                                spot = Rect(x, y, x + w, y + d)
                                if lower.contains(spot) and upper.contains(spot) and not any(spot.overlaps(s) for s in self.stairs):
                                    spots.append((spot, along_x))
                                y += GRID
                            x += GRID
            if not spots:
                raise LayoutError("no room for stairs")
            spot, along_x = self.rng.choice(spots)
            self.stairs.append(spot)
            self.holes[level + 1] |= self._tiles(spot)
            rise, run = self.p.level_height / STEPS, (STAIR_LENGTH - 0.4) / STEPS
            up = self.rng.random() < 0.5
            for i in range(STEPS):
                a = 0.2 + run * (i + 0.5)
                a = a if up else STAIR_LENGTH - a
                top = self._base(level) + rise * (i + 1)
                x, y = (spot.x0 + a, spot.centre[1]) if along_x else (spot.centre[0], spot.y0 + a)
                size = (run, STAIR_WIDTH - 0.1, 0.06) if along_x else (STAIR_WIDTH - 0.1, run, 0.06)
                self.scene.solids.append(Solid("stair", "box", (x, y, top - 0.03), size, "concrete", level=level))
            self.scene.note("stairs")

    def _tiles(self, rect: Rect) -> set[Tile]:
        return {(i, j) for i in range(round(rect.x0 / GRID), round(rect.x1 / GRID)) for j in range(round(rect.y0 / GRID), round(rect.y1 / GRID))}

    def _windows(self, plan: FloorPlan) -> None:
        for wall in (w for w in plan.walls if w.exterior):
            for _ in range(int((wall.a1 - wall.a0) // 3)):
                width = self.rng.uniform(0.7, 1.4)
                a0 = _find_stretch(self.rng, wall, width, 0.3)
                if a0 is not None and self.rng.random() < self.p.window_chance:
                    kind = "broken_window" if self.rng.random() < self.p.broken_glass_chance else "window"
                    wall.cuts.append(Cut(a0, a0 + width, 0.9, 2.1, kind))

    def _partitions(self, plan: FloorPlan) -> None:
        inner = [w for w in plan.walls if not w.exterior]
        for _ in range(self.p.glass_partitions if inner else 0):
            wall = self.rng.choice(inner)
            width = self.rng.uniform(1.0, 1.8)
            a0 = _find_stretch(self.rng, wall, width)
            if a0 is not None:
                wall.cuts.append(Cut(a0, a0 + width, 0.1, 2.2, "glass_partition"))

    def _break_walls(self, plan: FloorPlan) -> None:
        """Jagged holes, made of a few overlapping rectangles."""
        for wall in plan.walls:
            if self.rng.random() >= self.p.broken_wall_chance:
                continue
            width = self.rng.uniform(0.5, 1.5)
            a0 = _find_stretch(self.rng, wall, width)
            if a0 is None:
                continue
            low, high = self.rng.uniform(0.0, 1.0), self.rng.uniform(1.4, 2.3)
            pieces = self.rng.randint(3, 5)
            for i in range(pieces):
                left = a0 + width * i / pieces
                wall.cuts.append(Cut(left, left + width / pieces, max(0.0, low + self.rng.uniform(-0.3, 0.3)),
                                     min(self.p.level_height - SLAB_T, high + self.rng.uniform(-0.3, 0.3)), "broken_wall"))
            self.scene.note("broken_wall")

    def _mirrors(self, level: int, plan: FloorPlan) -> None:
        for _ in range(self.p.mirrors):
            wall = self.rng.choice(plan.walls)
            width = self.rng.uniform(0.6, 1.4)
            a0 = _find_stretch(self.rng, wall, width)
            if a0 is None:
                continue
            # Outer walls carry mirrors on the inside only.
            side = (1 if wall.offset == 0.0 else -1) if wall.exterior else self.rng.choice((-1, 1))
            self.scene.solids.append(_wall_solid(wall, a0, a0 + width, 0.4, 1.9, self._base(level), 0.02, "mirror", "mirror", level,
                                                 side * (WALL_T / 2 + 0.01)))
            # Reserve the stretch, so nothing breaks the wall behind the mirror.
            wall.cuts.append(Cut(a0, a0 + width, 0.0, 0.0, "reserved"))
            self.scene.note("mirror")

    def _collapse_floors(self) -> None:
        """Knock irregular holes in upper floors and the roof, away from walls and stairs."""
        for slab in range(1, self.p.levels + 1):
            if self.rng.random() >= self.p.collapsed_floor_chance:
                continue
            rooms = self.plans[min(slab, self.p.levels - 1)].rooms
            area = self._tiles(self.rng.choice(rooms).shrink(GRID))
            if slab < self.p.levels:
                below = set().union(*(self._tiles(r.shrink(GRID)) for r in self.plans[slab - 1].rooms))
                area &= below
            area = {t for t in area - self.holes[slab] if not any(self._tiles(s) & {t} for s in self.stairs)}
            if not area:
                continue
            hole = {self.rng.choice(sorted(area))}
            for _ in range(self.rng.randint(4, 13)):
                edge = sorted({(i + di, j + dj) for i, j in hole for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))} & (area - hole))
                if not edge:
                    break
                hole.add(self.rng.choice(edge))
            self.holes[slab] |= hole
            self.scene.note("collapsed_floor")
            self._rubble_pile(slab - 1, *self._hole_centre(hole), self.rng.randint(10, 22))
            if self.rng.random() < self.p.rebar_chance:
                self._rebar(slab, hole)

    @staticmethod
    def _hole_centre(hole: set[Tile]) -> tuple[float, float]:
        return (sum(i + 0.5 for i, _ in hole) / len(hole) * GRID, sum(j + 0.5 for _, j in hole) / len(hole) * GRID)

    def _rebar(self, slab: int, hole: set[Tile]) -> None:
        """Bent bars sticking out of the broken slab into the hole."""
        z = self._base(slab) - SLAB_T / 2
        edges = sorted((i, j, di, dj) for i, j in hole for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)) if (i + di, j + dj) not in hole)
        for i, j, di, dj in self.rng.sample(edges, min(len(edges), self.rng.randint(2, 6))):
            length, droop = self.rng.uniform(0.25, 0.6), self.rng.uniform(0.1, 0.9)
            x = (i + 0.5 + 0.5 * di) * GRID + (self.rng.uniform(-0.2, 0.2) if dj else 0.0)
            y = (j + 0.5 + 0.5 * dj) * GRID + (self.rng.uniform(-0.2, 0.2) if di else 0.0)
            # The bar starts at the slab edge and points into the hole and down.
            yaw = math.atan2(-dj, -di)
            reach, drop = length * math.cos(droop), length * math.sin(droop)
            centre = (x + math.cos(yaw) * reach / 2, y + math.sin(yaw) * reach / 2, z - drop / 2)
            thickness = self.rng.choice((0.010, 0.012, 0.016))
            self.scene.solids.append(Solid("rebar", "cylinder", centre, (thickness, thickness, length), "metal",
                                           (0.0, math.pi / 2 + droop, yaw), slab - 1))
            self.scene.note("rebar")

    def _emit_walls(self, level: int, plan: FloorPlan) -> None:
        base, height = self._base(level), self.p.level_height - SLAB_T
        for wall in plan.walls:
            near = [r for r in self.scene.rooms if r.level == level and (
                abs(r.rect.x0 - wall.offset) < 1e-6 or abs(r.rect.x1 - wall.offset) < 1e-6 if wall.axis == "y"
                else abs(r.rect.y0 - wall.offset) < 1e-6 or abs(r.rect.y1 - wall.offset) < 1e-6)]
            plain = bool(near) and sum(not r.textured for r in near) * 2 > len(near)
            for a0, a1, z0, z1 in solid_pieces(wall, height):
                self.scene.solids.append(_wall_solid(wall, a0, a1, z0, z1, base, WALL_T, "wall", "plain_wall" if plain else "wall", level))
            for cut in wall.cuts:
                self._fill_opening(level, wall, cut, base)

    def _fill_opening(self, level: int, wall: Wall, cut: Cut, base: float) -> None:
        if cut.kind in ("window", "glass_partition"):
            self.scene.solids.append(_wall_solid(wall, cut.a0, cut.a1, cut.z0, cut.z1, base, 0.01, "glass", "glass", level))
            self.scene.note("glass")
        elif cut.kind == "doorway":
            roll = self.rng.random()
            if roll < self.p.missing_door_chance:
                self.scene.note("missing_door")
                return
            closed = self.rng.random() < self.p.closed_door_chance
            swing = 0.0 if closed else self.rng.uniform(0.6, 1.6) * self.rng.choice((-1, 1))
            heading = (0.0 if wall.axis == "x" else math.pi / 2) + swing
            hinge = (cut.a0, wall.offset) if wall.axis == "x" else (wall.offset, cut.a0)
            leaf = DOOR_WIDTH - 0.04
            centre = (hinge[0] + math.cos(heading) * leaf / 2, hinge[1] + math.sin(heading) * leaf / 2, base + DOOR_HEIGHT / 2)
            self.scene.solids.append(Solid("door", "box", centre, (leaf, 0.04, DOOR_HEIGHT - 0.03), "wood", (0.0, 0.0, heading), level))
            self.scene.note("closed_door" if closed else "open_door")

    def _emit_slabs(self) -> None:
        whole = self._tiles(self.footprint)
        for slab in range(1, self.p.levels + 1):
            for i0, j0, i1, j1 in _merge_tiles(whole - self.holes[slab]):
                size = ((i1 - i0) * GRID, (j1 - j0) * GRID, SLAB_T)
                centre = ((i0 + i1) / 2 * GRID, (j0 + j1) / 2 * GRID, self._base(slab) - SLAB_T / 2)
                self.scene.solids.append(Solid("slab", "box", centre, size, "floor", level=slab - 1))

    def _rubble_pile(self, level: int, x: float, y: float, pieces: int) -> None:
        spread, base = self.rng.uniform(0.35, 0.8), self._base(level)
        for _ in range(pieces):
            r, angle = abs(self.rng.gauss(0, spread)), self.rng.uniform(0, 2 * math.pi)
            size = tuple(self.rng.uniform(0.08, 0.45) for _ in range(3))
            peak = max(0.0, 0.5 * (1 - r / (2 * spread)))
            px, py = x + r * math.cos(angle), y + r * math.sin(angle)
            if not (0.2 < px < self.p.width - 0.2 and 0.2 < py < self.p.depth - 0.2):
                continue
            if (int(px // GRID), int(py // GRID)) in self.holes[level]:
                continue  # it would have fallen through
            rpy = (self.rng.uniform(-0.6, 0.6), self.rng.uniform(-0.6, 0.6), self.rng.uniform(-math.pi, math.pi))
            self.scene.solids.append(Solid("rubble", "box", (px, py, base + self.rng.uniform(0, peak) + min(size) / 2),
                                           (size[0], size[1], size[2]), "concrete", rpy, level))
        self.scene.note("rubble_pile")

    def _rubble(self) -> None:
        for _ in range(self.p.rubble_piles):
            room = self._random_room()
            inner = room.rect.shrink(0.6)
            x, y = self.rng.uniform(inner.x0, inner.x1), self.rng.uniform(inner.y0, inner.y1)
            if (int(x // GRID), int(y // GRID)) not in self.holes[room.level]:
                self._rubble_pile(room.level, x, y, self.rng.randint(8, 18))

    def _wires(self) -> None:
        for _ in range(self.p.hanging_wires):
            room = self._random_room()
            inner = room.rect.shrink(0.3)
            x, y = self.rng.uniform(inner.x0, inner.x1), self.rng.uniform(inner.y0, inner.y1)
            if (int(x // GRID), int(y // GRID)) in self.holes[room.level + 1]:
                continue
            length, tilt = self.rng.uniform(0.4, 1.8), self.rng.uniform(-0.15, 0.15)
            top = self._base(room.level + 1) - SLAB_T
            thickness = self.rng.choice((0.004, 0.006, 0.010))
            centre = (x + math.sin(tilt) * length / 2, y, top - math.cos(tilt) * length / 2)
            self.scene.solids.append(Solid("wire", "cylinder", centre, (thickness, thickness, length), "metal", (0.0, -tilt, 0.0), room.level))
            self.scene.note("wire")

    def _street(self) -> None:
        """Debris in front of the building and a wall across the street, as there would be. Uses its own dice, so the
        building stays the same."""
        rng, (door, _, _) = random.Random(f"street-{self.p.seed}"), self.scene.start
        y, height, width = -rng.uniform(6.0, 8.0), rng.uniform(2.0, 3.5), self.p.width + 10.0
        self.scene.solids.append(Solid("street", "box", (self.p.width / 2, y, height / 2), (width, 0.25, height), "wall"))
        for _ in range(rng.randint(28, 44)):
            size = (rng.uniform(0.06, 0.5), rng.uniform(0.06, 0.5), rng.uniform(0.05, 0.35))
            x, y = rng.uniform(-1.5, self.p.width + 1.5), rng.uniform(-5.5, -0.4)
            if abs(x - door) < 0.9 and y > -2.4:
                continue  # room for the operator and the way in
            turn = (rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(-math.pi, math.pi))
            self.scene.solids.append(Solid("street", "box", (x, y, size[2] / 2), size, "concrete", turn))

    def _air(self) -> None:
        for _ in range(self.p.smoke_clouds):
            room = self._random_room()
            x, y = room.rect.centre
            self.scene.smoke.append(Smoke((x, y, round(self._base(room.level) + self.rng.uniform(1.0, 2.0), 4)),
                                          round(self.rng.uniform(0.8, 1.8), 4), round(self.rng.uniform(0.8, 2.5), 4)))
            self.scene.note("smoke")
        if self.p.dust > 0:
            self.scene.note("dust")
