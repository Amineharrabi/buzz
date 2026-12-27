"""Decides where the drone looks next, and when there is nothing left worth the battery.

Frontier-based: every place the drone can reach through known free space is judged by the unseen volume it would look
into, divided by the time it takes to get there. Pure logic: the map and the drone's status go in, a goal comes out.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from buzz_views import find_views, look
from scipy.spatial import ConvexHull, QhullError

from station.exploring.openings import OpeningConfig, room_of, rooms_at
from station.mapping.mapper import FREE, SOLID, Mapper

Point = tuple[float, float, float]


@dataclass(frozen=True)
class ScoutConfig:
    clearance_m: float = 0.27        # from the drone's centre to anything solid. A little more than the drone itself keeps
    range_m: float = 4.0             # how far the depth camera is counted on
    beyond_m: float = 1.5            # of unseen space that counts along one line of sight
    half_width: float = 0.92         # of the camera's view, radians
    half_height: float = 0.75
    least_m3: float = 1.2            # a view that shows less than this is not worth a trip
    spacing_m: tuple[float, float, float] = (0.4, 0.4, 0.3)
    floor_reach_m: float = 2.6       # the drone stays this close to something below it, so its flow sensor works
    high_cost: float = 4.0           # for ways that have to leave that reach
    pace_s_per_m: float = 1.8        # on the way to a view
    look_s: float = 4.0              # to stop, turn and look
    home_pace_s_per_m: float = 4.4   # as the drone's own reserve rule counts it, margin included: onboard/buzz_core/include/buzz/energy.hpp
    outside_weight: float = 0.05     # what unseen space counts outside the building
    building_margin_m: float = 1.5   # the building probably goes on this far beyond the ceilings seen so far
    least_ceiling_m2: float = 1.0    # before this much ceiling was seen, nobody knows where the building is. A lintel has 0.2
    tired_by: float = 0.5            # what is still unseen after a look from close by counts this much less, every time
    ban_m: float = 0.7               # stay away from places that could not be reached
    worth_changing: float = 2.0      # a new goal must be this much better than the one the drone is flying to
    nearly_seen: float = 0.35        # the current goal is done when it shows less than this share of what it promised
    opening: OpeningConfig = field(default_factory=OpeningConfig)
    turning_back_m: float = 1.5      # an opening right behind the drone counts as so much further away than one ahead (guess)


@dataclass(frozen=True)
class View:
    place: Point          # on the map
    yaw: float
    gain_m3: float
    way_m: float
    home_m: float         # from there back to the takeoff point

    def value(self, c: ScoutConfig) -> float:
        """Unseen volume per second."""
        return self.gain_m3 / (c.look_s + c.pace_s_per_m * self.way_m)


@dataclass
class Scout:
    """Remembers the current goal and the places that turned out to be out of reach."""

    config: ScoutConfig = field(default_factory=ScoutConfig)
    goal: View | None = None
    banned: list[Point] = field(default_factory=list)
    tired: np.ndarray | None = None      # per cell of the map, 255 once looking at it is pointless

    def choose(self, mapper: Mapper, drone: Point, home: Point, seconds_left: float, way_home_m: float) -> View | None:
        """The best view within reach of the battery, or None if nothing is worth it. Positions are on the map.

        seconds_left is how long the drone could hover before it has to go home, and way_home_m how far that is.
        """
        views = self._views(mapper, drone, home, seconds_left, way_home_m)
        best = max(views, key=lambda v: v.value(self.config), default=None)
        if best and self.goal and (current := self._current(views)):
            if best.value(self.config) < self.config.worth_changing * current.value(self.config):
                return self.goal
        self.goal = best
        return best

    def behind_next_opening(self, mapper: Mapper, drone: Point, yaw: float, home: Point, seconds_left: float, way_home_m: float, within_m: float) -> View | None:
        """The view that shows most, in the first room behind an opening that the drone finds ahead, or None if there is no opening within
        this way. Never one on this side, however much that would show."""
        views = [v for v in self._views(mapper, drone, home, seconds_left, way_home_m) if v.way_m <= within_m]
        behind = self._by_room(mapper, drone, views) if views else {}
        nearest = min(behind.values(), key=lambda room: min(self._way_and_turn(v, drone, yaw) for v in room), default=[])
        self.goal = max(nearest, key=lambda v: v.gain_m3, default=None)
        return self.goal

    def _by_room(self, mapper: Mapper, drone: Point, views: list[View]) -> dict[int, list[View]]:
        """The views in other rooms than the drone's."""
        c, r = self.config.opening, mapper.config.resolution
        places = np.floor(np.array([drone, *(v.place for v in views)]) / r).astype(int) - mapper.first
        margin = round((c.widest_m + c.passed_m) / r)  # everything that can make an opening
        low, high = np.maximum(places.min(axis=0) - margin, 0)[:2], np.minimum(places.max(axis=0) + margin + 1, mapper.shape)[:2]
        rooms = rooms_at(mapper.state[low[0]:high[0], low[1]:high[1]], int(places[0, 2]), r, c)
        columns = (places[:, :2] - low).tolist()
        own, found = room_of(rooms, (columns[0][0], columns[0][1]), r, c), dict[int, list[View]]()
        for view, (x, y) in zip(views, columns[1:]):
            if own and rooms[x, y] not in (0, own):
                found.setdefault(int(rooms[x, y]), []).append(view)
        return found

    def _way_and_turn(self, view: View, drone: Point, yaw: float) -> float:
        side = abs(math.remainder(math.atan2(view.place[1] - drone[1], view.place[0] - drone[0]) - yaw, 2 * math.pi))
        return view.way_m + self.config.turning_back_m * side / math.pi

    def _views(self, mapper: Mapper, drone: Point, home: Point, seconds_left: float, way_home_m: float) -> list[View]:
        return [v for v in look_for_views(mapper, drone, home, self.config, self.tired) if self._allowed(v, seconds_left, way_home_m)]

    def looked(self, mapper: Mapper, drone: Point, yaw: float) -> None:
        """The map just took in a picture from here."""
        c, r = self.config, mapper.config.resolution
        if self.tired is None:
            self.tired = np.zeros(mapper.shape, dtype=np.uint8)
        eye = (np.array(drone) / r - mapper.first).tolist()
        look(mapper.state, self.tired, eye, yaw, c.half_width, c.half_height, c.range_m / r, c.tired_by)

    def goal_failed(self) -> None:
        """The drone could not get there."""
        if self.goal:
            self.banned.append(self.goal.place)
        self.goal = None

    def goal_reached(self) -> None:
        self.goal = None

    def _current(self, views: list[View]) -> View | None:
        """The current goal as it looks now, or None if it has already shown most of what it promised."""
        assert self.goal
        same = [v for v in views if math.dist(v.place, self.goal.place) < 0.1]
        return same[0] if same and same[0].gain_m3 > self.config.nearly_seen * self.goal.gain_m3 else None

    def _allowed(self, view: View, seconds_left: float, way_home_m: float) -> bool:
        c = self.config
        if any(math.dist(view.place, b) < c.ban_m for b in self.banned):
            return False
        home_m = min(view.home_m, way_home_m + view.way_m)
        return c.look_s + c.pace_s_per_m * view.way_m + c.home_pace_s_per_m * (home_m - way_home_m) < seconds_left


def look_for_views(mapper: Mapper, drone: Point, home: Point, c: ScoutConfig, tired: np.ndarray | None = None) -> list[View]:
    """Every reachable place that shows something new."""
    if not mapper.touched:
        return []
    r = mapper.config.resolution
    edge = 5
    low = np.maximum(mapper.touched[0] - edge, 0)
    high = np.minimum(mapper.touched[1] + edge + 1, mapper.shape[:2])
    part = mapper.state[low[0]:high[0], low[1]:high[1]]
    known = np.zeros_like(part) if tired is None else tired[low[0]:high[0], low[1]:high[1]]
    first = mapper.first + np.array([low[0], low[1], 0])

    def cell(p: Point) -> tuple[int, int, int]:
        x, y, z = (np.floor(np.array(p) / r).astype(int) - first).tolist()
        return x, y, z

    building = building_mask(part, r, c)
    weight = np.where(building, 1.0, c.outside_weight).astype(np.float32) if building is not None else np.ones(part.shape[:2], dtype=np.float32)
    rows = find_views(part, known, weight, cell(drone), cell(home), c.clearance_m / r, c.range_m / r, c.beyond_m / r, c.half_width, c.half_height,
                      c.least_m3 / r**3, tuple(max(1, round(s / r)) for s in c.spacing_m), round(c.floor_reach_m / r), c.high_cost)
    inside = [row for row in rows if building is None or building[int(row[0]), int(row[1])]]
    # A drone that is still in the street may not know a way in yet. Then it looks at the building from out there.
    outside = building is not None and not building[cell(drone)[:2]]
    return [View(tuple(((row[:3] + first + 0.5) * r).tolist()), math.remainder(row[3], 2 * math.pi), row[4] * r**3, row[5] * r, row[6] * r)
            for row in (inside or (rows if outside else []))]


def building_mask(state: np.ndarray, r: float, c: ScoutConfig) -> np.ndarray | None:
    """Columns that belong to the building: the area spanned by all ceilings seen, and a little more. None if unknown.

    Through windows and broken walls the drone sees the street, where unseen space never ends.
    """
    room = round(0.5 / r)
    below = np.ones((*state.shape[:2], state.shape[2] - room), dtype=bool)
    for k in range(room):
        below &= state[:, :, k:k + state.shape[2] - room] == FREE
    ceiling = np.any(below & (state[:, :, room:] == SOLID), axis=2)
    columns = np.argwhere(ceiling & _has_company(ceiling))
    if len(columns) * r * r < c.least_ceiling_m2:
        return None
    try:
        hull = ConvexHull(columns)
    except QhullError:
        return None
    x, y = np.meshgrid(np.arange(state.shape[0]), np.arange(state.shape[1]), indexing="ij")
    outside = np.max(hull.equations[:, 0, None, None] * x + hull.equations[:, 1, None, None] * y + hull.equations[:, 2, None, None], axis=0)
    return outside * r <= c.building_margin_m


def _has_company(mask: np.ndarray) -> np.ndarray:
    """At least 5 of the 8 neighbours are set too. Single cells are false echoes or the edge of a window."""
    padded = np.pad(mask.astype(np.int8), 1)
    count = sum(np.roll(np.roll(padded, dx, 0), dy, 1) for dx in (-1, 0, 1) for dy in (-1, 0, 1)) - padded
    return count[1:-1, 1:-1] >= 5
