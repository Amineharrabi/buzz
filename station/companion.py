"""Keeps drone and operator in one frame: feeds the operator's sensors to the tracker, and tells the drone where the operator is.

Three frames meet here. The operator's own tracker has one, the drone has one, and both drift. The map between them has the drone's
drift taken out. As long as the drone sits in the dock, both trackers move as one, which gives them a common start. Without that start
nobody knows where the operator is on the map, and the drone is told nothing: it keeps the last place it knew. Pure logic, told the time
with everything.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any

import link_pb2
import numpy as np

from station.link import BrokenStream, unpacked
from station.mapping.aligner import Correction
from station.mapping.mapper import Mapper
from station.mapping.scan import Camera, Scan, surface
from station.person.picture import without_echoes
from station.person.space import SeenSpace
from station.person.steps import StepsConfig, StepsToSend
from station.person.tracker import OperatorTracker

Point = tuple[float, float, float]
IN_DOCK = ("wait_estimate", "arming")  # phases of the drone before it takes off


@dataclass(frozen=True)
class CompanionConfig:
    steps: StepsConfig = field(default_factory=StepsConfig)
    longest_gap_s: float = 1.2   # between two statuses. Over a longer one nobody knows where the drone was
    same_moment_s: float = 0.1   # so far apart, the places of drone and dock still count as the same
    drone_sigma_m: float = 0.1   # how well the drone's place on the map is known, typically
    picture: Camera = Camera(mount=(0.0, 0.0, 0.15))  # above the dock, looking the way the chest faces (assumed)
    # After the station has started again in flight
    away_s: float = 120.0        # if it was gone for longer, it does not guess where the operator is now (assumed)
    away_sigma_m: float = 1.0    # what was learnt about the drift is a little old, and the map is still being built again (assumed)
    away_sigma_turn: float = math.radians(5)


@dataclass(frozen=True)
class Known:
    """What a station that starts again in flight needs to find the operator: the same place, in both frames."""

    drone: int           # the number of the drone's start, see station/radio.py. The map's frame only means something for this flight
    time_s: float
    own: Point           # in the frame of the operator's own tracker
    own_yaw: float
    place: Point         # on the map
    yaw: float
    sigma_m: float


class Companion:
    def __init__(self, config: CompanionConfig | None = None, tracker: OperatorTracker | None = None) -> None:
        self.config, self.tracker = config or CompanionConfig(), tracker or OperatorTracker()
        self.lately: deque[tuple[float, Point, float]] = deque(maxlen=60)  # time, place and heading by the operator's own tracker
        self.believed = self.refused = self.pictures = 0
        self.forget()

    def forget(self) -> None:
        """The drone has started again, so there is a new map. Until both have met in the dock, nobody knows where the operator is on it."""
        self.start: Correction | None = None  # from the frame of the operator's own tracker to that of the map, as it was in the dock
        self.known: Known | None = None       # from before this station started again, until it is used
        self.first_step = 0                   # the number of the first place on the tracker's trail
        self.wanted = 0                       # and of the one that the drone needs next, as it last said
        self.steps = StepsToSend(self.config.steps)
        self.ranges: deque[tuple[float, float]] = deque()    # time and distance, until it is known where the drone was
        self.before: tuple[float, np.ndarray] | None = None  # the drone's last status: time and place in its own frame

    def take(self, message: Any, mapper: Mapper) -> None:
        """A chest_pb2.Chest."""
        own = (message.position.x, message.position.y, message.position.z)
        if not all(map(math.isfinite, (message.time_s, message.yaw, *own))):
            return  # their tracker has lost its place. A picture or a range without one is worth nothing
        self.lately.append((message.time_s, own, message.yaw))
        if self.start is None:
            return
        at, yaw = _point(self.start.point(own)), message.yaw + self.start.yaw
        if not self.tracker.moved(message.time_s, at, yaw):
            return
        if message.HasField("range_m"):
            self.ranges.append((message.time_s, message.range_m))
        if message.packed and mapper.aligner:
            self._look(message, at, yaw, mapper)

    def hear_drone(self, status: Any, mapper: Mapper) -> None:
        """The drone's newest status. Between two of them it flies in a straight line, near enough."""
        now, place = status.time_s, np.array([status.position.x, status.position.y, status.position.z])
        if self.before and now < self.before[0] - self.config.longest_gap_s:
            self.before = None  # its clock has started again
        if self.before and now <= self.before[0]:
            return
        if status.phase in IN_DOCK:
            self._start_together(now, _point(mapper.correction.point(_point(place))), status.yaw + mapper.correction.yaw)
        elif self.start is None and self.known:
            self._go_on(self.known, status.next_step)
        before, self.before, self.wanted = self.before, (now, place), status.next_step
        space = SeenSpace.of(mapper)
        while self.ranges and self.ranges[0][0] <= now:
            time_s, distance = self.ranges.popleft()
            if before is None or time_s < before[0] or now - before[0] > self.config.longest_gap_s:
                continue
            share = (time_s - before[0]) / (now - before[0])
            there = mapper.correction.point(_point(before[1] + share * (place - before[1])))
            if self.tracker.ranged(time_s, _point(there), self.config.drone_sigma_m, distance, space):
                self.believed += 1
            else:
                self.refused += 1

    def _start_together(self, now: float, place: Point, yaw: float) -> None:
        """The drone sits in the dock, so where it is, the dock is."""
        when, own, heading = min(self.lately, key=lambda entry: abs(entry[0] - now), default=(math.inf, place, yaw))
        if abs(when - now) <= self.config.same_moment_s:
            self._start_from(when, own, heading, place, yaw, 0)

    def _start_from(self, time_s: float, own: Point, own_yaw: float, place: Point, yaw: float, first_step: int) -> None:
        """This place in the frame of the operator's own tracker is that place on the map."""
        turn = Correction(math.remainder(yaw - own_yaw, 2 * math.pi))
        self.start = Correction(turn.yaw, _point(np.array(place) - turn.point(own)))
        self.tracker = OperatorTracker(self.tracker.config)
        self.tracker.moved(time_s, place, own_yaw + turn.yaw)
        self.ranges.clear()
        self.known, self.first_step, self.steps = None, first_step, StepsToSend(self.config.steps)

    # ---- when the station starts again in flight

    def remember(self, drone: int) -> Known | None:
        """Where the operator is now, for a station that has to go on from here. drone: the number of its start."""
        where = self.tracker.whereabouts()
        if self.start is None or where is None or not self.lately:
            return None
        time_s, own, own_yaw = self.lately[-1]
        return Known(drone, time_s, own, own_yaw, where.position, where.yaw, where.sigma_m) if time_s == where.time_s else None

    def _go_on(self, known: Known, next_step: int) -> None:
        """The operator's own tracker went on while the station was gone. Unless it has started again as well, which would show in a jump."""
        if not self.lately:
            return
        time_s, own, _ = self.lately[-1]
        seconds, fastest = time_s - known.time_s, self.tracker.config.fastest_m_s
        if not 0 <= seconds <= self.config.away_s or math.dist(own, known.own) > self.tracker.config.jump_m + fastest * seconds:
            self.known = None
            return
        self._start_from(known.time_s, known.own, known.own_yaw, known.place, known.yaw, next_step)
        self.tracker.unsure(known.sigma_m + self.config.away_sigma_m, self.config.away_sigma_turn)

    # ---- what the drone and the commander want to know

    def home(self) -> Point | None:
        """Where the empty dock is, on the map."""
        where = self.tracker.whereabouts() if self.start else None
        return where.position if where else None

    def for_drone(self, mapper: Mapper, next_step: int) -> Any:
        """A link_pb2.Operator in the drone's own frame, or nothing while nobody knows where the operator is.

        next_step: the number of the next step that the drone needs. 0 while it cannot be heard: then what it last said counts."""
        where, fix = self.tracker.whereabouts() if self.start else None, mapper.correction
        if where is None:
            return None
        out = link_pb2.Operator(time_s=where.time_s, yaw=math.remainder(where.yaw - fix.yaw, 2 * math.pi), sigma_m=where.sigma_m, standing=where.standing)
        _fill(out.position, fix.back(where.position))
        _fill(out.velocity, fix.back(_point(np.array(where.velocity) + np.array(fix.shift))))
        trail = [(self.first_step + number, place) for number, place in self.tracker.trail()]
        steps = self.steps.choose(self.before[0] if self.before else -math.inf, trail, max(next_step, self.wanted))
        if steps:
            out.first_step = steps[0][0]
            for _, place in steps:
                _fill(out.steps.add(), fix.back(place))
        return out

    def _look(self, message: Any, at: Point, yaw: float, mapper: Mapper) -> None:
        assert mapper.aligner
        camera = self.config.picture
        try:
            depth = unpacked(link_pb2.Scan(packed=message.packed), camera)
        except BrokenStream:
            return
        if depth.size != camera.width * camera.height:
            return
        half = yaw / 2
        scan = Scan(0, message.time_s, at, (math.cos(half), 0.0, 0.0, math.sin(half)), without_echoes(depth.reshape(camera.height, camera.width)))
        points, normals = surface(scan, camera)
        if len(points) and self.tracker.saw(points, normals, mapper.aligner.surfaces, SeenSpace.of(mapper)):
            self.pictures += 1


def _point(v: np.ndarray) -> Point:
    return float(v[0]), float(v[1]), float(v[2])


def _fill(out: Any, v: np.ndarray) -> None:
    out.x, out.y, out.z = float(v[0]), float(v[1]), float(v[2])
