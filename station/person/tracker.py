"""Where the operator is on the station's map, from their own tracker, radio ranges to the drone, and depth pictures from their chest.

Pure logic. It is told the time with every measurement. All places of the operator are those of the dock on their chest, see
docs/moving_operator.md.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from station.mapping.aligner import Surfaces
from station.mapping.aligner import _yaw_matrix as yaw_matrix
from station.person.frame import KNOWN, TURN, Frame, FrameConfig
from station.person.picture import PictureConfig, height_off, lay_over
from station.person.space import SeenSpace, SightConfig, walls_between
from station.person.standing import Standing, StandingConfig
from station.person.trail import Trail, TrailConfig, Vec3


@dataclass(frozen=True)
class PersonConfig:
    frame: FrameConfig = field(default_factory=FrameConfig)
    picture: PictureConfig = field(default_factory=PictureConfig)
    sight: SightConfig = field(default_factory=SightConfig)
    standing: StandingConfig = field(default_factory=StandingConfig)
    trail: TrailConfig = field(default_factory=TrailConfig)
    antenna: Vec3 = (0.0, 0.0, 0.0)  # of the station's radio, seen from the dock (not known yet)
    remember_s: float = 5.0          # ranges may come so late
    ahead_s: float = 0.3             # or so much earlier than the tracker's next message
    turn_counts: float = math.radians(5)  # less is swaying, and not turning
    floor_sigma_m: float = 0.1       # how even the floor of a storey is in a damaged building, map included (guess)
    least_sigma_m: float = 0.08      # the map is bent a little (walls are within 15 cm, see D41), and nothing here can show that
    speed_over_s: float = 0.4        # the speed is measured over this long. Shorter is noisier, longer lags behind
    fastest_m_s: float = 5.0         # nobody walks faster. If the tracker says so, it has lost its place and started again,
    jump_m: float = 0.3              # and steps shorter than this are never taken for that
    jump_sigma_m: float = 0.5        # how far the operator may have come meanwhile
    jump_sigma_turn: float = math.radians(5)


@dataclass(frozen=True)
class Whereabouts:
    """On the station's map."""

    time_s: float
    position: Vec3    # of the dock
    yaw: float        # the way the chest faces
    velocity: Vec3
    sigma_m: float    # how far off the place typically is, level (root mean square). In 90% of the time the truth is within twice that
    standing: bool


@dataclass(frozen=True)
class _Step:
    time_s: float
    own: np.ndarray
    yaw: float


class OperatorTracker:
    def __init__(self, config: PersonConfig | None = None) -> None:
        self.config = config or PersonConfig()
        self.steps: deque[_Step] = deque()  # the last seconds, in the operator's own frame
        self.frame: Frame | None = None
        self.places: Trail | None = None
        self.standing = Standing(self.config.standing)
        self.pictured: _Step | None = None  # when the last picture lay on the map
        self.levelled: _Step | None = None  # and when one last said how high the operator stands
        self.facing = 0.0                   # in the operator's own frame, since the last turn that counted

    def moved(self, time_s: float, position: Vec3, yaw: float) -> bool:
        """From the operator's own tracker, in its own frame. The first place has to be in the map's frame too: the drone is in the dock then.
        False: that makes no sense, or it is older than the last one."""
        own = np.array(position, dtype=float)
        if not (math.isfinite(time_s) and math.isfinite(yaw) and np.all(np.isfinite(own))) or (self.steps and time_s <= self.steps[-1].time_s):
            return False
        step = _Step(time_s, own, yaw)
        if self.frame is None or self.places is None:
            self.frame = Frame(own, self.config.frame)
            self.places = Trail(own, *self.frame.now, self.config.trail)
            self.facing = yaw
        elif self._jumped(self.steps[-1], step):
            self._new_frame(self.frame, self.places, self.steps[-1], step)
        else:
            self._walk(self.frame, self.places, own, time_s - self.steps[-1].time_s, self._turned(yaw))
        self.steps.append(step)
        while self.steps[0].time_s < time_s - self.config.remember_s:
            self.steps.popleft()
        self.standing.moved(time_s, own, yaw)
        return True

    def unsure(self, metres: float, radians: float) -> None:
        """The operator may be so much further from where they were thought to be."""
        if self.frame and self.places:
            self._widen(self.frame, self.places, metres, radians)

    def ranged(self, time_s: float, drone: Vec3, drone_sigma_m: float, distance_m: float, space: SeenSpace | None = None) -> bool:
        """A radio range to the drone, which is at this place on the map, typically so far off in every direction. False: not believed.

        space is what the drone has mapped, which shows the walls in between. Ranges that follow each other quickly have the same errors,
        so only about four in a second are used. The others get True."""
        step, place = self._at(time_s), np.array(drone, dtype=float)
        if step is None or self.frame is None or self.places is None:
            return False
        if not (np.all(np.isfinite(place)) and math.isfinite(distance_m) and math.isfinite(drone_sigma_m) and distance_m >= 0):
            return False
        if self.frame.too_soon(time_s):
            return True
        antenna = step.own + yaw_matrix(step.yaw) @ np.array(self.config.antenna)
        kinds = walls_between(space, self.frame.place(antenna), self._sigma(self.frame), place, self.config.sight) if space else None
        believed = self.frame.ranged(time_s, antenna, step.yaw, place, drone_sigma_m, distance_m, kinds)
        if self.frame.lost:
            self._widen(self.frame, self.places, self.config.frame.lost_m, self.config.frame.lost_turn)
            self.frame.refused = 0.0
        return believed

    def saw(self, points: np.ndarray, normals: np.ndarray, surfaces: Surfaces, space: SeenSpace | None = None) -> bool:
        """A depth picture from the operator's chest, as station.mapping.scan.surface returns it for the pose in the operator's own frame.
        surfaces is what the drone has mapped (Mapper.aligner.surfaces), and space where it has looked at all. False: it did not clearly fit."""
        if self.frame is None:
            return False
        c, (state, spread) = self.config.picture, self.frame.now
        fit = lay_over(points, normals, self.steps[-1].own, self.frame.anchor, state, spread, surfaces, c, space)
        if fit is None:
            self._stand_on_the_floor(self.frame, points, normals, surfaces)
            return False
        # Pictures taken close to each other see the same error of the map, so together they say hardly more than one.
        here = self.steps[-1]
        same = math.exp(-float(np.linalg.norm(here.own - self.pictured.own)) / c.map_same_m) if self.pictured else 0.0
        repeated = (1 + same) / max(1 - same, 1e-3)
        off = np.diag([c.map_sigma_m**2] * 3 + [c.map_sigma_turn**2]) * repeated
        damp = np.linalg.inv(np.eye(KNOWN) + fit.facts @ off)
        self.frame.fitted(fit.state, damp @ fit.facts, damp @ fit.pull)
        self.pictured = self.levelled = here
        return True

    def _stand_on_the_floor(self, frame: Frame, points: np.ndarray, normals: np.ndarray, surfaces: Surfaces) -> None:
        """A picture that shows no place still shows the floor. Once every few metres, because neighbouring ones have the same error."""
        c, here, state = self.config.picture, self.steps[-1], frame.now[0]
        if self.levelled and np.linalg.norm(here.own - self.levelled.own) < c.map_same_m:
            return
        off = height_off(points, normals, frame.anchor, state, surfaces, c)
        if off is not None:
            frame.fitted(state - [0.0, 0.0, off, 0.0], np.diag([0.0, 0.0, 1 / self.config.floor_sigma_m**2, 0.0]), np.zeros(KNOWN))
            self.levelled = here

    def whereabouts(self) -> Whereabouts | None:
        if self.frame is None:
            return None
        now, state = self.steps[-1], self.frame.now[0]
        at, turn = self.frame.place(now.own), state[TURN]
        speed = yaw_matrix(turn) @ self._own_speed()
        return Whereabouts(now.time_s, _tuple(at), math.remainder(now.yaw + turn, 2 * math.pi), _tuple(speed),
                           math.hypot(math.sqrt(2) * self._sigma(self.frame), self.config.least_sigma_m), self.standing.still)

    def trail(self) -> list[tuple[int, Vec3]]:
        """Where the operator walked, a place every 0.5 m with its running number, the oldest first. Places are corrected later on."""
        if self.frame is None or self.places is None:
            return []
        return self.places.all(self.frame.now[0])

    @staticmethod
    def _sigma(frame: Frame) -> float:
        """Level, one standard deviation in every direction."""
        spread = frame.now[1]
        return math.sqrt((spread[0, 0] + spread[1, 1]) / 2)

    def _turned(self, yaw: float) -> float:
        """By how much the operator has turned since it was last asked, without counting sway."""
        turned = math.remainder(yaw - self.facing, 2 * math.pi)
        if abs(turned) < self.config.turn_counts:
            return 0.0
        self.facing = yaw
        return turned

    def _walk(self, frame: Frame, places: Trail, own: np.ndarray, seconds: float, turned: float = 0.0) -> None:
        anchor, due = frame.anchor, places.due(own)
        if (walked := frame.walk(own, seconds, due, turned)) is not None:
            places.walked(own - anchor, *walked)
            if due:
                places.reached(own, *frame.now)

    def _jumped(self, before: _Step, now: _Step) -> bool:
        far = float(np.linalg.norm(now.own - before.own))
        return far > max(self.config.jump_m, self.config.fastest_m_s * (now.time_s - before.time_s))

    def _new_frame(self, frame: Frame, places: Trail, before: _Step, now: _Step) -> None:
        self._walk(frame, places, before.own, 0.0)
        turned = math.remainder(now.yaw - before.yaw, 2 * math.pi)
        places.jumped(now.own - frame.anchor, turned)
        frame.jump(now.own, turned)
        self.facing = now.yaw
        self._widen(frame, places, self.config.jump_sigma_m, self.config.jump_sigma_turn)
        self.steps.clear()
        self.standing.start_again()

    @staticmethod
    def _widen(frame: Frame, places: Trail, metres: float, radians: float) -> None:
        places.widened(frame.widen(metres, radians))

    def _at(self, time_s: float) -> _Step | None:
        """Where the operator was at that time, in their own frame."""
        if not self.steps or not self.steps[0].time_s <= time_s <= self.steps[-1].time_s + self.config.ahead_s:
            return None
        later = self.steps[-1]
        for step in reversed(self.steps):
            if step.time_s <= time_s:
                part = (time_s - step.time_s) / (later.time_s - step.time_s) if later is not step else 0.0
                return _Step(time_s, step.own + part * (later.own - step.own), step.yaw + part * math.remainder(later.yaw - step.yaw, 2 * math.pi))
            later = step
        return None

    def _own_speed(self) -> np.ndarray:
        """Slope of a straight line through the last places."""
        recent = [s for s in self.steps if s.time_s >= self.steps[-1].time_s - self.config.speed_over_s]
        if len(recent) < 2:
            return np.zeros(3)
        times = np.array([s.time_s for s in recent])
        times -= times.mean()
        return times @ np.array([s.own for s in recent]) / (times @ times)


def _tuple(v: np.ndarray) -> Vec3:
    return float(v[0]), float(v[1]), float(v[2])
