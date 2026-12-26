"""Runs a mission from the station: launch, scout, come home. Turns the scout's choices into requests to the drone.

Pure logic. It is told the time and the drone's newest status, and answers with the next request, if there is one. The
drone has the last word: it may refuse, and goes home by itself when the battery or the link demands it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Protocol

from station.exploring.scout import Point, Scout, View
from station.mapping.mapper import Mapper
from station.mapping.scan import Scan

IN_FLIGHT = ("climbing", "idle", "going", "returning", "following", "docking", "holding", "backing_out")
HOMEWARD = ("returning", "following")
MEETING = ("returning", "following", "docking")  # it needs to know where the operator is right now
OVER = ("landing", "done", "aborted")
HOVER_M = 1.0  # above the takeoff point: where the drone starts and ends, unless it is known where the operator is


class Kind(Enum):
    """As in interfaces/link.proto."""

    LAUNCH = 0
    GO_TO = 1
    GO_HOME = 2
    LAND = 3
    RESUME = 4
    HEARTBEAT = 5


class Position(Protocol):
    x: float
    y: float
    z: float


class Status(Protocol):
    """What the commander reads from the drone's status, see interfaces/link.proto."""

    phase: str
    goal_result: str
    home_cause: str
    request_id: int
    accepted: bool
    seconds_left: float
    way_home_m: float
    position: Position


@dataclass(frozen=True)
class Request:
    id: int
    kind: Kind
    goal: Point | None = None     # in the drone's own frame
    yaw: float | None = None


class Aim(Enum):
    NOTHING = "nothing"
    SCOUT = "scout"
    COME_HOME = "come_home"


@dataclass(frozen=True)
class CommanderConfig:
    answer_s: float = 1.5           # a request without an answer is asked again after this long. The radio repeats it much more often
    rethink_s: float = 1.0          # look for a better goal this often while flying to one
    settle_s: float = 0.4           # after arriving, wait for the pictures of the new view
    turns: int = 3                  # with nothing worth flying to, turn on the spot so many times, once around. Still nothing: explored
    most_resumes: int = 5           # after a lost link
    least_resume_s: float = 30.0    # with less than this to spare it is not worth turning around again


@dataclass
class Commander:
    mapper: Mapper
    scout: Scout = field(default_factory=Scout)
    config: CommanderConfig = field(default_factory=CommanderConfig)
    aim: Aim = Aim.NOTHING
    outcome: str = ""               # why scouting ended
    goals: int = 0
    home: Point = (0.0, 0.0, HOVER_M)  # on the map. Moves with the operator
    first_id: int = 0               # the drone ignores requests older than the newest it knows, also after the station was restarted
    _last_id: int = 0
    _waiting: Request | None = None
    _sent_s: float = -math.inf
    _goal_id: int = 0
    _thought_s: float = -math.inf
    _idle_since: float | None = None
    _turned: int = 0                # on the spot, since there was last something worth flying to
    _yaw: float = 0.0               # of the newest picture, on the map
    _resumes: int = 0
    _coming: bool = False           # home, as the drone last said
    _overrule: bool = False         # the operator has recalled the drone, and it has not been asked yet

    def __post_init__(self) -> None:
        self._last_id = self.first_id

    def start_scouting(self) -> None:
        self.aim, self.outcome, self._turned, self._resumes = Aim.SCOUT, "", 0, 0

    def forget_the_map(self) -> None:
        """The drone starts again from another place. What it was asked before means nothing there."""
        self.mapper, self.scout, self._waiting, self._idle_since = Mapper(self.mapper.config, self.mapper.camera), Scout(self.scout.config), None, None

    def recall(self) -> None:
        """Overrides everything else, including a request that is still on its way."""
        self.aim, self.outcome, self._waiting, self._overrule = Aim.COME_HOME, self.outcome or "recalled", None, True

    def take(self, scan: Scan) -> int:
        """A new picture from the drone. Returns how many cells of the map changed."""
        cells = self.mapper.add(scan)
        w, x, y, z = scan.attitude
        yaw, at = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), self.mapper.correction.point(scan.position)
        self._yaw = yaw + self.mapper.correction.yaw
        self.scout.looked(self.mapper, (float(at[0]), float(at[1]), float(at[2])), self._yaw)
        return cells

    def step(self, now_s: float, status: Status | None, behind: bool = False) -> Request | None:
        """What to ask the drone for now, if anything. behind: many scans are not on the map yet, so it is too early to choose a goal.

        Nothing else waits for the map, least of all RECALL.
        """
        if self.aim is Aim.NOTHING:
            return None
        if status is None:  # the drone cannot be heard, but it may still hear us
            if self._waiting and self._waiting.kind not in (Kind.GO_HOME, Kind.LAND):
                self._waiting = None  # the radio has dropped it too. After the gap there may be a better goal
            return self._come_home(now_s, True) if self.aim is Aim.COME_HOME and self._waiting is None else None
        self._coming = status.home_cause != "none"
        self._last_id = max(self._last_id, status.request_id)  # after a restart, go on counting where the last station stopped
        if status.phase in OVER:
            self.outcome = self.outcome or (f"the drone came home: {status.home_cause}" if status.home_cause != "none" else "the drone landed")
            self.aim = Aim.NOTHING
            return None
        if self._waiting:
            if status.request_id < self._waiting.id:
                return self._again(now_s)
            self._answered(self._waiting, status.accepted)
        if self.aim is Aim.COME_HOME:
            return self._come_home(now_s, status.phase in IN_FLIGHT)
        return self._scout(now_s, status, behind)

    def _come_home(self, now_s: float, flying: bool) -> Request | None:
        """Asks even a drone that is on its way already, if the operator has just said so: an older request may still be on the air."""
        if not self._overrule and (self._coming or not flying):
            return None
        self._overrule = False
        return self._ask(now_s, Kind.GO_HOME)

    def _scout(self, now_s: float, status: Status, behind: bool) -> Request | None:
        if status.phase == "wait_estimate":
            return self._ask(now_s, Kind.LAUNCH) if now_s - self._sent_s > self.config.answer_s else None
        if status.home_cause == "link_lost" and status.phase in HOMEWARD:
            if self._resumes >= self.config.most_resumes or status.seconds_left < self.config.least_resume_s:
                return None
            self._resumes += 1
            return self._ask(now_s, Kind.RESUME)
        if status.home_cause != "none" or status.phase not in ("idle", "going"):
            self._idle_since = None
            return None
        if behind:
            return None
        if status.phase == "idle":
            return self._next_goal(now_s, status)
        self._idle_since = None
        return self._better_goal(now_s, status)

    def _next_goal(self, now_s: float, status: Status) -> Request | None:
        if self._idle_since is None:
            self._idle_since = now_s
            if self.scout.goal and status.goal_result in ("unreachable", "interrupted"):
                self.scout.goal_failed()
            else:
                self.scout.goal_reached()
        if now_s - self._idle_since < self.config.settle_s or now_s - self._thought_s < self.config.settle_s:
            return None
        view = self._think(now_s, status)
        if view:
            self._turned = 0
            return self._go_to(now_s, view)
        if self._turned < self.config.turns:
            self._turned += 1
            here = self._place(status)
            return self._go_to(now_s, View(here, self._yaw + 2 * math.pi / self.config.turns, 0.0, 0.0, 0.0))
        self.aim, self.outcome = Aim.COME_HOME, "explored"
        return self._ask(now_s, Kind.GO_HOME)

    def _better_goal(self, now_s: float, status: Status) -> Request | None:
        if now_s - self._thought_s < self.config.rethink_s:
            return None
        before = self.scout.goal
        view = self._think(now_s, status)
        if view is None or view is before:
            self.scout.goal = before
            return None
        return self._go_to(now_s, view)

    def _think(self, now_s: float, status: Status) -> View | None:
        self._thought_s = now_s
        return self.scout.choose(self.mapper, self._place(status), self.home, status.seconds_left, status.way_home_m)

    def _place(self, status: Status) -> Point:
        """Where the drone is on the map."""
        p = status.position
        x, y, z = self.mapper.correction.point((p.x, p.y, p.z)).tolist()
        return x, y, z

    def _go_to(self, now_s: float, view: View) -> Request:
        fix = self.mapper.correction
        x, y, z = fix.back(view.place).tolist()
        self.goals += 1
        return self._ask(now_s, Kind.GO_TO, (x, y, z), math.remainder(view.yaw - fix.yaw, 2 * math.pi))

    def _ask(self, now_s: float, kind: Kind, goal: Point | None = None, yaw: float | None = None) -> Request:
        self._last_id += 1
        self._waiting, self._sent_s = Request(self._last_id, kind, goal, yaw), now_s
        return self._waiting

    def _again(self, now_s: float) -> Request | None:
        assert self._waiting
        if now_s - self._sent_s < self.config.answer_s:
            return None
        self._sent_s = now_s  # with the same number: the answer to the first one may be on its way, and the drone must not start again
        return self._waiting

    def _answered(self, request: Request, accepted: bool) -> None:
        self._waiting = None
        if request.kind is Kind.GO_TO and not accepted:
            self.scout.goal = None
