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
    HOVER = "hover"          # take off and wait
    SCOUT = "scout"
    PEEK = "peek"            # one look behind the next opening, then home
    COME_HOME = "come_home"


@dataclass(frozen=True)
class CommanderConfig:
    answer_s: float = 1.5           # a request without an answer is asked again after this long. The radio repeats it much more often
    rethink_s: float = 1.0          # look for a better goal this often while flying to one
    settle_s: float = 0.4           # after arriving, wait for the pictures of the new view
    turns: int = 3                  # with nothing worth flying to, turn on the spot so many times, once around. Still nothing: explored
    most_resumes: int = 5           # after a lost link
    peek_m: float = 3.0             # a peek goes no further than this, all the way to the place behind the opening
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
    _peek_id: int = 0               # the request that sends it through the opening
    _peeked: bool = False           # the drone has said yes to that
    _by_hand: bool = True           # the operator has pressed the button. False: nobody did, the station was started like this
    _overrule: bool = False         # the operator has recalled the drone, and it has not been asked yet

    def __post_init__(self) -> None:
        self._last_id = self.first_id

    def start_scouting(self, by_hand: bool = True) -> None:
        """by_hand: the operator wants it now, and that also calls off a RECALL. A station that begins with it by itself must not do so: it
        may have been started again in flight, after the RECALL."""
        self._start(Aim.SCOUT, by_hand)

    def launch(self) -> None:
        self._start(Aim.HOVER)

    def peek(self) -> None:
        """Through the next opening, look all the way round, and straight back."""
        self._start(Aim.PEEK)

    def _start(self, aim: Aim, by_hand: bool = True) -> None:
        """Also calls off a RECALL: the drone turns round again, unless it has a reason of its own to come home."""
        self.aim, self.outcome, self._turned, self._resumes, self._overrule, self._by_hand = aim, "", 0, 0, False, by_hand
        self._peek_id, self._peeked = 0, False
        if self._waiting and self._waiting.kind is Kind.GO_HOME:
            self._waiting = None

    def forget_the_map(self) -> None:
        """The drone starts again from another place. What it was asked before means nothing there."""
        self.mapper, self.scout, self._waiting, self._idle_since = Mapper(self.mapper.config, self.mapper.camera), Scout(self.scout.config), None, None
        self._peek_id, self._peeked = 0, False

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
        if self._peek_id and status.request_id == self._peek_id:  # also if the answer comes after a gap, when nothing waits for it any more
            self._peek_id, self._peeked = 0, status.accepted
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
        if status.phase in HOMEWARD and (status.home_cause == "link_lost" or (status.home_cause == "asked" and self._by_hand)):
            if self._resumes >= self.config.most_resumes or status.seconds_left < self.config.least_resume_s:
                return None
            self._resumes += 1
            return self._ask(now_s, Kind.RESUME)
        if status.home_cause != "none" or status.phase not in ("idle", "going"):
            self._idle_since = None
            return None
        if behind or self.aim is Aim.HOVER:
            return None
        if status.phase == "idle":
            return self._next_goal(now_s, status)
        self._idle_since = None
        return self._better_goal(now_s, status) if self.aim is Aim.SCOUT else self._peek_at_once(now_s, status)

    def _next_goal(self, now_s: float, status: Status) -> Request | None:
        if self._idle_since is None:
            self._idle_since = now_s
            if self.scout.goal and status.goal_result in ("unreachable", "interrupted"):
                self.scout.goal_failed()
                self._peek_id, self._peeked = 0, False  # through another opening, then
            else:
                self.scout.goal_reached()
        if now_s - self._idle_since < self.config.settle_s or now_s - self._thought_s < self.config.settle_s:
            return None
        view = None if self._peeked else self._think(now_s, status)
        if view:
            self._turned = 0
            return self._go_to(now_s, view)
        if self._turned < self.config.turns:
            self._turned += 1
            here = self._place(status)
            return self._go_to(now_s, View(here, self._yaw + 2 * math.pi / self.config.turns, 0.0, 0.0, 0.0))
        self.outcome = "explored" if self.aim is Aim.SCOUT else "looked" if self._peeked else "found no opening"
        self.aim = Aim.COME_HOME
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

    def _peek_at_once(self, now_s: float, status: Status) -> Request | None:
        """PEEK was pressed while the drone flies to somewhere further off. If it knows no opening here, it gets there first."""
        if self._peeked or now_s - self._thought_s < self.config.rethink_s:
            return None
        before = self.scout.goal
        view = self._think(now_s, status)
        if view is None:
            self.scout.goal = before
            return None
        self._turned = 0
        return self._go_to(now_s, view)

    def _think(self, now_s: float, status: Status) -> View | None:
        self._thought_s = now_s
        here, battery = self._place(status), (status.seconds_left, status.way_home_m)
        if self.aim is Aim.PEEK:
            return self.scout.behind_next_opening(self.mapper, here, self._yaw, self.home, *battery, self.config.peek_m)
        return self.scout.choose(self.mapper, here, self.home, *battery)

    def _place(self, status: Status) -> Point:
        """Where the drone is on the map."""
        p = status.position
        x, y, z = self.mapper.correction.point((p.x, p.y, p.z)).tolist()
        return x, y, z

    def _go_to(self, now_s: float, view: View) -> Request:
        fix = self.mapper.correction
        x, y, z = fix.back(view.place).tolist()
        self.goals += 1
        request = self._ask(now_s, Kind.GO_TO, (x, y, z), math.remainder(view.yaw - fix.yaw, 2 * math.pi))
        if self.aim is Aim.PEEK and view is self.scout.goal:  # and not a turn on the spot
            self._peek_id = request.id
        return request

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
