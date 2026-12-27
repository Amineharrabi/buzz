"""Between the phone and the commander: turns button presses into orders, watches how the drone answers, and draws the View.

Pure logic, on the station's thread. It is told about every scan, request and status, and asks for nothing.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from typing import Any, Protocol

from station.commander import IN_FLIGHT, OVER, Aim, Kind, Request
from station.mapping.mapper import Mapper
from station.mapping.scan import Scan
from station.phone.view import Answer, Battery, Button, Drone, Marker, Mission, Operator, Press, Progress, View, still, storey_at

FOUND_NOTHING = "found no opening"  # an outcome of the commander
STEP_M = 0.3        # between two points of the trail
NO_ANSWER_S = 6.0   # then a press is given up. RECALL never is
ON_THE_GROUND_S = 2.0  # a launch may still be on its way to the drone. After this long a RECALL has nothing to call back
# What the station asks the drone for because of a button. The first one that is answered is the answer to the press.
LEADS_TO = {
    Button.LAUNCH: (Kind.LAUNCH,),
    Button.SCOUT: (Kind.LAUNCH, Kind.GO_TO, Kind.RESUME),
    Button.PEEK: (Kind.LAUNCH, Kind.GO_TO),
    Button.RECALL: (Kind.GO_HOME,),
}
STATES = {
    "wait_estimate": "docked", "arming": "launching", "climbing": "launching", "idle": "hovering", "going": "flying", "returning": "coming_home",
    "following": "beside_you", "docking": "docking",
    "holding": "vision_lost", "backing_out": "vision_lost", "landing": "landing", "done": "landed", "aborted": "landed",
}
NEEDS_A_REASON = ("coming_home", "landing", "landed", "back")


class Commander(Protocol):
    """All that is read from station/commander.py."""

    mapper: Mapper
    aim: Aim
    outcome: str


@dataclass
class _Open:
    """A press without an answer."""

    press: Press
    since_s: float
    request_id: int | None = None


class Desk:
    def __init__(self, commander: Commander, orders: Mapping[Button, Callable[[], None]], flight: int = 1) -> None:
        """orders: what to do for each button. A button that is missing is refused."""
        self.commander, self.orders, self.flight = commander, orders, flight
        self.mapper = commander.mapper
        self.trail: list[tuple[float, float, int]] = []
        self.last: tuple[float, float, float] | None = None
        self.answers: dict[Button, Answer] = {}
        self.open: dict[Button, _Open] = {}
        self.operator: Operator | None = None
        self.scouting_already = False  # when a button was last pressed
        self.view = View()

    def take(self, press: Press, now_s: float) -> None:
        """RECALL overrules whatever was pressed before it."""
        order = self.orders.get(press.button)
        if order is None:
            self.answers[press.button] = Answer(press.id, Progress.REFUSED, now_s, "not possible yet")
            return
        if press.button is Button.RECALL:
            self.open.clear()
            self.answers.clear()
        self.scouting_already = self.commander.aim is Aim.SCOUT
        self.answers[press.button] = Answer(press.id, Progress.ASKED, now_s)
        self.open[press.button] = _Open(press, now_s)
        order()

    def sent(self, request: Request) -> None:
        """The station asks the drone for something. It may be the same thing once more, with a new number."""
        for button, waiting in self.open.items():
            if request.kind in LEADS_TO[button]:
                waiting.request_id = request.id

    def _start_over_with_the_map(self) -> None:
        """The commander begins a new map when the drone does. Then the old trail means nothing, and the phone has to forget it all."""
        if self.commander.mapper is not self.mapper:
            self.mapper, self.flight, self.trail, self.last = self.commander.mapper, self.flight + 1, [], None

    def saw(self, scan: Scan) -> None:
        """The trail comes from the scans: after a gap in the link they still arrive in order, so the trail has no gaps."""
        self._start_over_with_the_map()
        x, y, z = self.commander.mapper.correction.point(scan.position).tolist()
        storey = storey_at(self.commander.mapper.layout, z)
        if storey is not None and (self.last is None or math.dist(self.last, (x, y, z)) >= STEP_M):
            self.last = (x, y, z)
            self.trail.append((x, y, storey))

    def look(self, status: Any, connected: bool, heard_s: float | None, now_s: float, markers: tuple[Marker, ...] = ()) -> View:
        """status is the newest one there is, however old. The phone shows how old it is."""
        self._start_over_with_the_map()
        self._settle(status if connected else None, now_s)
        self.view = View(
            self.flight, still(self.commander.mapper.layout), tuple(self.trail), self._drone(status), self.operator, markers,
            Battery(status.charge, status.seconds_left) if status else None, self._mission(status), heard_s, connected,
            tuple(b for b in _can(status) if b in self.orders), dict(self.answers))
        return self.view

    def _settle(self, status: Any, now_s: float) -> None:
        for button, waiting in list(self.open.items()):
            answer = self._answer(button, waiting, status, now_s)
            if answer:
                self.answers[button] = replace(self.answers[button], progress=answer[0], why=answer[1], at_s=now_s)
                del self.open[button]

    def _answer(self, button: Button, waiting: _Open, status: Any, now_s: float) -> tuple[Progress, str] | None:
        if status and waiting.request_id is not None and status.request_id >= waiting.request_id:
            refused = status.request_id == waiting.request_id and not status.accepted
            return (Progress.REFUSED, _reason(status)) if refused else (Progress.CONFIRMED, "")
        if button is Button.RECALL:
            grounded = status and (status.phase in OVER or (status.phase == "wait_estimate" and now_s - waiting.since_s > ON_THE_GROUND_S))
            return (Progress.REFUSED, "landing" if status.phase == "landing" else "not flying") if grounded else None
        if button is Button.PEEK and self.commander.outcome == FOUND_NOTHING:
            return Progress.REFUSED, FOUND_NOTHING
        if button in (Button.SCOUT, Button.PEEK) and status and STATES.get(status.phase) == "launching" and not _called_back(status):
            return Progress.CONFIRMED, ""  # from the dock, too, the launch is the answer. The first goal follows once it hovers
        if button is Button.SCOUT and status and status.phase == "going" and self.scouting_already:
            return Progress.CONFIRMED, ""  # there may be nothing new to ask for
        return (Progress.NO_ANSWER, "") if now_s - waiting.since_s > NO_ANSWER_S else None

    def _drone(self, status: Any) -> Drone | None:
        if not status:
            return None
        mapper, p = self.commander.mapper, status.position
        x, y, z = mapper.correction.point((p.x, p.y, p.z)).tolist()
        return Drone((x, y, z), math.remainder(status.yaw + mapper.correction.yaw, 2 * math.pi), storey_at(mapper.layout, z))

    def _mission(self, status: Any) -> Mission:
        if not status:
            return Mission()
        state = STATES.get(status.phase, "flying")
        if status.phase == "done" and status.dock_phase == "docked":
            state = "back"
        if state == "launching" and _called_back(status):
            state = "coming_home"  # called back during takeoff. It gets clear of the dock before it turns round
        if state in ("hovering", "flying") and self.commander.aim is Aim.SCOUT:
            state = "scouting"
        if state in ("hovering", "flying") and self.commander.aim is Aim.PEEK:
            state = "peeking"
        return Mission(state, self._why(status) if state in NEEDS_A_REASON else "")

    def _why(self, status: Any) -> str:
        """Often it was the station and not the operator that has called the drone back."""
        return self.commander.outcome if status.home_cause == "asked" and self.commander.outcome in ("explored", "looked", FOUND_NOTHING) else _reason(status)


def _called_back(status: Any) -> bool:
    """On its way home, or about to be, whatever the reason."""
    return status.home_cause not in ("", "none")


def _reason(status: Any) -> str:
    """A word the page has a text for, or the drone's own words."""
    return str(status.home_cause) if _called_back(status) else str(status.reason)


def _can(status: Any) -> tuple[Button, ...]:
    if not status:
        return ()
    if status.phase == "wait_estimate":
        return Button.LAUNCH, Button.SCOUT, Button.PEEK
    return (Button.SCOUT, Button.PEEK) if status.phase in IN_FLIGHT else ()
