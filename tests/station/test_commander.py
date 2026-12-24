"""The station's mission logic against a made-up drone."""

from __future__ import annotations

from dataclasses import dataclass, field
from types import SimpleNamespace

from station.commander import Aim, Commander, Kind, Request
from station.exploring.scout import Point, Scout, View
from station.mapping.mapper import Mapper


@dataclass
class FixedViews(Scout):
    """Hands out a fixed list of goals."""

    views: list[View] = field(default_factory=list)
    failed: int = 0

    def choose(self, mapper: Mapper, drone: Point, home: Point, seconds_left: float, way_home_m: float) -> View | None:
        self.goal = self.views[0] if self.views else None
        return self.goal

    def goal_failed(self) -> None:
        self.failed += 1
        super().goal_failed()


def view(x: float) -> View:
    return View((x, 0.0, 1.0), 0.5, 10.0, abs(x), abs(x))


@dataclass
class Drone:
    """Accepts everything, unless told otherwise."""

    phase: str = "wait_estimate"
    goal_result: str = "none"
    home_cause: str = "none"
    request_id: int = 0
    accepted: bool = True
    seconds_left: float = 200.0
    way_home_m: float = 0.0
    position: SimpleNamespace = field(default_factory=lambda: SimpleNamespace(x=0.0, y=0.0, z=1.0))

    def answer(self, request: Request, phase: str) -> None:
        self.request_id, self.phase = request.id, phase


def flying(views: list[View]) -> tuple[Commander, Drone]:
    commander, drone = Commander(Mapper(), FixedViews(views=views)), Drone()
    commander.start_scouting()
    launch = commander.step(0.0, drone)
    assert launch and launch.kind is Kind.LAUNCH
    drone.answer(launch, "idle")
    return commander, drone


def until_asked(commander: Commander, drone: Drone, start_s: float, limit_s: float = 5.0) -> tuple[float, Request]:
    for i in range(int(limit_s / 0.1)):
        request = commander.step(start_s + 0.1 * i, drone)
        if request:
            return start_s + 0.1 * i, request
    raise AssertionError("it asked for nothing")


def test_goes_from_goal_to_goal_and_home_when_nothing_is_left() -> None:
    commander, drone = flying([view(2.0)])
    now, request = until_asked(commander, drone, 1.0)
    assert request.kind is Kind.GO_TO and request.goal == (2.0, 0.0, 1.0) and request.yaw == 0.5
    drone.answer(request, "going")
    assert commander.step(now + 0.1, drone) is None
    drone.phase, drone.goal_result = "idle", "reached"
    commander.scout.views = []  # type: ignore[attr-defined]
    for _ in range(3):  # it first looks all the way round, without leaving the spot
        now, request = until_asked(commander, drone, now + 5)
        assert request.kind is Kind.GO_TO and request.goal == (0.0, 0.0, 1.0) and request.yaw and abs(request.yaw) > 2
        drone.answer(request, "going")
        drone.phase = "going"
        assert commander.step(now + 0.1, drone) is None
        drone.phase = "idle"
    _, request = until_asked(commander, drone, now + 5)
    assert request.kind is Kind.GO_HOME and commander.outcome == "explored"


def test_an_unanswered_request_is_repeated_with_a_new_number() -> None:
    commander, drone = flying([view(2.0)])
    now, first = until_asked(commander, drone, 1.0)
    assert commander.step(now + 0.5, drone) is None
    again = commander.step(now + 2.0, drone)
    assert again and again.kind is Kind.GO_TO and again.goal == first.goal and again.id > first.id


def test_recall_overrides_a_request_that_is_still_open() -> None:
    commander, drone = flying([view(2.0)])
    now, _ = until_asked(commander, drone, 1.0)
    commander.recall()
    request = commander.step(now + 0.1, drone)
    assert request and request.kind is Kind.GO_HOME and commander.outcome == "recalled"
    drone.answer(request, "returning")
    drone.home_cause = "asked"
    assert commander.step(now + 5, drone) is None


def test_a_restarted_station_is_not_mistaken_for_old_requests() -> None:
    commander = Commander(Mapper(), FixedViews())
    commander.recall()
    request = commander.step(0.0, Drone(phase="going", request_id=17))
    assert request and request.kind is Kind.GO_HOME and request.id == 18


def test_places_out_of_reach_are_given_up() -> None:
    commander, drone = flying([view(2.0)])
    now, request = until_asked(commander, drone, 1.0)
    drone.answer(request, "going")
    commander.step(now + 0.1, drone)
    drone.phase, drone.goal_result = "idle", "unreachable"
    until_asked(commander, drone, now + 1)
    assert commander.scout.failed == 1 and commander.scout.banned == [(2.0, 0.0, 1.0)]  # type: ignore[attr-defined]


def test_never_argues_with_the_battery_but_carries_on_after_a_lost_link() -> None:
    commander, drone = flying([view(2.0)])
    now, request = until_asked(commander, drone, 1.0)
    drone.answer(request, "returning")
    drone.home_cause = "battery"
    assert all(commander.step(now + 0.1 * i, drone) is None for i in range(50))
    drone.home_cause = "link_lost"
    _, request = until_asked(commander, drone, now + 6)
    assert request.kind is Kind.RESUME
    drone.answer(request, "idle")
    drone.home_cause = "none"
    _, request = until_asked(commander, drone, now + 9)
    assert request.kind is Kind.GO_TO


def test_a_lost_link_with_little_battery_left_is_the_end() -> None:
    commander, drone = flying([view(2.0)])
    drone.phase, drone.home_cause, drone.seconds_left = "returning", "link_lost", 10.0
    assert all(commander.step(1.0 + 0.1 * i, drone) is None for i in range(50))
    drone.phase = "done"
    commander.step(9.0, drone)
    assert commander.aim is Aim.NOTHING and commander.outcome == "the drone came home: link_lost"


def test_without_a_status_it_stays_quiet() -> None:
    commander = Commander(Mapper(), FixedViews())
    assert commander.step(0.0, Drone()) is None  # nobody asked for anything yet
    commander.start_scouting()
    assert commander.step(0.0, None) is None
