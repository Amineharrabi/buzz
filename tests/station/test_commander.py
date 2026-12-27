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
        self.goal = next(iter(self.views), None)
        return self.goal

    def behind_next_opening(self, mapper: Mapper, drone: Point, yaw: float, home: Point, seconds_left: float, way_home_m: float, within_m: float) -> View | None:
        self.goal = next((v for v in self.views if v.way_m <= within_m), None)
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


def test_an_unanswered_request_is_repeated_with_the_same_number() -> None:
    commander, drone = flying([view(2.0)])
    now, first = until_asked(commander, drone, 1.0)
    assert commander.step(now + 0.5, drone) is None
    again = commander.step(now + 2.0, drone)
    assert again == first  # or a drone whose answers take long would start again every time
    assert commander.step(now + 2.1, drone) is None
    drone.answer(first, "going")
    assert commander.step(now + 2.2, drone) is None and commander.goals == 1


def test_only_goals_wait_for_the_map() -> None:
    commander, drone = flying([view(2.0)])
    assert all(commander.step(1.0 + 0.1 * i, drone, behind=True) is None for i in range(50))
    commander.recall()
    request = commander.step(6.0, drone, behind=True)
    assert request and request.kind is Kind.GO_HOME


def test_after_a_gap_it_thinks_again_instead_of_repeating_an_old_goal() -> None:
    commander, drone = flying([view(2.0)])
    now, first = until_asked(commander, drone, 1.0)
    assert commander.step(now + 3, None) is None
    commander.scout.views = [view(-1.0)]  # type: ignore[attr-defined]
    _, request = until_asked(commander, drone, now + 20)
    assert request.goal == (-1.0, 0.0, 1.0) and request.id > first.id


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


def test_a_drone_that_cannot_be_heard_is_recalled_all_the_same() -> None:
    commander, drone = flying([view(2.0)])
    now, request = until_asked(commander, drone, 1.0)
    drone.answer(request, "going")
    commander.step(now + 0.1, drone)
    commander.recall()
    request = commander.step(now + 0.2, None)
    assert request and request.kind is Kind.GO_HOME
    assert all(commander.step(now + 0.1 * i, None) is None for i in range(3, 50))  # repeating it is the radio's task
    drone.answer(request, "returning")
    drone.home_cause = "asked"
    assert commander.step(now + 6, drone) is None
    assert commander.step(now + 9, None) is None  # it is on its way, so silence changes nothing


def test_recall_also_overrides_the_request_to_carry_on() -> None:
    commander, drone = flying([view(2.0)])
    drone.phase, drone.home_cause = "returning", "link_lost"
    now, request = until_asked(commander, drone, 1.0)
    assert request.kind is Kind.RESUME
    commander.recall()
    recall = commander.step(now + 0.1, drone)
    assert recall and recall.kind is Kind.GO_HOME and recall.id > request.id
    drone.answer(recall, "returning")
    assert all(commander.step(now + 0.1 * i, drone) is None for i in range(2, 50))


def test_recall_right_after_launch() -> None:
    commander, drone = Commander(Mapper(), FixedViews()), Drone(phase="wait_estimate")
    commander.start_scouting()
    launch = commander.step(0.0, drone)
    assert launch and launch.kind is Kind.LAUNCH
    commander.recall()
    recall = commander.step(0.1, drone)  # takes the place of the launch, which may not have arrived yet
    assert recall and recall.kind is Kind.GO_HOME and recall.id > launch.id
    drone.answer(recall, "arming")       # but it had, and a drone that is not in the air yet cannot fly home
    drone.accepted = False
    assert commander.step(0.2, drone) is None
    drone.phase = "climbing"
    again = commander.step(0.3, drone)
    assert again and again.kind is Kind.GO_HOME and again.id > recall.id


def test_launch_only_takes_off() -> None:
    commander, drone = Commander(Mapper(), FixedViews(views=[view(2.0)])), Drone()
    commander.launch()
    launch = commander.step(0.0, drone)
    assert launch and launch.kind is Kind.LAUNCH
    drone.answer(launch, "idle")
    assert all(commander.step(1.0 + 0.1 * i, drone) is None for i in range(100))
    commander.start_scouting()
    assert until_asked(commander, drone, 20.0)[1].kind is Kind.GO_TO


def peeking(views: list[View]) -> tuple[Commander, Drone]:
    commander, drone = Commander(Mapper(), FixedViews(views=views)), Drone()
    commander.peek()
    launch = commander.step(0.0, drone)
    assert launch and launch.kind is Kind.LAUNCH
    drone.answer(launch, "idle")
    return commander, drone


def looks_round_and_comes_home(commander: Commander, drone: Drone, now: float, x: float) -> None:
    """The drone has just arrived behind the opening."""
    drone.phase, drone.goal_result, drone.position = "idle", "reached", SimpleNamespace(x=x, y=0.0, z=1.0)
    for _ in range(commander.config.turns):
        now, request = until_asked(commander, drone, now + 5)
        assert request.kind is Kind.GO_TO and request.goal == (x, 0.0, 1.0) and request.yaw and abs(request.yaw) > 2
        drone.answer(request, "going")
        assert commander.step(now + 0.1, drone) is None
        drone.phase = "idle"
    assert until_asked(commander, drone, now + 5)[1].kind is Kind.GO_HOME
    assert commander.outcome == "looked"


def test_a_peek_is_one_look_and_straight_back() -> None:
    commander, drone = peeking([view(9.0), view(2.5)])
    now, request = until_asked(commander, drone, 1.0)
    assert request.goal == (2.5, 0.0, 1.0)  # the other one is too far for a peek
    drone.answer(request, "going")
    assert all(commander.step(now + 0.1 * i, drone) is None for i in range(1, 50))  # nothing on the way distracts it
    looks_round_and_comes_home(commander, drone, now + 5, 2.5)


def test_a_peek_that_was_refused_or_lost_has_not_been_done() -> None:
    commander, drone = peeking([view(2.5)])
    now, request = until_asked(commander, drone, 1.0)
    drone.answer(request, "holding")  # the drone could not see well enough at that moment
    drone.accepted = False
    assert commander.step(now + 0.1, drone) is None
    drone.phase, drone.accepted = "idle", True
    drone.request_id = 0              # so that nothing but the answer to a new request counts
    now, again = until_asked(commander, drone, now + 1)
    assert again.goal == (2.5, 0.0, 1.0) and again.id > request.id
    assert commander.step(now + 3, None) is None  # now the radio is silent, and the drone has never heard of it
    now, third = until_asked(commander, drone, now + 10)
    assert third.goal == (2.5, 0.0, 1.0) and third.id > again.id
    drone.answer(third, "going")
    commander.step(now + 0.1, drone)
    looks_round_and_comes_home(commander, drone, now, 2.5)


def test_a_peek_whose_answer_was_lost_is_not_done_twice() -> None:
    commander, drone = peeking([view(2.5)])
    now, request = until_asked(commander, drone, 1.0)
    assert commander.step(now + 3, None) is None  # the drone has heard it, but nobody has heard the drone
    drone.answer(request, "idle")
    looks_round_and_comes_home(commander, drone, now + 10, 2.5)


def test_a_place_out_of_reach_is_no_peek_either() -> None:
    commander, drone = peeking([view(2.5)])
    now, request = until_asked(commander, drone, 1.0)
    drone.answer(request, "going")
    commander.step(now + 0.1, drone)
    drone.phase, drone.goal_result, commander.scout.views = "idle", "unreachable", [view(-2.0)]  # type: ignore[attr-defined]
    assert until_asked(commander, drone, now + 1)[1].goal == (-2.0, 0.0, 1.0)


def test_a_peek_while_the_drone_flies_somewhere_else_begins_at_once() -> None:
    commander, drone = flying([view(9.0)])
    now, far = until_asked(commander, drone, 1.0)
    commander.peek()
    drone.answer(far, "going")
    assert commander.step(now + 0.1, drone) is None and not commander._peeked  # that yes was to the goal of before
    now, still = now + 1.2, commander.step(now + 1.2, drone)
    assert still is None and commander.scout.goal == view(9.0)                 # it knows no opening here, so it flies on
    commander.scout.views = [view(2.5)]  # type: ignore[attr-defined]
    now, request = until_asked(commander, drone, now + 0.1)
    assert drone.phase == "going" and request.goal == (2.5, 0.0, 1.0)
    drone.answer(request, "going")
    assert all(commander.step(now + 0.1 * i, drone) is None for i in range(1, 50))
    looks_round_and_comes_home(commander, drone, now + 5, 2.5)


def test_without_an_opening_it_looks_round_first_and_says_so() -> None:
    commander, drone = peeking([])
    now = 1.0
    for _ in range(commander.config.turns):
        now, request = until_asked(commander, drone, now)
        assert request.goal == (0.0, 0.0, 1.0) and request.yaw and abs(request.yaw) > 2
        drone.answer(request, "going")
        commander.step(now + 0.1, drone)
        drone.phase, drone.goal_result, now = "idle", "reached", now + 5
    assert until_asked(commander, drone, now)[1].kind is Kind.GO_HOME and commander.outcome == "found no opening"


def test_a_station_that_starts_again_does_not_turn_a_recalled_drone_round() -> None:
    """It was started with --scout, and the operator has pressed RECALL since."""
    commander = Commander(Mapper(), FixedViews(views=[view(2.0)]))
    commander.start_scouting(by_hand=False)
    drone = Drone(phase="returning", home_cause="asked", request_id=17)
    assert all(commander.step(0.1 * i, drone) is None for i in range(50))
    drone.home_cause = "link_lost"  # nobody has asked for this
    request = commander.step(6.0, drone)
    assert request and request.kind is Kind.RESUME
    drone.home_cause = "asked"
    drone.answer(request, "returning")
    commander.start_scouting()      # but now somebody wants it
    request = commander.step(7.0, drone)
    assert request and request.kind is Kind.RESUME


def test_scouting_can_go_on_after_a_recall() -> None:
    commander, drone = flying([view(2.0)])
    now, request = until_asked(commander, drone, 1.0)
    drone.answer(request, "going")
    commander.recall()
    home = commander.step(now + 0.1, drone)
    assert home and home.kind is Kind.GO_HOME
    drone.answer(home, "returning")
    drone.home_cause = "asked"
    assert commander.step(now + 0.2, drone) is None
    commander.start_scouting()
    again = commander.step(now + 0.3, drone)
    assert again and again.kind is Kind.RESUME
    drone.home_cause = "battery"  # but not against the drone's own reasons
    drone.answer(again, "returning")
    assert all(commander.step(now + 0.4 + 0.1 * i, drone) is None for i in range(30))
