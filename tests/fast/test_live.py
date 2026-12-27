"""The phone's four buttons, with the drone's own pilot, the real station and a simulated radio in between."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from sim.airframes.spec import load
from sim.fastsim.live import Live
from sim.fastsim.mission import Plan
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample
from station.phone.phone import Phone
from station.phone.view import Button, Progress, Screen

FRAME = load(Path(__file__).parents[2] / "config" / "airframes" / "buzz_100.toml")
SCENE = make_world(sample(0)).scene


class Hand:
    """Presses buttons at given times, and remembers what the page showed."""

    def __init__(self, presses: dict[float, Button]) -> None:
        self.presses = dict(presses)
        self.states: list[str] = []
        self.whys: set[str] = set()
        self.confirmed: set[Button] = set()
        self.pictures: list[tuple[float, bytes]] = []
        self.farthest_m = 0.0
        self.at: dict[str, float] = {}

    def __call__(self, live: Live, now: float) -> None:
        for due in [t for t in self.presses if t <= now]:
            live.press(self.presses.pop(due))
        view, picture = live.phone.desk.view, live.phone.server.picture
        if not self.states or self.states[-1] != view.mission.state:
            self.states.append(view.mission.state)
            self.at.setdefault(view.mission.state, now)
        self.whys.add(view.mission.why)
        self.confirmed |= {button for button, answer in view.answers.items() if answer.progress is Progress.CONFIRMED}
        if picture and (not self.pictures or self.pictures[-1][1] is not picture[0]):
            self.pictures.append((now, picture[0]))
        self.farthest_m = max(self.farthest_m, math.dist(live.drone.position[:2], live.start[:2]))


def flown(tmp_path: Path, presses: dict[float, Button], screen: Screen | None = None) -> tuple[Live, Hand]:
    (tmp_path / "index.html").write_text("<!doctype html>", encoding="utf-8")
    live = Live(SCENE, FRAME, Plan(person="stand"), lambda commander, clock: Phone(commander, tmp_path, "key", 0, None, clock))
    if screen:
        live.phone.server.screens[0] = screen  # somebody is looking
    hand = Hand(presses)
    try:
        live.fly(on_step=hand, limit_s=300.0, afterwards_s=2.0)
    finally:
        live.phone.close()
    return live, hand


@pytest.fixture(scope="module")
def mission(tmp_path_factory: pytest.TempPathFactory) -> tuple[Live, Hand]:
    return flown(tmp_path_factory.mktemp("page"), {3.0: Button.LAUNCH, 15.0: Button.SCOUT, 50.0: Button.RECALL}, Screen.CAMERA)


def test_launch_only_takes_off_and_waits(mission: tuple[Live, Hand]) -> None:
    _, hand = mission
    assert hand.states[:5] == ["waiting", "docked", "launching", "hovering", "scouting"]
    assert hand.at["launching"] - 3.0 < 1.0 and hand.at["scouting"] >= 15.0


def test_scout_explores_and_recall_brings_it_back_into_the_dock(mission: tuple[Live, Hand]) -> None:
    live, hand = mission
    assert hand.at["coming_home"] - 50.0 < 1.0 and "asked" in hand.whys
    assert live.pilot.docked and hand.states[-1] == "back" and "docking" in hand.states and hand.farthest_m > 3.0
    assert hand.confirmed == {Button.LAUNCH, Button.SCOUT, Button.RECALL}


def test_the_page_has_the_way_flown_and_the_operator(mission: tuple[Live, Hand]) -> None:
    view = mission[0].phone.desk.view
    assert len(view.trail) > 20 and view.layout and view.battery and 0 < view.battery.charge < 1
    assert view.operator and math.dist(view.operator.at, (0.0, 0.0)) < 0.5


def test_pictures_come_while_somebody_looks_and_the_map_does_not_suffer(mission: tuple[Live, Hand]) -> None:
    live, hand = mission
    seconds = hand.pictures[-1][0] - hand.pictures[0][0]
    assert len(hand.pictures) / seconds > 2.0
    assert all(jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9") for _, jpeg in hand.pictures)
    assert live.air.missing <= 2


def test_peek_looks_through_an_opening_and_comes_straight_back(tmp_path: Path) -> None:
    live, hand = flown(tmp_path, {3.0: Button.PEEK})
    assert live.commander.outcome == "looked" and "peeking" in hand.states and "looked" in hand.whys
    assert live.pilot.docked and Button.PEEK in hand.confirmed
    assert hand.farthest_m < 8.0 and live.now < 90.0 and live.out.touches == 0
    assert live.pictures_sent == 0  # nobody looked


def test_recall_calls_off_a_launch(tmp_path: Path) -> None:
    live, hand = flown(tmp_path, {3.0: Button.LAUNCH, 5.0: Button.RECALL})
    assert "coming_home" in hand.states and live.pilot.phase == "done" and hand.farthest_m < 2.0
