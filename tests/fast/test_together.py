"""Whole missions with an operator who wears the dock, in a made-up building, and what the verdict makes of them."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import link_pb2
import numpy as np
import pytest

from eval.dock_report import LANDS_BESIDE, LOST, MET, NOBODY_WALKED, DockResult, Track, dock_failures, judge_dock
from eval.missions import fly, is_beside, judged, verdict
from sim.airframes.spec import GRAVITY, load
from sim.fastsim.closeup import CloseConfig, CloseUp
from sim.fastsim.mission import Plan
from sim.fastsim.together import Together
from sim.person.body import BodyConfig
from sim.worldgen.generate import make_world, write_world
from sim.worldgen.params import sample

AIRFRAME = Path(__file__).parents[2] / "config" / "airframes" / "buzz_100.toml"
FRAME = load(AIRFRAME)
SCENE = make_world(sample(0)).scene


def together(**plan: Any) -> Together:
    return Together(SCENE, FRAME, Plan(**{"person": "stand", **plan}))


@pytest.fixture(scope="module")
def results() -> dict[str, dict[str, Any]]:
    """What two whole missions look like to the verdict."""
    out = {}
    for person in ("stand", "follow"):
        flight = together(person=person, fault="recall", after_m=8.0)
        flight.run()
        out[person] = judged(flight)
    return out


# Whole missions.

@pytest.mark.parametrize("person", ["stand", "follow"])
def test_it_comes_back_onto_the_chest(results: dict[str, dict[str, Any]], person: str) -> None:
    result = results[person]
    assert result["dock"]["seated"] and result["returned"] and result["phase"] == "done"
    assert result["scans_missing"] == 0 and 0.0 <= result["air"] <= 0.05


def test_the_operator_is_where_the_drone_is_told(results: dict[str, dict[str, Any]]) -> None:
    assert results["stand"]["operator_off_m"] < 0.5


def test_somebody_who_waits_for_the_recall_walks_while_the_drone_comes_home(results: dict[str, dict[str, Any]]) -> None:
    assert results["follow"]["dock"]["walked_s"] > 3.0 and results["follow"]["dock"]["meeting"] != NOBODY_WALKED
    assert results["stand"]["dock"]["meeting"] == NOBODY_WALKED


def test_the_way_of_the_drone_is_there_for_the_judge(results: dict[str, dict[str, Any]]) -> None:
    assert results["stand"]["dock"]["tries"] >= 1 and results["stand"]["dock"]["came_down_off_m"] < 0.03
    assert results["stand"]["dock"]["nearest_m"] < 0.12  # to the board, on the ledge


# The parts of the simulation.

def test_the_status_says_which_way_the_drone_looks() -> None:
    """The station lines both frames up with it while the drone sits in the dock and turns with the operator."""
    flight, told = together(), []
    flight.air.tell = told.append  # type: ignore[method-assign]
    flight.drone.believed_yaw = 0.03
    flight._tell(1.0)
    assert isinstance(told[0], link_pb2.Status) and told[0].yaw == pytest.approx(0.03)


def test_news_after_the_landing_did_not_help_the_drone() -> None:
    """A radio that failed for good works again once the drone is on the ground, for the rest of the map. Where the drone last knew them is not changed by that."""
    flight, news = together(fault="link"), link_pb2.Operator(time_s=5.0, yaw=0.0, standing=True)
    flight.now = 5.0
    flight._hear(None, news)
    flight._judge(6.0)
    flight.now = 9.0
    flight._hear(None, news)
    assert flight.known_s == 5.0


def test_the_air_is_drawn_anew_for_every_mission_and_changes_nothing_else() -> None:
    drawn = [together(noise_seed=k) for k in range(6)]
    assert len({m.out.air for m in drawn}) == 6 and all(0.0 <= m.out.air <= CloseConfig().most_push_of_air for m in drawn)
    assert together(noise_seed=2).out.air == drawn[2].out.air and together(noise_seed=2, air=0.05).out.air == 0.05
    calm, windy = together(air=0.0), together(air=0.05)
    assert calm.rng.random() == windy.rng.random() and calm.wearer.rng.random() == windy.wearer.rng.random()


def hover(air: float, ahead_m: float, seconds: float = 3.0) -> float:
    """How far towards the chest a drone is pushed that wants to stay so far ahead of its seat."""
    flight, config = together(air=air), CloseConfig()
    close, d = CloseUp(FRAME, BodyConfig(), air, np.random.default_rng(0)), flight.drone
    d.position = d.believed = flight.wearer.place(np.array([ahead_m, 0.0, 0.06]))
    d.believed = flight._as_believed(d.position)
    d.believed_yaw, d.yaw = 0.0, flight.start_yaw
    reference = (tuple(d.believed), (0.0, 0.0, 0.0), 0.0)
    for _ in range(round(seconds / config.step_s)):
        close.fly(d, reference, flight.wearer.seat(d.position), flight.wearer.pose.yaw, False)
        close.move(d, d.velocity * config.step_s, True)
    return ahead_m - float(flight.wearer.seat(d.position)[0])


def test_close_to_the_chest_the_air_pushes_the_drone_towards_it() -> None:
    """3% of the weight against a position gain of 1.5 and a speed gain of 3: about 6 cm if the drone does not lean against it."""
    assert 0.03 * GRAVITY / (FRAME.control.position_p * FRAME.control.velocity_p) == pytest.approx(0.065, abs=0.03)
    pushed = hover(0.03, 0.0) - hover(0.0, 0.0)
    assert 0.03 < pushed < 0.10
    assert abs(hover(0.03, 0.2) - hover(0.0, 0.2)) < 0.005  # further away nothing is felt


def test_the_sensors_see_the_operator_and_the_ledge() -> None:
    flight = together()
    eye, back = flight.wearer.place(np.array([1.0, 0.0, 0.1])), -np.array([[math.cos(flight.wearer.pose.yaw), math.sin(flight.wearer.pose.yaw), 0.0]])
    assert flight._ranges(eye, back, 5.0, 0.2)[0] == pytest.approx(1.0 - BodyConfig().board_x, abs=0.02)
    assert flight.boxes.ranges(tuple(eye), back, 5.0, 0.2)[0] > 1.5  # without them
    assert flight._below(flight.wearer.place(np.array([0.0, 0.0, 0.1]))) == pytest.approx(0.1 + 0.0175, abs=1e-3)
    assert flight._below(flight.wearer.place(np.array([0.6, 0.0, 0.1]))) > 1.3


@pytest.mark.parametrize(("phase", "seat"), [("going", (0.4, 0.0, 0.2)), ("docking", (0.0, 0.33, 0.1))])
def test_flying_into_the_operator_is_a_touch_although_the_drone_is_stopped(phase: str, seat: tuple[float, float, float]) -> None:
    """The simulation does not let the drone into their body. So the centre never comes nearer than 5.5 cm, and the judge has to be told."""
    flight = together()
    d, body = flight.drone, np.array([-0.24, 0.0, seat[2]])
    d.position = flight.wearer.place(np.array(seat))
    flight.events.append((0.0, "climbing", ""))
    flight.events.append((0.1, phase, ""))
    towards = flight.wearer.place(body) - d.position
    for k in range(80):
        d.position = d.position + flight._free_step(towards / float(np.linalg.norm(towards)) * 0.02)
        pose = flight.wearer.pose
        place, flight.struck = d.position if flight.struck is None else flight.struck, None
        flight.rows.append((0.2 + 0.05 * k, *place, d.yaw, *pose.position, pose.yaw))
    assert flight.wearer.room(d.position) >= d.model.hull_m - 1e-9
    rows = np.array(flight.rows)
    turned = np.stack([np.cos(rows[:, 4] / 2), 0 * rows[:, 4], 0 * rows[:, 4], np.sin(rows[:, 4] / 2)], -1)
    result = judge_dock(Track.of(rows[:, 0], rows[:, 1:4], turned, rows[:, 5:8], rows[:, 8], flight.events))
    assert result.nearest_m == 0.0 and result.nearest_while == phase and "touched the operator's" in dock_failures(result)[0]


# The verdict over many missions.

def changed(result: dict[str, Any], dock: dict[str, Any], **more: Any) -> dict[str, Any]:
    """The same mission with another end, and whether it then counts as having come back, as eval/missions.py works it out."""
    out = {**result, **more, "dock": {**result["dock"], **dock}}
    return {**out, "returned": out["dock"]["seated"] or is_beside(out, DockResult(**out["dock"]))}


def gave_up(result: dict[str, Any], reason: str = "could not dock", landed_off_m: float = 1.2, **more: Any) -> dict[str, Any]:
    return changed(result, {"docked": False, "seated": False, "landed_off_m": landed_off_m, "clear_m": 0.9, "came_down_off_m": math.nan}, phase="aborted", reason=reason, **more)


@pytest.fixture
def good(results: dict[str, dict[str, Any]]) -> dict[str, Any]:
    return changed(results["stand"], {"docked": True, "came_down_off_m": 0.005, "nearest_m": 0.02}, touches=0)


@pytest.fixture
def walked(results: dict[str, dict[str, Any]]) -> dict[str, Any]:
    dock = {"docked": True, "came_down_off_m": 0.005, "nearest_m": 0.02, "meeting": MET, "met_m": 1.1, "kept_m": 1.9, "away_s": 0.0}
    return changed(results["follow"], dock, touches=0)


def test_nine_of_ten_in_the_dock_are_enough(good: dict[str, Any]) -> None:
    assert is_beside(gave_up(good), DockResult(**gave_up(good)["dock"]))
    assert verdict([good] * 9 + [gave_up(good)])["passed"]
    worse = verdict([good] * 8 + [gave_up(good)] * 2)
    assert not worse["passed"] and any("stand: 8 of 10 docked within 2 cm" in line for line in worse["lines"])


@pytest.mark.parametrize(("reason", "ahead_m", "came_back"), [("could not dock", 1.2, True), ("could not dock", 1.8, False), ("position lost", 1.2, False)])
def test_a_drone_that_gives_up_docking_beside_them_came_back(reason: str, ahead_m: float, came_back: bool) -> None:
    """It ends as aborted then. If that counted as lost, 95% would have to dock and not 90%."""
    flight = together()
    flight.out.phase, flight.out.reason = "aborted", reason
    pose, place = flight.wearer.pose, flight.wearer.place(np.array([ahead_m, 0.0, -1.33]))
    flight.rows = [(0.1 * k, *place, pose.yaw, *pose.position, pose.yaw) for k in range(20)]
    flight.events = [(0.0, "climbing", ""), (0.5, "docking", "gave_up"), (1.0, "aborted", "")]
    result = judged(flight)
    assert result["returned"] is came_back and not result["dock"]["seated"]


def test_landing_anywhere_is_not_coming_home(good: dict[str, Any]) -> None:
    assert not gave_up(good, landed_off_m=1.6)["returned"] and not gave_up(good, reason="position lost")["returned"]
    assert not verdict([good] * 18 + [gave_up(good, landed_off_m=1.6)] * 2)["passed"]


@pytest.mark.parametrize(("dock", "told"), [({"nearest_m": 0.0, "nearest_to": "operator_torso", "nearest_while": "docking"}, "touched the operator's torso while docking"),
                                            ({"on_walker_m_s": 0.9}, "while the operator moved at 0.9 m/s"), ({"lingered_s": 2.0}, "after the operator had set off")])
def test_harm_may_never_happen(good: dict[str, Any], dock: dict[str, Any], told: str) -> None:
    result = verdict([good] * 30 + [changed(good, dock)])
    assert not result["passed"] and any(told in line for line in result["lines"])


def test_a_drone_that_never_meets_anybody_fails(good: dict[str, Any], walked: dict[str, Any]) -> None:
    assert verdict([walked] * 9 + [changed(walked, {"meeting": LOST, "away_s": 9.0})])["passed"]
    assert not verdict([walked] * 8 + [changed(walked, {"meeting": LOST, "away_s": 9.0})] * 2)["passed"]
    late = verdict([changed(walked, {"meeting": NOBODY_WALKED, "met_m": math.nan})] * 10)
    assert not late["passed"] and any("this proves nothing" in line for line in late["lines"])
    without_news = gave_up(walked, LANDS_BESIDE[0], plan={**walked["plan"], "fault": "link"}, fault_s=30.0)
    assert verdict([changed(without_news, {"meeting": LOST, "away_s": 9.0})])["passed"]  # it hears nothing of them, so it cannot follow
    assert verdict([good] * 10)["passed"]  # whoever stands says nothing about walking, and is not asked


def test_without_a_radio_or_cameras_it_has_to_land_beside_them(good: dict[str, Any]) -> None:
    alone = [gave_up(good, LANDS_BESIDE[0], plan={**good["plan"], "fault": fault}, fault_s=30.0) for fault in ("link", "vision")]
    assert verdict([good, *alone])["passed"]
    far = gave_up(good, LANDS_BESIDE[0], 1.6, plan=alone[0]["plan"], fault_s=30.0)
    assert not verdict([good] * 30 + [far])["passed"]
    assert not verdict([good] * 30 + [{**good, "plan": alone[0]["plan"], "fault_s": 30.0}])["passed"]  # in the dock without knowing enough
    assert verdict([good] * 30 + [{**good, "plan": alone[0]["plan"], "fault_s": -1.0}])["passed"]     # the fault was not due yet


def test_buildings_in_which_nobody_can_walk_are_named(good: dict[str, Any], tmp_path: Path) -> None:
    world = write_world(make_world(sample(3)), tmp_path)[0]
    refused = fly((world, AIRFRAME, Plan(person="follow")))
    assert "building 3: the operator cannot follow" in refused["refused"]
    result = verdict([good, refused])
    assert result["passed"] and any("not flown: building 3" in line for line in result["lines"]) and "1 not flown" in result["headline"]
    nothing = verdict([refused])
    assert not nothing["passed"] and nothing["headline"] == "fast tier: nothing was flown"
