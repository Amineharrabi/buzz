"""The flight judge must catch collisions, false claims and drift, and the small sensors must use PX4's signs."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from eval.flight_report import close_to_goal, closest_approach, detection_delay, judge, landed_home, measure_drift, way_flown
from eval.goals import pick_goal, to_drone_frame
from sim.person.body import body
from sim.person.walk import DockPose
from sim.sensors.small import FlowModel, RangeModel, measure_flow, measure_range
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample
from sim.worldgen.scene import Scene, Solid

LEVEL = np.array([[1.0, 0.0, 0.0, 0.0]])
QUIET = FlowModel(noise=0.0, scale_error=0.0)


def _scene(*solids: Solid) -> Scene:
    return Scene(0, 10, 10, 1, 2.8, (1.0, -1.5, 1.35), math.pi / 2, 0.5, 0.0, solids=list(solids))


def test_contact_is_measured_from_the_hull_not_the_centre() -> None:
    wall = Solid("wall", "box", (1.0, 0.0, 1.0), (0.1, 4.0, 2.0), "wall")
    gap, name = closest_approach([wall], np.array([[0.80, 0.0, 1.0]]), LEVEL)
    assert name == "wall"
    assert gap == pytest.approx(0.10, abs=1e-6)
    turned = np.array([[math.cos(math.pi / 8), 0.0, 0.0, math.sin(math.pi / 8)]])
    assert closest_approach([wall], np.array([[0.86, 0.0, 1.0]]), turned)[0] == pytest.approx(0.09 - 0.0707, abs=1e-3)


def _write_flight(folder: Path, estimate_scale: float = 1.0, claims_goal: bool = True, turns_round: bool = True) -> None:
    """A made-up flight: 4 m ahead and back in a building whose door faces the drone. It starts at (1, -1.5) looking along +y."""
    t = np.arange(0.0, 40.0, 0.05)
    along = np.interp(t, [0, 10, 20, 24, 34, 40], [0, 0, 4, 4, 0, 0])
    height = np.interp(t, [0, 5, 8, 35, 38, 40], [0.02, 0.02, 1.02, 1.02, 0.02, 0.02])
    turn = np.interp(t, [22, 24], [0.0, -math.pi if turns_round else 0.0])
    yaw = math.pi / 2 + turn
    truth = ["time_s,x,y,z,qw,qx,qy,qz"] + [f"{a},1.0,{-1.5 + b},{c},{math.cos(d / 2)},0,0,{math.sin(d / 2)}" for a, b, c, d in zip(t, along, height, yaw)]
    (folder / "truth.csv").write_text("\n".join(truth), encoding="utf-8")
    track = ["time_s,x,y,z,yaw,trust,lamp"] + [f"{a},{b * estimate_scale},0,{c},{d},good,0"
                                                       for a, b, c, d in zip(t[::2], along[::2], height[::2], turn[::2])]
    (folder / "track.csv").write_text("\n".join(track), encoding="utf-8")
    steps = [(5, "climbing", "none"), (9, "idle", "none"), (10, "going", "active"), (22, "idle", "reached" if claims_goal else "unreachable"),
             (24, "returning", "reached" if claims_goal else "unreachable"), (35, "landing", "reached" if claims_goal else "unreachable"), (39, "done", "none")]
    (folder / "events.jsonl").write_text("\n".join(json.dumps({"time_s": a, "phase": b, "goal": c, "reason": ""}) for a, b, c in steps), encoding="utf-8")


def test_a_clean_flight_passes(tmp_path: Path) -> None:
    _write_flight(tmp_path)
    result = judge(tmp_path, _scene(), [(4.0, 0.0, 1.0)])
    assert result.passed, result.failures
    assert result.goal_errors_m[0] < 0.02
    assert result.drift.travelled_m == pytest.approx(10.0, abs=0.3)
    assert result.drift.percent < 0.1


def test_flying_backwards_fails_unless_it_backs_out_of_a_fault(tmp_path: Path) -> None:
    _write_flight(tmp_path, turns_round=False)
    result = judge(tmp_path, _scene(), [(4.0, 0.0, 1.0)])
    assert result.unseen_percent == pytest.approx(50.0, abs=3.0)
    assert any("without looking" in f for f in result.failures)
    assert judge(tmp_path, _scene(), [(4.0, 0.0, 1.0)], may_back_out=True).passed


def test_a_goal_reached_only_in_the_drones_opinion_fails(tmp_path: Path) -> None:
    _write_flight(tmp_path)
    assert any("from a goal" in f for f in judge(tmp_path, _scene(), [(4.8, 0.0, 1.0)]).failures)


def test_a_missed_goal_and_a_collision_fail(tmp_path: Path) -> None:
    _write_flight(tmp_path, claims_goal=False)
    wire = Solid("wire", "cylinder", (1.04, 0.0, 1.0), (0.01, 0.01, 1.0), "metal")
    failures = judge(tmp_path, _scene(wire), [(4.0, 0.0, 1.0)]).failures
    assert "touched a wire" in failures
    assert any("0 of 1" in f for f in failures)


def test_landing_away_from_home_is_right_only_with_nothing_left_to_navigate_by(tmp_path: Path) -> None:
    _write_flight(tmp_path)
    events = (tmp_path / "events.jsonl")
    lines = events.read_text(encoding="utf-8").splitlines()[:-1]

    def ends(reason: str, expect_home: bool) -> bool:
        last = json.dumps({"time_s": 39, "phase": "aborted", "goal": "interrupted", "reason": reason})
        events.write_text("\n".join([*lines, last]), encoding="utf-8")
        return judge(tmp_path, _scene(), [], expect_home).passed

    assert ends("no position left to hold on", expect_home=False)
    assert not ends("no position left to hold on", expect_home=True)
    assert not ends("landing timed out", expect_home=False)


@pytest.mark.parametrize(("travelled", "off", "home"), [(10.0, 0.45, True), (10.0, 0.55, False), (45.0, 0.85, True), (45.0, 0.95, False)])
def test_landing_may_be_off_by_two_percent_on_long_flights(travelled: float, off: float, home: bool) -> None:
    assert landed_home(off, travelled) is home


@pytest.mark.parametrize(("off", "way", "close"), [(0.29, 5.0, True), (0.31, 5.0, False), (0.31, 14.0, False), (0.39, 20.0, True), (0.41, 20.0, False)])
def test_a_goal_far_away_may_be_missed_by_the_drift_target(off: float, way: float, close: bool) -> None:
    assert close_to_goal(off, way) is close


def test_only_the_way_until_the_goal_counts() -> None:
    t = np.linspace(0.0, 40.0, 401)
    p = np.stack([np.minimum(t, 20.0), np.zeros(401), np.ones(401)], -1)  # 1 m/s for 20 s, then hovering
    assert way_flown(t, p, 0.0, 10.0) == pytest.approx(9.5, abs=0.01)  # whole steps only
    assert way_flown(t, p, 5.0, 40.0) == pytest.approx(15.0, abs=0.01)


def test_drift_is_the_part_the_estimate_gets_wrong(tmp_path: Path) -> None:
    _write_flight(tmp_path, estimate_scale=1.05)
    drift = judge(tmp_path, _scene(), [(4.0, 0.0, 1.0)]).drift
    assert drift.max_m == pytest.approx(0.20, abs=0.01)
    assert drift.percent == pytest.approx(2.0, abs=0.1)
    assert drift.end_m < 0.01


def test_drift_ignores_a_different_starting_heading() -> None:
    t = np.arange(0.0, 10.0, 0.1)
    truth = np.stack([np.zeros_like(t), t, np.ones_like(t)], -1)      # flies along +y
    estimate = np.stack([t, np.zeros_like(t), np.ones_like(t)], -1)   # calls it +x
    drift = measure_drift(t, truth, np.full_like(t, math.pi / 2), t, estimate, np.zeros_like(t))
    assert drift.max_m < 1e-9


def test_detection_delay(tmp_path: Path) -> None:
    (tmp_path / "faults.jsonl").write_text('{"time_s": 10.0, "kind": "cameras"}\n', encoding="utf-8")
    rows = ["time_s,x,trust"] + [f"{t / 10},0,{'good' if t < 106 else 'lost'}" for t in range(90, 130)]
    (tmp_path / "track.csv").write_text("\n".join(rows), encoding="utf-8")
    assert detection_delay(tmp_path) == pytest.approx(0.6)


@pytest.mark.parametrize("seed", [0, 5])
def test_goals_lie_in_open_space_inside_the_building(seed: int) -> None:
    scene = make_world(sample(seed)).scene
    goal = pick_goal(scene, seed)
    assert goal == pick_goal(scene, seed)
    assert 0 < goal[0] < scene.width
    assert 0 < goal[1] < scene.depth
    assert closest_approach(scene.solids, np.array([goal]), LEVEL)[0] > 0.3
    ahead = to_drone_frame(scene, (scene.start[0], scene.start[1] + 3.0, 1.0))
    assert ahead == pytest.approx((3.0, 0.0, 1.0), abs=1e-3)


def _px4_velocity(flow: tuple[float, float], rate: np.ndarray, height: float, dt: float) -> tuple[float, float]:
    """What PX4 v1.18 makes of a flow message: forward and left speed. Follows EKF2.cpp and optical_flow_control.cpp."""
    delta_angle = (rate[0] * dt, -rate[1] * dt)
    seen = [-flow[k] / dt - (-delta_angle[k] / dt) for k in (0, 1)]
    return -seen[1] * height, -(seen[0] * height)


def test_flow_gives_px4_the_true_velocity_even_while_turning() -> None:
    velocity, rate = np.array([0.6, -0.3, 0.1]), np.array([0.5, -0.8, 0.2])
    flow = measure_flow(velocity, rate, 1.2, 100.0, 0.02, QUIET, np.random.default_rng(0))
    assert _px4_velocity((flow.x, flow.y), rate, 1.2, 0.02) == pytest.approx((0.6, -0.3), abs=1e-6)
    assert flow.quality == 255


def test_flow_sees_nothing_in_the_dark_or_out_of_range() -> None:
    rng = np.random.default_rng(0)
    assert measure_flow(np.ones(3), np.zeros(3), 1.0, 0.5, 0.02, QUIET, rng).quality == 0
    assert measure_flow(np.ones(3), np.zeros(3), math.nan, 100.0, 0.02, QUIET, rng).quality == 0


def test_range_follows_the_tilt() -> None:
    model = RangeModel(noise_base=0.0, noise_per_metre=0.0)
    tilt = math.radians(20)
    turn = np.array([[1, 0, 0], [0, math.cos(tilt), -math.sin(tilt)], [0, math.sin(tilt), math.cos(tilt)]])
    assert measure_range(None, np.array([0, 0, 1.0]), turn, model, np.random.default_rng(0)) == pytest.approx(1.0 / math.cos(tilt))
    assert math.isnan(measure_range(None, np.array([0, 0, 5.0]), np.eye(3), model, np.random.default_rng(0)))


def test_the_range_sensor_sees_the_ledge_and_then_the_floor() -> None:
    model, rng = RangeModel(noise_base=0.0, noise_per_metre=0.0), np.random.default_rng(0)
    dock = DockPose(0.0, (2.0, 3.0, 1.35), 0.7, (0.0, 0.0, 0.0), True)
    over = np.array([2.0, 3.0, 1.45])
    assert measure_range(None, over, np.eye(3), model, rng, body(dock)) == pytest.approx(0.1175, abs=1e-6)
    ahead = over + [0.4 * math.cos(0.7), 0.4 * math.sin(0.7), 0.0]
    assert measure_range(None, ahead, np.eye(3), model, rng, body(dock)) == pytest.approx(1.45, abs=1e-6)
