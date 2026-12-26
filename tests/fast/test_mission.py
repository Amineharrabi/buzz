"""Whole missions in a small made-up building: the drone's real pilot and the real station on a simplified drone."""

from __future__ import annotations

from pathlib import Path

import link_pb2
import numpy as np
import pytest

from eval.missions import map_complete, reserve_kept, summary, verdict
from eval.same_map import cells_different, draw
from sim.airframes.spec import load
from sim.fastsim.airwaves import Airwaves
from sim.fastsim.drone import LOST, DroneModel, FastDrone
from sim.fastsim.mission import Mission, Outcome, Plan
from sim.worldgen.scene import Scene, Solid
from station.commander import Kind, Request

FRAME = load(Path(__file__).parents[2] / "config" / "airframes" / "buzz_100.toml")


def _wall(centre: tuple[float, float], size: tuple[float, float]) -> Solid:
    return Solid("wall", "box", (*centre, 1.3), (*size, 2.6), "wall", (0, 0, 0))  # type: ignore[arg-type]


def two_rooms() -> Scene:
    """8 x 5 m, divided by a wall with doors 1 m wide at both ends. The drone starts inside, in the left room."""
    solids = [_wall((4, 0.05), (8, 0.1)), _wall((4, 4.95), (8, 0.1)), _wall((0.05, 2.5), (0.1, 5)), _wall((7.95, 2.5), (0.1, 5)), _wall((4, 2.5), (0.1, 2.8)),
              Solid("ceiling", "box", (4, 2.5, 2.7), (8, 5, 0.2), "concrete", (0, 0, 0))]  # type: ignore[arg-type]
    return Scene(0, 8.0, 5.0, 1, 2.8, (1.0, 2.5, 0.0), 0.0, 0.5, 0.0, solids=solids, smoke=[])


def test_vision_sometimes_comes_back_in_the_wrong_place() -> None:
    drone = FastDrone(np.zeros(3), 0.0, True, True, np.random.default_rng(3), DroneModel(jump_share=1.0, drift=(0.0, 0.0, 0.0), height_drift=(0.0, 0.0, 0.0)))
    drone.trust = LOST
    while drone.trust == LOST:
        drone.change_trust(0.05)
    for _ in range(200):
        drone.move(0.05, np.zeros(3), True)
    assert drone.jumps == 1 and np.linalg.norm(drone.believed) == pytest.approx(0.4, abs=0.01)


def fly(plan: Plan) -> Outcome:
    return Mission(two_rooms(), FRAME, plan).run()


def test_explores_both_rooms_and_comes_home() -> None:
    mission = Mission(two_rooms(), FRAME, Plan())
    out = mission.run()
    assert out.returned and out.touches == 0 and out.goals >= 3
    assert out.lowest_margin > 0 and reserve_kept(out.as_dict())
    assert max(p[0] for p in mission.trail) > 4.5 or out.flown_m > 5  # it did not stay at the start


@pytest.mark.parametrize(("fault", "cause"), [("recall", "asked"), ("link", "link_lost"), ("battery", "battery"), ("vision", "vision")])
def test_comes_home_when_something_goes_wrong(fault: str, cause: str) -> None:
    out = fly(Plan(fault=fault, after_m=4.0, charge_after=0.32))
    assert out.fault_s > 0 and out.cause == cause
    assert out.returned and out.lowest_margin >= 0


def test_a_drone_too_close_to_a_wall_can_move_away_but_not_closer() -> None:
    mission = Mission(two_rooms(), FRAME, Plan())
    mission.drone.position = np.array([0.1 + 0.04, 2.5, 1.0])  # 4 cm from the wall, less than its hull allows in flight
    assert mission.drone.model.hull_m > 0.045
    away, closer = np.array([0.02, 0.0, 0.0]), np.array([-0.02, 0.0, 0.0])
    assert mission._free_step(away) == pytest.approx(away)
    assert mission._free_step(closer) == pytest.approx(np.zeros(3))


def test_after_a_dropout_it_carries_on_and_the_map_is_the_same_as_without() -> None:
    mission = Mission(two_rooms(), FRAME, Plan(fault="dropout", after_m=2.0, dropout_s=10.0, charge=0.5))
    out = mission.run()
    assert out.returned and out.longest_s > 9 and out.called_back and out.carried_on and out.goals > 3
    assert out.scans > 20 and out.scans_missing == 0
    assert cells_different(draw(mission.air.taken).layout, mission.commander.mapper.layout) == 0


def test_a_slow_late_and_lossy_radio_only_slows_things_down() -> None:
    out = fly(Plan(kbit=64.0, delay_s=0.4, loss=0.4, charge=0.36))
    assert out.returned and out.goals >= 3 and out.scans_missing == 0


def test_a_recall_during_a_dropout_is_the_first_thing_the_drone_hears() -> None:
    air, heard = Airwaves(None, np.zeros(3), np.random.default_rng(0)), []
    here = np.array([1.0, 0.0, 1.0])

    def hear(request: Request | None, _: object) -> None:  # the second one is about the operator
        heard.append(request)

    for seq in range(200):
        air.take(link_pb2.Scan(seq=seq, packed=bytes(900)))
    for step in range(20):
        air.exchange(0.05 * step, here, lambda *_: None)
    air.cut = True
    air.end.ask(Request(1, Kind.GO_TO, (1.0, 0.0, 1.0)))
    air.exchange(1.0, here, hear)
    air.end.ask(Request(2, Kind.GO_HOME))
    for step in range(200):
        air.exchange(1.05 + 0.05 * step, here, hear)
    assert heard == []
    air.cut = False
    now = 11.05
    while not heard:
        air.exchange(now, here, hear)
        now += 0.05
    assert heard[0] is not None and heard[0].kind is Kind.GO_HOME and now < 11.05 + 0.4


def test_the_same_mission_twice_ends_the_same() -> None:
    a, b = fly(Plan(fault="recall", after_m=4.0)), fly(Plan(fault="recall", after_m=4.0))
    assert (a.seconds, a.flown_m, a.missed_home_m) == (b.seconds, b.flown_m, b.missed_home_m)
    assert fly(Plan(fault="recall", after_m=4.0, noise_seed=1)).flown_m != a.flown_m


def test_the_summary_counts_per_fault() -> None:
    out = Outcome(0, Plan(fault="link"), phase="done", missed_home_m=0.2, charge_left=0.5, lowest_margin=0.3, flown_m=20.0, fault_s=50.0, cause="link_lost").as_dict()
    lost = {**out, "plan": {**out["plan"], "fault": ""}, "returned": False, "lowest_margin": -0.01}
    total = summary([out, lost])
    for obeyed_s, fine in ((0.1, True), (8.3, True), (-1.0, False), (30.0, False)):  # it came home every time, but not because it was asked to
        recalled = {**out, "plan": {**out["plan"], "fault": "recall"}, "obeyed_s": obeyed_s}
        assert verdict([recalled] * 20)["passed"] == fine
    assert (total["link"]["returned"], total["none"]["returned"], total["all"]["reserve_kept"], total["all"]["missions"]) == (1, 0, 1, 2)
    assert not verdict([out, lost])["passed"] and len(verdict([out, lost])["lines"]) == 3
    assert verdict([out] * 20)["passed"]
    assert verdict([out] * 19 + [{**lost, "lowest_margin": 0.1}])["passed"]  # one in twenty may get lost, but none may use the reserve
    assert not verdict([out] * 19 + [{**lost, "returned": True}])["passed"]
    gap = verdict([out] * 20 + [{**out, "scans_missing": 1}])
    away = verdict([out] * 20 + [{**out, "scans_missing": 1, "returned": False}])  # it is out there behind some walls
    assert away["passed"] and not map_complete({**out, "cells_different": 3}) and not gap["passed"] and "1 scans missing" in gap["lines"][1]
    idle = {**out, "flown_m": 2.0, "fault_s": -1.0, "cause": "asked"}  # stood in front of the building and called it explored
    total = verdict([out, idle])
    assert total["groups"]["link"]["returned"] == 1 and not total["passed"] and len(total["lines"]) == 3
