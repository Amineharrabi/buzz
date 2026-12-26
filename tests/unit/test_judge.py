"""The compute budget only counts for flights that had the computer to themselves."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from eval.dock_report import LANDS_BESIDE, dock_failures
from eval.flight_report import Home, judge
from eval.judge import (MAX_SLOWDOWN, back_to_operator, dropout_failures, fault_missing, judge_budget, judge_radio, overload, plan, reaction_ms, scout_failures, slowdown)
from runner.flying import void_reason
from sim.worldgen.generate import make_world, write_world
from sim.worldgen.params import sample

ALONE = {"cameras": True, "alone": True}
SHARED = {"cameras": True}


def write_run(folder: Path, cores: float = 0.6, vision: float = 0.5, memory: int = 400, avoid_ms: float = 2.0, vision_ms: float = 80.0) -> None:
    (folder / "onboard_usage.json").write_text(json.dumps({"cores": cores, "vision_cores": vision, "peak_mb": memory}), encoding="utf-8")
    rows = "".join(f"{i * 0.02:.2f},{avoid_ms},1.0,{vision_ms}\n" for i in range(200))
    (folder / "track.csv").write_text("time_s,avoid_ms,planning_ms,vision_ms\n" + rows + "4.0,2", encoding="utf-8")  # cut off while writing


def test_a_cheap_flight_passes(tmp_path: Path) -> None:
    write_run(tmp_path)
    report, failures = judge_budget(tmp_path, ALONE)
    assert failures == [] and "0.60 cores" in report and "3 ms" in report


@pytest.mark.parametrize(("alone", "expected"), [(True, 2), (False, 0)])
def test_shared_computer_excuses_time_but_not_memory(tmp_path: Path, alone: bool, expected: int) -> None:
    config = {"cameras": True, "alone": alone}
    write_run(tmp_path, cores=1.2, avoid_ms=60.0)
    assert len(judge_budget(tmp_path, config)[1]) == expected
    write_run(tmp_path, memory=2000)
    assert len(judge_budget(tmp_path, config)[1]) == 1


def test_crash_and_missing_figures_always_fail(tmp_path: Path) -> None:
    assert judge_budget(tmp_path, SHARED)[1] == ["budget unknown"]
    write_run(tmp_path, vision=-1.0)  # as docker/onboard/entrypoint.sh writes it
    assert judge_budget(tmp_path, SHARED)[1] == ["the vision program crashed"]


def test_reaction_time_adds_a_portion_of_planning(tmp_path: Path) -> None:
    write_run(tmp_path)
    assert reaction_ms(tmp_path / "track.csv") == pytest.approx(3.0)


def write_load(folder: Path, work_ms: list[float], still_ms: float = 1.0) -> None:
    """In the air from second 10 to the end. Before that, and after it, the computer is busier."""
    end = 10 + 0.2 * len(work_ms)
    events = [{"time_s": 2.0, "phase": "arming"}, {"time_s": 10.0, "phase": "climbing"}, {"time_s": end, "phase": "done"}]
    (folder / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events), encoding="utf-8")
    before, after = "5.0,9.0,500.0\n" * 40, f"{end + 5},9.0,500.0\n" * 40
    rows = "".join(f"{10 + 0.2 * i:.2f},{w},{still_ms}\n" for i, w in enumerate(work_ms))
    (folder / "load.csv").write_text("time_s,work_ms,still_ms\n" + before + rows + after + "0.", encoding="utf-8")  # cut off


def test_what_other_programs_did_is_taken_out_of_the_processor_time(tmp_path: Path) -> None:
    write_run(tmp_path, cores=1.2, vision_ms=200.0)
    write_load(tmp_path, [0.5] * 20 + [1.0] * 980)  # everything took twice as long as on a quiet computer
    report, failures = judge_budget(tmp_path, ALONE)
    assert failures == [] and "1.20 cores" in report and "0.61 on an idle computer" in report
    write_load(tmp_path, [0.5] * 1000)
    assert judge_budget(tmp_path, ALONE)[1] == ["over the onboard budget of 0.65 cores", "vision takes 200 ms per picture"]


def test_a_computer_that_was_busy_all_the_time_is_noticed(tmp_path: Path) -> None:
    write_run(tmp_path, cores=1.2)
    write_load(tmp_path, [1.8] * 1000)  # nothing in this flight shows how fast it can be
    assert overload(tmp_path, ALONE, slowdown(tmp_path, ALONE)) == ""
    known = {**ALONE, "idle_ms": 0.5}
    assert "3.6 times slower" in overload(tmp_path, known, slowdown(tmp_path, known))


def test_a_slower_simulation_is_judged_by_simulated_seconds(tmp_path: Path) -> None:
    write_run(tmp_path, cores=0.3, vision=0.2, vision_ms=40.0)
    half = {**ALONE, "pace": 0.5}
    report, failures = judge_budget(tmp_path, half)
    assert failures == [] and "0.60 cores (vision 0.40)" in report and "0.5 times real speed" in report
    assert overload(tmp_path, ALONE, 2 * MAX_SLOWDOWN) and not overload(tmp_path, {**ALONE, "pace": 0.4}, 2 * MAX_SLOWDOWN)
    write_run(tmp_path, cores=0.3, vision=0.2, vision_ms=100.0)  # in simulated time, so vision needs 200
    assert judge_budget(tmp_path, half)[1] == ["vision takes 200 ms per picture"]


def test_a_flight_in_which_everything_stood_still_is_void(tmp_path: Path) -> None:
    for still_ms, pace, void in ((5.0, 1.0, False), (60.0, 1.0, True), (60.0, 0.5, False)):
        write_load(tmp_path, [1.0] * 100, still_ms)
        assert bool(overload(tmp_path, {**ALONE, "pace": pace}, 1.5)) is void


def test_a_flight_whose_motion_sensor_came_too_late_is_void(tmp_path: Path) -> None:
    """In the simulator that sensor never fails, so it can only have been the computer."""
    (tmp_path / "sim.log").write_text("sim-1  | INFO  [commander] Takeoff detected\n", encoding="utf-8")
    assert not overload(tmp_path, ALONE, 1.5)
    (tmp_path / "sim.log").write_text("sim-1  | ERROR [sensors] Accel #0 fail:  TIMEOUT!\n", encoding="utf-8")
    assert "motion sensor" in overload(tmp_path, ALONE, 1.5)


def test_five_busy_seconds_are_noticed_but_single_hiccups_are_not(tmp_path: Path) -> None:
    assert slowdown(tmp_path, ALONE) is None
    write_load(tmp_path, [*[0.5] * 4, *[1.0] * 100, 9.0, *[1.0] * 100])
    calm = slowdown(tmp_path, ALONE)
    assert calm is not None and calm < MAX_SLOWDOWN
    write_load(tmp_path, [*[0.5] * 4, *[1.0] * 100, *[2.0] * 25, *[1.0] * 100])
    busy = slowdown(tmp_path, ALONE)
    assert busy is not None and busy > MAX_SLOWDOWN


def test_an_overloaded_flight_is_void_even_if_it_went_well() -> None:
    assert void_reason("done", {"passed": True, "overloaded": "4.2 times slower than idle"})
    assert void_reason("frozen", {"passed": False, "overloaded": ""})
    assert not void_reason("done", {"passed": False, "overloaded": ""})


@pytest.mark.parametrize("config", [ALONE, SHARED])
def test_late_pictures_make_a_flight_void(tmp_path: Path, config: dict[str, bool]) -> None:
    """Also if it was the only flight: other programs can hold vision up as well."""
    for late, void in ((10, True), (1, False)):
        (tmp_path / "track.csv").write_text("time_s,vision_ms\n" + "0.1,0\n" * 50 + "1.0,80\n" * (100 - late) + "2.0,380\n" * late, encoding="utf-8")
        assert (f"{late}%" in overload(tmp_path, config, 1.5)) is void


def test_after_a_dropout_the_drone_has_to_carry_on() -> None:
    config = {"link_lost_after_s": 30.0, "link_lost_for_s": 14.0}
    went_on = [{"home_cause": c} for c in ("none", "link_lost", "link_lost", "none", "battery")]
    assert dropout_failures(config, went_on) == []
    assert dropout_failures(config, went_on[:3]) == ["did not carry on after the dropout"]
    assert dropout_failures({**config, "link_lost_for_s": 1e9}, went_on[:3]) == [] and dropout_failures({}, went_on[:1]) == []


def test_the_reserve_and_the_reason_to_come_home_are_checked() -> None:
    events = [{"home_cause": "none"}, {"home_cause": "link_lost"}]
    assert scout_failures(events, [0.9, 0.5, 0.21], "link_lost") == []
    assert scout_failures(events, [0.9, 0.5], "") == []
    assert scout_failures(events, [0.9, 0.5], "battery") == ["came home because of link_lost, not battery"]
    assert scout_failures(events, [0.9, 0.199], "link_lost") == ["broke the battery reserve: only 20% left"]


def test_a_scouting_flight_gets_everything_from_the_station() -> None:
    assert plan({"scout": True, "go": False}, None) == {"mission": "hold 0", "goals": []}


def test_a_fault_that_did_not_happen_proves_nothing() -> None:
    battery, blocked = {"fault": "battery", "charge_after": 0.4}, {"fault": "blocked"}
    drop, no_drop = [(9.0, 0.9), (10.5, 0.4)], [(9.0, 0.9), (10.5, 0.88)]
    log = {"kind": "battery", "time_s": 10.0}
    assert fault_missing({"fault": ""}, None, [], 20.0) == []
    assert fault_missing(battery, log, drop, 20.0) == []
    assert fault_missing(battery, log, no_drop, 20.0) == ["the battery did not fail, so this proves nothing"]  # it was logged all the same
    assert fault_missing(battery, None, drop, 20.0) and fault_missing(battery, log, [], 20.0)
    assert fault_missing(blocked, None, [], 20.0) and fault_missing(blocked, {"kind": "blocked", "time_s": 5.0, "done": False}, [], 20.0)
    assert fault_missing(blocked, {"kind": "blocked", "time_s": 5.0, "done": True}, [], 20.0) == []
    late = fault_missing(blocked, {"kind": "blocked", "time_s": 47.0, "done": True}, [], 37.0)
    assert late == ["the planned fault, blocked, came after the drone had turned back, so this proves nothing"]


def write_radio(folder: Path, arrived: int = 50, different: int = 0, silence_s: float = 21.0) -> None:
    head = "time_s,strength_dbm,loss,up_offered,up_arrived,up_bytes,down_offered,down_arrived,down_bytes\n"
    (folder / "radio.csv").write_text(head + "100.0,-50,0.01,0,0,0,0,0,0\n200.0,-90,0.2,100,90,5000,300,270,245000\n200.5,-90", encoding="utf-8")
    (folder / "same_map.json").write_text(json.dumps({"scans": 50, "arrived": arrived, "cells_different": different}), encoding="utf-8")
    (folder / "station_usage.json").write_text(json.dumps({"longest_silence_s": silence_s}), encoding="utf-8")


def test_after_a_dropout_the_map_must_be_complete(tmp_path: Path) -> None:
    config = {"link_lost_after_s": 30.0, "link_lost_for_s": 20.0}
    write_radio(tmp_path)
    (report,), failures = judge_radio(tmp_path, config)
    assert failures == [] and "10% of the packets lost, 20 kbit/s, longest silence 21.0 s, 50 of 50 scans" in report
    write_radio(tmp_path, arrived=49)
    assert len(judge_radio(tmp_path, config)[1]) == 1
    write_radio(tmp_path, different=1)
    assert len(judge_radio(tmp_path, config)[1]) == 1
    write_radio(tmp_path, silence_s=3.0)
    assert "proves nothing" in judge_radio(tmp_path, config)[1][0]


def test_after_landing_the_map_has_to_be_complete_whatever_the_radio_did(tmp_path: Path) -> None:
    write_radio(tmp_path, arrived=20, different=700)
    for config in ({}, {"link_lost_with_fault": True, "link_lost_for_s": 1e9}, {"link_lost_after_s": 45.0, "link_lost_for_s": 1e9}):
        assert any("cells of the map" in line for line in judge_radio(tmp_path, config)[1])
    (tmp_path / "radio.csv").unlink()
    assert "no record of the radio" in judge_radio(tmp_path, {})[1][0]


WORN = {"scout": True, "go": False, "operator": "follow", "operator_seed": 0, "operator_start_s": 60.0}


def test_a_walk_that_is_not_possible_is_noticed_before_the_flight(tmp_path: Path) -> None:
    """In building 3 rubble lies behind the front door. The simulator would only stop, and the flight would look like one of the drone's failures."""
    worlds = {seed: write_world(make_world(sample(seed)), tmp_path)[0] / "meta.json" for seed in (3, 4)}
    assert "building 3: the operator cannot follow" in plan(WORN, worlds[3])["refused"]
    assert plan(WORN, worlds[4]) == {"mission": "hold 0", "goals": [], "dock_height_m": pytest.approx(1.35)}
    assert plan({**WORN, "operator": "stand"}, worlds[3])["dock_height_m"] == pytest.approx(1.35)
    assert "needs a building" in plan(WORN, None)["refused"]


def write_landing(folder: Path, reason: str, beside_m: float) -> None:
    """The operator walks 6 m north from 10 to 16 s. The radio is gone from 16 s on, and the drone lands in front of them."""
    t = np.arange(0.0, 60.0, 0.05)
    north, height = np.interp(t, [10, 16], [0.0, 6.0]), np.interp(t, [2, 3, 50, 53], [1.35, 1.5, 1.5, 0.02])
    y = np.interp(t, [3, 8, 20, 30], [0.0, 9.0, 9.0, 6.0 + beside_m])
    head = "time_s,x,y,z,qw,qx,qy,qz"
    look = f"{math.cos(math.pi / 4)},0,0,{math.sin(math.pi / 4)}"
    (folder / "operator.csv").write_text("\n".join([head, *(f"{a},2.0,{b},1.35,{look}" for a, b in zip(t, north))]), encoding="utf-8")
    (folder / "truth.csv").write_text("\n".join([head, *(f"{a},2.0,{b},{c},{look}" for a, b, c in zip(t, y, height))]), encoding="utf-8")
    (folder / "track.csv").write_text("\n".join(["time_s,x,y,z,yaw,trust,lamp", *(f"{a},{b},0,{c},0,good,0" for a, b, c in zip(t[::2], y[::2], height[::2]))]), encoding="utf-8")
    steps = [(2, "climbing", "none", ""), (4, "idle", "none", ""), (24, "returning", "link_lost", "radio link lost"), (50, "landing", "link_lost", reason), (54, "aborted", "link_lost", reason)]
    (folder / "events.jsonl").write_text("\n".join(json.dumps({"time_s": a, "phase": b, "dock_phase": "", "home_cause": c, "goal": "none", "reason": d}) for a, b, c, d in steps), encoding="utf-8")


def judged(folder: Path, expect_dock: bool) -> list[str]:
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    dock, home = back_to_operator({"expect_dock": expect_dock}, folder, events)
    return [*judge(folder, None, [], may_back_out=True, home=home).failures, *dock_failures(dock, expect_dock)]


def test_without_a_radio_landing_in_front_of_the_operator_is_right(tmp_path: Path) -> None:
    write_landing(tmp_path, LANDS_BESIDE[0], beside_m=1.2)
    assert judged(tmp_path, expect_dock=False) == []
    with_radio = judged(tmp_path, expect_dock=True)
    assert any("ended as aborted" in f for f in with_radio) and any("not in the dock" in f for f in with_radio)
    write_landing(tmp_path, "position lost", beside_m=1.2)
    assert judged(tmp_path, expect_dock=False) == ["the flight ended as aborted: position lost"]
    write_landing(tmp_path, LANDS_BESIDE[0], beside_m=1.8)
    assert judged(tmp_path, expect_dock=False) == ["landed 1.8 m from where it last knew the operator"]


def test_home_is_the_start_if_nobody_wears_the_dock(tmp_path: Path) -> None:
    write_landing(tmp_path, LANDS_BESIDE[0], beside_m=1.2)
    failures = judge(tmp_path, None, [], may_back_out=True).failures
    assert any("m from the start" in f for f in failures) and any("ended as aborted" in f for f in failures)
    assert judge(tmp_path, None, [], may_back_out=True, home=Home((2.0, 7.2), "the operator", 0.1, LANDS_BESIDE)).passed
