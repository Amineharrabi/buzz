"""The compute budget only counts for flights that had the computer to themselves."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from eval.judge import MAX_SLOWDOWN, fault_missing, judge_budget, overload, plan, reaction_ms, scout_failures, slowdown
from runner.flying import void_reason


def write_run(folder: Path, cores: float = 0.8, vision: float = 0.6, memory: int = 400, avoid_ms: float = 2.0) -> None:
    (folder / "onboard_usage.json").write_text(json.dumps({"cores": cores, "vision_cores": vision, "peak_mb": memory}), encoding="utf-8")
    rows = "".join(f"{i * 0.02:.2f},{avoid_ms},1.0\n" for i in range(200))
    (folder / "track.csv").write_text("time_s,avoid_ms,planning_ms\n" + rows + "4.0,2", encoding="utf-8")  # cut off while writing


def test_a_cheap_flight_passes(tmp_path: Path) -> None:
    write_run(tmp_path)
    report, failures = judge_budget(tmp_path, alone=True)
    assert failures == [] and "0.80 cores" in report and "3 ms" in report


@pytest.mark.parametrize(("alone", "expected"), [(True, 2), (False, 0)])
def test_shared_computer_excuses_time_but_not_memory(tmp_path: Path, alone: bool, expected: int) -> None:
    write_run(tmp_path, cores=1.2, avoid_ms=60.0)
    assert len(judge_budget(tmp_path, alone)[1]) == expected
    write_run(tmp_path, memory=2000)
    assert len(judge_budget(tmp_path, alone)[1]) == 1


def test_crash_and_missing_figures_always_fail(tmp_path: Path) -> None:
    assert judge_budget(tmp_path, alone=False)[1] == ["budget unknown"]
    write_run(tmp_path, vision=-0.01)
    assert judge_budget(tmp_path, alone=False)[1] == ["the vision program crashed"]


def test_reaction_time_adds_a_portion_of_planning(tmp_path: Path) -> None:
    write_run(tmp_path)
    assert reaction_ms(tmp_path / "track.csv") == pytest.approx(3.0)


def write_load(folder: Path, work_ms: list[float]) -> None:
    (folder / "load.csv").write_text("work_ms\n" + "".join(f"{w}\n" for w in work_ms) + "0.", encoding="utf-8")  # cut off while writing


def test_five_busy_seconds_are_noticed_but_single_hiccups_are_not(tmp_path: Path) -> None:
    assert slowdown(tmp_path) is None
    write_load(tmp_path, [0.5, *[1.0] * 100, 9.0, *[1.0] * 100])
    calm = slowdown(tmp_path)
    assert calm is not None and calm < MAX_SLOWDOWN
    write_load(tmp_path, [0.5, *[1.0] * 100, *[2.0] * 25, *[1.0] * 100])
    busy = slowdown(tmp_path)
    assert busy is not None and busy > MAX_SLOWDOWN


def test_an_overloaded_flight_is_void_even_if_it_went_well() -> None:
    assert void_reason("done", {"passed": True, "overloaded": "4.2 times slower than idle"})
    assert void_reason("frozen", {"passed": False, "overloaded": ""})
    assert not void_reason("done", {"passed": False, "overloaded": ""})


def _track(folder: Path, late: int, on_time: int) -> None:
    (folder / "track.csv").write_text("time_s,vision_ms\n" + "0.1,0\n" * 50 + "1.0,80\n" * on_time + "2.0,380\n" * late, encoding="utf-8")


def test_late_pictures_make_a_flight_void_unless_it_had_the_computer_alone(tmp_path: Path) -> None:
    _track(tmp_path, late=10, on_time=90)
    assert "10%" in overload(tmp_path, {"cameras": True}, 1.5)
    assert not overload(tmp_path, {"cameras": True, "alone": True}, 1.5)
    assert overload(tmp_path, {"cameras": True, "alone": True}, MAX_SLOWDOWN + 1)
    _track(tmp_path, late=1, on_time=99)
    assert not overload(tmp_path, {"cameras": True}, 1.5)


def test_late_pictures_are_the_drones_own_fault_if_it_was_alone(tmp_path: Path) -> None:
    row = {"vision_ms": 380, "avoid_ms": 4, "planning_ms": 2}
    (tmp_path / "track.csv").write_text(",".join(row) + "\n" + (",".join(map(str, row.values())) + "\n") * 100, encoding="utf-8")
    (tmp_path / "onboard_usage.json").write_text(json.dumps({"cores": 0.7, "vision_cores": 0.4, "peak_mb": 400}), encoding="utf-8")
    assert any("vision took longer" in failure for failure in judge_budget(tmp_path, alone=True)[1])
    assert not judge_budget(tmp_path, alone=False)[1]
    assert not void_reason("late", {"passed": False})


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
