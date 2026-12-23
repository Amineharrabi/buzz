"""The compute budget only counts for flights that had the computer to themselves."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from eval.judge import MAX_SLOWDOWN, judge_budget, reaction_ms, slowdown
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
    assert void_reason("done", {"passed": True, "overloaded": True, "slowdown": 4.2})
    assert void_reason("frozen", {"passed": False, "overloaded": False})
    assert not void_reason("done", {"passed": False, "overloaded": False, "slowdown": 2.0})
    assert not void_reason("late", {"passed": False})
