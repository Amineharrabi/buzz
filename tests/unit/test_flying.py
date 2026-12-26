"""The flight runner must notice a simulator that stops, because its own logs do not say so. It must also leave nothing behind, and fly what the tests are about."""

from __future__ import annotations

import json
from pathlib import Path
from subprocess import CompletedProcess
from typing import Any

import pytest

from runner import flying
from runner.flying import TEST_GROUPS, Containers, Flight, Flown, Progress, _wait, docking_rate, fly, fly_all, standing_trials
from sim.person.mover import walk_config
from sim.person.walk import Walk
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample


def test_a_growing_file_is_not_frozen(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr(flying.time, "monotonic", lambda: now[0])
    path = tmp_path / "truth.csv"
    progress = Progress(path)
    for step in range(10):
        path.write_text("x" * (step + 1))
        now[0] += flying.FROZEN_S - 1
        assert not progress.stopped()


def test_silence_counts_only_after_the_first_line(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr(flying.time, "monotonic", lambda: now[0])
    path = tmp_path / "truth.csv"
    progress = Progress(path)
    now[0] = 100.0
    assert not progress.stopped()  # still loading the world
    path.write_text("x")
    assert not progress.stopped()
    now[0] += flying.FROZEN_S + 1
    assert progress.stopped()


def test_wait_tells_the_reasons_apart(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr(flying.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(flying.time, "sleep", lambda s: now.__setitem__(0, now[0] + s))
    path = tmp_path / "truth.csv"
    path.write_text("x")
    assert _wait(lambda: True, Progress(path), 5, 1.0) == "done"
    assert _wait(lambda: False, Progress(path), 5, 1.0) == "late"
    assert _wait(lambda: False, Progress(path), 60, 1.0) == "frozen"
    began = now[0]
    assert _wait(lambda: False, Progress(tmp_path / "nothing"), 5, 0.5) == "late"
    assert 10 <= now[0] - began < 11  # half as fast, it takes twice as long


@pytest.fixture
def commands(monkeypatch: pytest.MonkeyPatch) -> list[list[str]]:
    """Everything the runner would have started, and that nothing was."""
    done: list[list[str]] = []

    def run(args: list[str], *_: Any, **__: Any) -> CompletedProcess[str]:
        done.append(args)
        return CompletedProcess(args, 0, stdout="", stderr="")

    monkeypatch.setattr(flying, "run", run)
    monkeypatch.setattr(flying, "has_gpu", lambda: False)
    return done


def test_the_sensors_on_the_chest_are_stopped_too(tmp_path: Path, commands: list[list[str]]) -> None:
    """Compose leaves them running if their profile is not named, and then the network of every flight stays behind as well."""
    Containers(Flight(cameras=True, world=0, operator="stand"), tmp_path, "seed_0000").stop()
    down = next(c for c in commands if "down" in c)
    assert "operator" in down and down.index("--profile") == down.index("operator") - 1 < down.index("down")
    assert "profiles: [operator]" in (Path(__file__).parents[2] / "compose.yaml").read_text(encoding="utf-8")
    assert (tmp_path / "chest.log").exists() and any(c[-1] == "chest" for c in commands if "logs" in c)


def test_without_an_operator_there_is_no_chest(tmp_path: Path, commands: list[list[str]]) -> None:
    Containers(Flight(cameras=True, world=0), tmp_path, "seed_0000").stop()
    assert not (tmp_path / "chest.log").exists() and not any("chest" in c for c in commands)


def test_a_building_in_which_the_operator_cannot_walk_is_not_flown(tmp_path: Path, commands: list[list[str]], monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    monkeypatch.setattr(flying, "RUNS", tmp_path)
    monkeypatch.setattr(flying, "world_name", lambda _: "seed_0003")
    monkeypatch.setattr(flying, "_judge", lambda *_: {"mission": "hold 0", "goals": [], "refused": "building 3: rubble behind the front door"})
    flown = fly(Flight("scout-03", cameras=True, world=3, scout=True, operator="follow"))
    assert flown.refused == "building 3: rubble behind the front door" and not flown.passed and commands == []
    assert "NOT FLOWN  scout-03" in capsys.readouterr().out


@pytest.mark.parametrize(("may_refuse", "names", "code"), [(True, "good refused", 0), (False, "good refused", 1), (True, "refused", 1), (True, "good refused bad", 1), (False, "good", 0)])
def test_what_was_not_flown_is_named(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str], may_refuse: bool, names: str, code: int) -> None:
    monkeypatch.setattr(flying, "fly", lambda flight, *_: Flown(flight.name, flight.name == "good", refused="no way" if flight.name == "refused" else ""))
    flights = [Flight(name) for name in names.split()]
    assert fly_all(flights, 1, may_refuse) == code
    assert (f"not flown: 1 of {len(flights)} (refused)" in capsys.readouterr().out) is ("refused" in names)


def test_somebody_walks_while_the_drone_comes_home() -> None:
    """Otherwise no flight in the full simulator shows that it meets them. The first goal comes about 17 s after the start, so the drone turns back 17 s after recall_after_s."""
    (flight,) = [f for f in TEST_GROUPS["dock"] if f.must_meet]
    assert flight.world is not None and flight.recall_after_s is not None and flight.operator in ("follow", "tour")
    walk, turns_back = Walk(make_world(sample(flight.world)).scene, flight.operator, flight.operator_seed, walk_config(flight.operator_start_s)), 17 + flight.recall_after_s
    seconds = sum(not walk.at(turns_back + t).standing for t in range(1, 21))
    assert seconds >= 8 and walk.at(turns_back).standing


def test_the_docking_tests_cover_what_can_go_wrong() -> None:
    flights = TEST_GROUPS["dock"]
    assert any(f.alone and f.operator == "stand" for f in flights)              # what the search for markers costs onboard is held against the budget
    assert all(f.expect_dock is (f.link_lost_after_s is None) for f in flights)  # without a radio it cannot dock


def test_standing_trials_differ_from_each_other() -> None:
    trials = standing_trials(30, list(range(24)), 0.5)
    assert len({(t.world, t.operator_seed) for t in trials}) == len({t.name for t in trials}) == 30
    assert all(t.operator == "stand" and t.expect_dock and not t.fault and t.link_lost_after_s is None and t.pace == 0.5 for t in trials)
    assert "--seed ${BUZZ_OPERATOR_SEED:-0}" in (Path(__file__).parents[2] / "compose.yaml").read_text(encoding="utf-8")  # the sensors on the chest are then others too


def test_the_rate_is_worked_out_over_all_trials(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    asked: list[list[str]] = []

    def run(args: list[str], *_: Any, **__: Any) -> CompletedProcess[str]:
        asked.append(args)
        return CompletedProcess(args, 0, stdout=json.dumps({"passed": True, "lines": ["2 of 3 trials", "and why"]}), stderr="")

    ends = [Flown("a", True, tmp_path / "a"), Flown("b", False, tmp_path / "b", void="the simulator froze"), Flown("c", False, refused="no way")]
    monkeypatch.setattr(flying, "RUNS", tmp_path)
    monkeypatch.setattr(flying, "run", run)
    monkeypatch.setattr(flying, "fly_each", lambda *_: ends)
    assert docking_rate([], 2) == 0 and "PASS  2 of 3 trials\n      and why" in capsys.readouterr().out
    assert json.loads(asked[0][-1]) == [{"name": "a", "folder": "a", "void": "", "refused": ""}, {"name": "b", "folder": "b", "void": "the simulator froze", "refused": ""},
                                        {"name": "c", "folder": "", "void": "", "refused": "no way"}]
