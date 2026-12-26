"""The judge of dockings has to see the truth, whatever the drone claims, and it has to be able to fail."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np
import pytest

from eval import dock_report
from eval.dock_report import (LANDS_BESIDE, LOST, MET, MISSED, NEVER_NEAR, NOBODY_WALKED, DockResult, Track, dock_failures, dock_frame, dock_line, judge_dock,
                              judge_rate, landed_beside, proves_meeting, read_track, save, turned_back)

STEP = 0.02
TOP = 0.025               # of the guides
Knots = list[tuple[float, float]]  # time and value, straight in between


@dataclass(frozen=True)
class Script:
    """A made-up flight, in the dock's frame. The operator walks north from 10 to 20 s at 1 m/s. The drone takes off at 2 s, comes along, and docks from 30 s on."""

    ahead: Knots
    up: Knots
    left: Knots
    walk: Knots
    events: list[tuple[float, str, str]]

    def track(self) -> Track:
        t = np.arange(0.0, 45.0, STEP)
        north, zero = np.interp(t, *zip(*self.walk)), np.zeros_like(t)
        dock, facing = np.stack([np.full_like(t, 2.0), north, np.full_like(t, 1.35)], -1), np.full_like(t, math.pi / 2)
        ahead, left, up = (np.interp(t, *zip(*knots)) for knots in (self.ahead, self.left, self.up))
        turned = np.stack([np.cos(facing / 2), zero, zero, np.sin(facing / 2)], -1)
        return Track.of(t, dock + np.stack([-left, ahead, up], -1), turned, dock, facing, self.events)


GOOD = Script(ahead=[(3, 0.0), (5, 1.2), (30, 1.2), (36, 0.008)], up=[(2, 0.0), (3, 0.2), (36, 0.2), (38, 0.0)], left=[(0, 0.0)], walk=[(10, 0.0), (20, 10.0)],
              events=[(2, "climbing", ""), (5, "returning", ""), (9, "following", ""), (30, "docking", "approach"), (32, "docking", "align"), (36, "docking", "down"),
                      (38, "landing", "docked"), (38.2, "done", "docked")])


def judged(script: Script) -> DockResult:
    return judge_dock(script.track())


def test_a_good_flight_has_nothing_wrong() -> None:
    result = judged(GOOD)
    assert result.docked and result.seated and dock_failures(result, must_meet=True) == []
    assert result.off_m == pytest.approx(0.008, abs=1e-3) and result.above_m == pytest.approx(0.0, abs=1e-3)
    assert result.came_down_off_m == pytest.approx(0.008, abs=1e-3) and result.tries == 1
    assert result.meeting == MET and result.met_m == pytest.approx(1.2, abs=0.01) and result.kept_m == pytest.approx(1.2, abs=0.01)
    assert result.walked_s == pytest.approx(10.0, abs=0.7) and result.on_walker_m_s == pytest.approx(0.0, abs=0.01)
    assert "met the walking operator to within 1.2 m" in dock_line(result)


# In the dock.

def test_beside_the_seat_is_not_docked() -> None:
    result = judged(replace(GOOD, left=[(30, 0.0), (36, 0.03)]))
    assert not result.docked and not result.seated and "not in the dock: 3.1 cm" in dock_failures(result)[0]


def test_what_only_the_guides_put_right_is_told() -> None:
    result = judged(replace(GOOD, left=[(30, 0.0), (36, 0.024), (37.75, 0.024), (38, 0.001)]))
    assert result.seated and not result.docked and result.came_down_off_m == pytest.approx(0.025, abs=2e-3)
    assert "only the guides put it right" in dock_failures(result)[0]


def test_hovering_over_the_seat_is_not_docked() -> None:
    assert not judged(replace(GOOD, up=[(2, 0.0), (3, 0.2), (36, 0.2), (38, 0.05)])).seated


def test_every_try_is_counted() -> None:
    again = [(33.0, "docking", "back_off"), (34.0, "docking", "align")]
    assert judged(replace(GOOD, events=sorted([*GOOD.events, *again]))).tries == 2


# Never on somebody who walks.

def test_coming_down_on_somebody_who_walks_is_a_failure() -> None:
    result = judged(replace(GOOD, walk=[(10, 0.0), (20, 10.0), (36, 10.0), (45, 19.0)]))
    assert result.docked and result.on_walker_m_s == pytest.approx(1.0, abs=0.05)
    assert any("while the operator moved at 1.0 m/s" in f for f in dock_failures(result))


@pytest.mark.parametrize(("leaves_at", "fails"), [(35.0, False), (38.5, True)])
def test_the_drone_has_to_leave_when_they_set_off(leaves_at: float, fails: bool) -> None:
    """The operator sets off at 34 s, with the drone 0.2 m from the dock."""
    result = judged(replace(GOOD, ahead=[(3, 0.0), (5, 1.2), (30, 1.2), (33, 0.2), (leaves_at, 0.2), (leaves_at + 1, 1.2)], up=[(2, 0.0), (3, 0.2)],
                            walk=[(10, 0.0), (20, 10.0), (34, 10.0), (45, 21.0)]))
    assert any("after the operator had set off" in f for f in dock_failures(result)) is fails


# Meeting somebody who walks.

def test_a_flight_in_which_nobody_walked_proves_nothing() -> None:
    result = judged(replace(GOOD, walk=[(0, 0.0)]))
    assert result.meeting == NOBODY_WALKED and math.isnan(result.met_m) and not proves_meeting(result)
    assert dock_failures(result) == [] and "says nothing about meeting them" in dock_line(result)
    assert "did not walk while the drone came home, so this proves nothing" in dock_failures(result, must_meet=True)[0]


def test_walking_before_it_comes_home_does_not_count() -> None:
    assert judged(replace(GOOD, events=[(2, "climbing", ""), (5, "going", ""), (25, "returning", ""), *GOOD.events[3:]])).meeting == NOBODY_WALKED


def test_turning_on_the_spot_is_not_walking() -> None:
    track = judge_dock(replace_facing(replace(GOOD, walk=[(0, 0.0)]).track()))
    assert track.meeting == NOBODY_WALKED


def replace_facing(track: Track) -> Track:
    """The operator turns once around the middle of their body from 10 to 14 s, which carries the dock along at 0.4 m/s."""
    facing = np.interp(track.time_s, [10, 14], [math.pi / 2, 2.5 * math.pi])
    out = np.stack([np.cos(facing), np.sin(facing)], -1)
    dock = track.dock.copy()
    dock[:, :2] = np.array([2.0, -0.24]) + 0.24 * out
    return replace(track, dock=dock, facing=facing)


def test_never_near_proves_nothing_but_hanging_back_is_a_failure() -> None:
    far = judged(replace(GOOD, ahead=[(3, 0.0), (5, 8.0), (25, 8.0), (30, 1.2), (36, 0.0)]))
    assert far.meeting == NEVER_NEAR and not proves_meeting(far) and dock_failures(far) == []
    assert "no closer than 8.0 m before the operator stopped, so this proves nothing" in dock_failures(far, must_meet=True)[0]
    back = judged(replace(GOOD, ahead=[(3, 0.0), (5, 2.5), (25, 2.5), (30, 1.2), (36, 0.0)]))
    assert back.meeting == MISSED and "no closer than 2.5 m to the walking operator" in dock_failures(back)[0]


@pytest.mark.parametrize(("until", "word"), [(16.0, MET), (24.0, LOST)])
def test_after_meeting_them_it_may_not_lose_them(until: float, word: str) -> None:
    """They walk past it, and it takes a while to turn round. More than 5 s beyond 3 m are too long."""
    result = judged(replace(GOOD, ahead=[(3, 0.0), (5, 1.2), (12, 1.2), (13, 3.5), (until, 3.5), (until + 1, 1.2), (30, 1.2), (36, 0.0)]))
    assert result.meeting == word and result.kept_m == pytest.approx(3.5, abs=0.01)
    assert any("then lost them" in f for f in dock_failures(result)) is (word == LOST)


def test_losing_them_while_it_holds_its_place_counts_too() -> None:
    blind = [(2, "climbing", ""), (5, "returning", ""), (9, "following", ""), (13, "holding", ""), (26, "following", ""), *GOOD.events[3:]]
    assert judged(replace(GOOD, ahead=[(3, 0.0), (5, 1.2), (12, 1.2), (13, 6.0), (25, 6.0), (27, 1.2), (30, 1.2), (36, 0.0)], events=blind)).meeting == LOST


# Nobody is touched.

@pytest.mark.parametrize("phase", ["climbing", "going", "holding", "backing_out", "following", "docking"])
def test_touching_the_body_is_a_failure_whatever_the_drone_is_doing(phase: str) -> None:
    through = [(3, 0.2), (4, 0.2), (4.2, -0.3), (4.4, -0.3), (4.6, 0.2), (5, 1.2), (30, 1.2), (36, 0.0)]
    result = judged(replace(GOOD, ahead=through, events=[(2, "climbing", ""), (3.9, phase, ""), *GOOD.events[1:]]))
    assert result.nearest_m == 0.0 and result.nearest_to in ("operator_torso", "operator_head", "operator_board") and result.nearest_while == phase
    assert any(f"while {phase}" in f and "touched the operator's" in f for f in dock_failures(result))


def test_the_gap_is_measured_from_the_hull() -> None:
    result = judged(replace(GOOD, left=[(5, 0.0), (6, 1.0), (7, 1.0), (8, 0.0)], ahead=[(3, 0.0), (5, 1.2), (6, -0.2), (7, -0.2), (8, 1.2), (30, 1.2), (36, 0.0)]))
    assert result.nearest_m < 1.0 - 0.225 - 0.05 + 0.01  # half a torso and half a drone


def test_ledge_and_guides_may_only_be_touched_from_above() -> None:
    assert judged(GOOD).nearest_m > 0.0  # it sat in the seat, took off from there and came back
    below = judged(replace(GOOD, up=[(2, 0.0), (3, 0.2), (12, 0.2), (13, 0.0), (36, 0.0), (38, 0.0)], ahead=[(3, 0.0), (5, 1.2), (30, 1.2), (36, 0.1), (38, 0.0)]))
    assert below.nearest_m == 0.0 and below.nearest_to in ("operator_guide_front", "operator_ledge") and below.nearest_while == "docking"


# Without a radio or cameras.

def test_without_a_radio_it_lands_in_front_of_where_it_last_knew_them() -> None:
    lands = replace(GOOD, ahead=[(3, 0.0), (5, 1.2)], up=[(2, 0.0), (3, 0.2), (30, 0.2), (32, -1.33)],
                    events=[(2, "climbing", ""), (5, "returning", ""), (25, "following", ""), (30, "landing", ""), (32, "aborted", "")])
    beside = judge_dock(lands.track(), known_s=22.0)
    assert dock_failures(beside, expect_dock=False) == [] and dock_failures(beside) != []
    assert beside.landed_off_m == pytest.approx(1.2, abs=0.01) and beside.clear_m > 0.5
    # What they did after the last news is not the drone's fault, but it has to go where it knew them to be.
    assert judge_dock(lands.track(), known_s=15.0).landed_off_m == pytest.approx(6.2, abs=0.1)
    assert "from where it last knew the operator" in landed_beside(judge_dock(lands.track(), known_s=15.0))[0]
    # They walk away from it on its way home, but it hears nothing of that.
    behind = judge_dock(replace(lands, ahead=[(3, 0.0), (5, 1.2), (12, 1.2), (13, 6.0), (27, 6.0), (29, 1.2)]).track(), known_s=22.0)
    assert behind.meeting == LOST and dock_failures(behind, expect_dock=False) == []
    near = judge_dock(replace(lands, ahead=[(3, 0.0), (5, 1.2), (28, 1.2), (30, 0.1)]).track(), known_s=22.0)
    assert any("m from the operator's body" in f for f in landed_beside(near))


def test_docking_without_a_radio_is_not_right_either() -> None:
    assert "docked although it could not know enough for that" in dock_failures(judged(GOOD), expect_dock=False)


def test_the_reasons_are_those_of_the_navigator() -> None:
    source = (Path(__file__).parents[2] / "onboard" / "buzz_core" / "src" / "navigator.cpp").read_text(encoding="utf-8")
    assert [reason for reason in LANDS_BESIDE if f'"{reason}"' not in source] == []


# Files.

def write(folder: Path, name: str, t: np.ndarray, at: np.ndarray, yaw: np.ndarray) -> None:
    rows = [f"{a:.3f},{p[0]:.5f},{p[1]:.5f},{p[2]:.5f},{math.cos(y / 2):.6f},0,0,{math.sin(y / 2):.6f}" for a, p, y in zip(t, at, yaw, strict=True)]
    (folder / name).write_text("\n".join(["time_s,x,y,z,qw,qx,qy,qz", *rows]) + "\n", encoding="utf-8")


def write_run(folder: Path, script: Script = GOOD) -> None:
    track = script.track()
    write(folder, "operator.csv", track.time_s, track.dock, track.facing)
    late = track.time_s >= 1.0  # PX4 needs a while before there is a drone
    write(folder, "truth.csv", track.time_s[late], dock_report._places(track)[late], track.facing[late])
    (folder / "events.jsonl").write_text("\n".join(json.dumps({"time_s": a, "phase": b, "dock_phase": c, "home_cause": "asked", "reason": ""}) for a, b, c in script.events),
                                         encoding="utf-8")


def test_the_files_of_the_full_simulator_say_the_same(tmp_path: Path) -> None:
    write_run(tmp_path)
    read, made = asdict(judge_dock(read_track(tmp_path))), asdict(judged(GOOD))
    for name, value in made.items():
        assert read[name] == (pytest.approx(value, abs=2e-3) if isinstance(value, float) else value), name


def test_places_and_turns_as_seen_from_the_dock() -> None:
    at, yaw = np.array([[1.0, 2.0, 3.0]]), np.array([math.pi / 2])
    assert dock_frame(at, yaw, np.array([[1.0, 2.5, 3.1]]))[0] == pytest.approx([0.5, 0.0, 0.1])
    north = np.array([[math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)]])
    assert turned_back(yaw, north)[0] == pytest.approx([1.0, 0.0, 0.0, 0.0])


# The rate over many trials in the full simulator.

def trials(folder: Path, good: int, bad: int, void: int = 0, refused: int = 0) -> list[dict[str, str]]:
    out, beside = [], judged(replace(GOOD, left=[(30, 0.0), (36, 0.03)]))
    for k in range(good + bad + void + refused):
        name = f"stand-{k:02d}"
        (folder / name).mkdir()
        save(judged(GOOD) if k < good or k >= good + bad else beside, folder / name)
        out.append({"name": name, "folder": name, "void": "the simulator froze" if good + bad <= k < good + bad + void else "", "refused": "no way" if k >= good + bad + void else ""})
    return out


@pytest.mark.parametrize(("good", "bad", "void", "refused", "passes"), [(18, 2, 0, 0, True), (17, 3, 0, 0, False), (17, 1, 2, 0, False), (9, 1, 0, 3, True), (0, 0, 0, 2, False)])
def test_nine_of_ten_have_to_dock(tmp_path: Path, good: int, bad: int, void: int, refused: int, passes: bool) -> None:
    passed, lines = judge_rate(trials(tmp_path, good, bad, void, refused), tmp_path)
    assert passed is passes and lines[0].startswith(f"{good} of {good + bad + void} trials")
    assert sum("not in the dock" in line for line in lines) == bad and sum("void every time" in line for line in lines) == void
    assert sum("not flown, and not counted" in line for line in lines) == refused


def test_a_single_touch_is_too_many_and_missing_logs_are_not_docked(tmp_path: Path) -> None:
    listed = trials(tmp_path, 20, 0)
    save(replace(judged(GOOD), nearest_m=0.0, nearest_to="operator_torso", nearest_while="following"), tmp_path / "stand-03")
    passed, lines = judge_rate(listed, tmp_path)
    assert not passed and "stand-03: touched the operator's torso while following" in lines
    save(judged(GOOD), tmp_path / "stand-03")
    assert judge_rate(listed, tmp_path)[0]
    (tmp_path / "stand-03" / "dock.json").unlink()
    assert judge_rate(listed, tmp_path)[1][0].startswith("19 of 20")
