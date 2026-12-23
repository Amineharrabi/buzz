"""The evaluator must fail bad flights, not only pass good ones."""

from __future__ import annotations

import math

import pytest

from eval.hover_report import evaluate, evaluate_bumps
from sim.truth.recorder import parse_odometry

Row = dict[str, float]


def _flight(offset: float = 0.0, height: float = 1.0, hold_s: float = 30.0, end_z: float = 0.0175) -> tuple[list[Row], list[dict[str, object]]]:
    ground: Row = {"x": 0.0, "y": 0.0, "z": 0.0175, "qw": 1.0, "qx": 0.0, "qy": 0.0, "qz": 0.0}
    rows = [{**ground, "time_s": 1.0}]
    rows += [{**ground, "time_s": 10 + i * 0.02, "x": offset, "z": 0.0175 + height} for i in range(int(hold_s / 0.02) + 1)]
    rows.append({**ground, "time_s": 12 + hold_s, "z": end_z})
    events: list[dict[str, object]] = [
        {"time_s": 10.0, "phase": "holding", "reason": ""},
        {"time_s": 10.0 + hold_s, "phase": "landing", "reason": ""},
        {"time_s": 12.0 + hold_s, "phase": "done", "reason": ""},
    ]
    return rows, events


def test_steady_hover_passes() -> None:
    result = evaluate(*_flight(offset=0.03))
    assert result.passed, result.failures
    assert result.rms_horizontal_m == pytest.approx(0.03, abs=1e-3)


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"offset": 0.30}, "sideways"),
        ({"height": 0.7}, "height"),
        ({"hold_s": 12.0}, "held only"),
        ({"end_z": 0.9}, "above the ground"),
    ],
)
def test_bad_flights_fail(kwargs: dict[str, float], message: str) -> None:
    result = evaluate(*_flight(**kwargs))
    assert not result.passed
    assert any(message in f for f in result.failures)


def test_aborted_mission_fails_with_its_reason() -> None:
    rows, events = _flight()
    events[-1] = {"time_s": 42.0, "phase": "aborted", "reason": "position estimate lost"}
    result = evaluate(rows, events)
    assert not result.passed
    assert "position estimate lost" in result.failures[0]


def test_missing_truth_fails_instead_of_passing() -> None:
    assert not evaluate([], _flight()[1]).passed


def test_mismatched_clocks_fail() -> None:
    rows, events = _flight()
    shifted = [{**r, "time_s": r["time_s"] + 1000} for r in rows]
    assert not evaluate(shifted, events).passed


def test_odometry_parser_fills_omitted_zero_fields() -> None:
    row = parse_odometry('{"header":{"stamp":{"sec":"3","nsec":500000000}},"pose":{"position":{"z":1.5},"orientation":{"w":1}}}')
    assert row["time_s"] == pytest.approx(3.5)
    assert (row["x"], row["z"], row["qw"]) == (0.0, 1.5, 1.0)
    assert not math.isnan(row["qx"])


HOLD_END = 30.0


def _bumped(peak: float, settle_s: float) -> list[Row]:
    """Pushed out to `peak` 0.3 s after the request, then back in a straight line."""
    rows = []
    for i in range(300):
        t = i * 0.02
        offset = 0.0 if t < 0.3 else max(0.0, peak * (1 - (t - 0.3) / settle_s))
        rows.append({"time_s": 20 + t, "x": 0.0, "y": offset, "z": 1.0, "qw": 1.0, "qx": 0.0, "qy": 0.0, "qz": 0.0})
    return rows


def test_quick_recovery_passes() -> None:
    result = evaluate_bumps(_bumped(0.2, 1.5), [{"requested_at_s": 20.0}], HOLD_END)
    assert result.passed, result.failures
    assert result.bumps_felt == 1


def test_large_or_slow_excursions_fail() -> None:
    assert not evaluate_bumps(_bumped(0.6, 1.5), [{"requested_at_s": 20.0}], HOLD_END).passed
    assert not evaluate_bumps(_bumped(0.3, 5.0), [{"requested_at_s": 20.0}], HOLD_END).passed


def test_a_bump_that_never_landed_is_a_failure_not_a_pass() -> None:
    assert not evaluate_bumps(_bumped(0.0, 1.0), [{"requested_at_s": 20.0}], HOLD_END).passed
    assert not evaluate_bumps(_bumped(0.2, 1.0), [], HOLD_END).passed


def test_landing_is_not_mistaken_for_a_slow_recovery() -> None:
    rows = _bumped(0.2, 1.0) + [{**_bumped(0.0, 1.0)[0], "time_s": 26 + i * 0.02, "z": 1.0 - i * 0.02} for i in range(50)]
    assert evaluate_bumps(rows, [{"requested_at_s": 20.0}], hold_end_s=25.9).passed


def test_a_bump_right_before_landing_cannot_pass() -> None:
    result = evaluate_bumps(_bumped(0.2, 1.0), [{"requested_at_s": 20.0}], hold_end_s=21.0)
    assert not result.passed
    assert "too close to landing" in result.failures[0]
