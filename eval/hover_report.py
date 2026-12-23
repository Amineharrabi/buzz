"""Judge a hover flight from simulator truth and the onboard event log."""

from __future__ import annotations

import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

MIN_HOLD_S = 30.0
MAX_ERROR_M = 0.10
LANDED_HEIGHT_M = 0.05


@dataclass(frozen=True)
class HoverResult:
    passed: bool
    failures: list[str]
    hold_s: float
    height_m: float
    rms_horizontal_m: float
    max_horizontal_m: float
    max_vertical_m: float
    max_tilt_deg: float
    samples: int


def _tilt_deg(qx: float, qy: float) -> float:
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (qx * qx + qy * qy)))))


def evaluate(truth: list[dict[str, float]], events: list[dict[str, object]], height_m: float = 1.0,
             min_hold_s: float = MIN_HOLD_S) -> HoverResult:
    """Errors are measured against the true takeoff point, so estimator drift counts too."""
    phases: dict[str, float] = {}
    for e in events:
        phases.setdefault(str(e["phase"]), float(str(e["time_s"])))
    failures: list[str] = []
    if "done" not in phases:
        reasons = [str(e["reason"]) for e in events if e.get("reason")]
        failures.append(f"mission did not finish: {reasons[-1] if reasons else 'no reason logged'}")
    if "idle" not in phases or not truth:
        failures.append("never reached the hold point" if truth else "no truth data recorded")
        return HoverResult(False, failures, 0.0, height_m, *([math.nan] * 4), len(truth))
    start = phases["idle"]
    end = phases.get("landing", truth[-1]["time_s"])
    ground = truth[0]
    hold = [row for row in truth if start <= row["time_s"] <= end]
    if len(hold) < 2:
        failures.append("no truth samples during the hold (clocks do not match?)")
        return HoverResult(False, failures, 0.0, height_m, *([math.nan] * 4), len(truth))
    horizontal = [math.hypot(r["x"] - ground["x"], r["y"] - ground["y"]) for r in hold]
    vertical = [abs(r["z"] - ground["z"] - height_m) for r in hold]
    tilt = [_tilt_deg(r["qx"], r["qy"]) for r in hold]
    hold_s = hold[-1]["time_s"] - hold[0]["time_s"]
    if hold_s < min_hold_s - 0.1:
        failures.append(f"held only {hold_s:.1f} s")
    if max(horizontal) > MAX_ERROR_M:
        failures.append(f"moved {max(horizontal):.2f} m sideways")
    if max(vertical) > MAX_ERROR_M:
        failures.append(f"height was off by {max(vertical):.2f} m")
    if truth[-1]["z"] - ground["z"] > LANDED_HEIGHT_M:
        failures.append(f"ended {truth[-1]['z'] - ground['z']:.2f} m above the ground")
    rms = math.sqrt(sum(h * h for h in horizontal) / len(horizontal))
    return HoverResult(not failures, failures, round(hold_s, 2), height_m, round(rms, 4), round(max(horizontal), 4),
                       round(max(vertical), 4), round(max(tilt), 2), len(hold))


@dataclass(frozen=True)
class BumpResult:
    passed: bool
    failures: list[str]
    bumps_felt: int
    max_offset_m: float
    max_tilt_deg: float
    slowest_recovery_s: float


BUMP_MAX_OFFSET_M = 0.40
BUMP_MAX_TILT_DEG = 45.0
BUMP_RECOVERY_S = 2.0
BUMP_WINDOW_S = 4.0
SETTLED_M = 0.05


def evaluate_bumps(truth: list[dict[str, float]], bumps: list[dict[str, float]], hold_end_s: float) -> BumpResult:
    """After each shove the drone must stay close and settle back near the hold point quickly.

    Only time before hold_end_s counts, because landing moves the drone on purpose.
    """
    failures: list[str] = []
    offsets, tilts, recoveries = [0.0], [0.0], [0.0]
    felt = 0
    for number, bump in enumerate(bumps, start=1):
        start, end = bump["requested_at_s"], min(bump["requested_at_s"] + BUMP_WINDOW_S, hold_end_s)
        window = [r for r in truth if start <= r["time_s"] <= end]
        if not window or end - start < BUMP_WINDOW_S - 0.5:
            failures.append(f"bump {number} came too close to landing to judge")
            continue
        origin = window[0]
        distance = [math.hypot(r["x"] - origin["x"], r["y"] - origin["y"], r["z"] - origin["z"]) for r in window]
        # The shove lands a moment after the request, so time it from the first real movement.
        hit = next((i for i, d in enumerate(distance) if d > 0.01), None)
        if hit is None:
            failures.append(f"bump {number} did not move the drone, so nothing was tested")
            continue
        felt += 1
        last_far = max((i for i, d in enumerate(distance) if d > SETTLED_M), default=hit)
        offsets.append(max(distance))
        tilts.append(max(_tilt_deg(r["qx"], r["qy"]) for r in window))
        recoveries.append(window[last_far]["time_s"] - window[hit]["time_s"])
    if felt == 0:
        failures.append("no bump reached the drone")
    if max(offsets) > BUMP_MAX_OFFSET_M:
        failures.append(f"pushed {max(offsets):.2f} m away")
    if max(tilts) > BUMP_MAX_TILT_DEG:
        failures.append(f"tilted {max(tilts):.0f} degrees")
    if max(recoveries) > BUMP_RECOVERY_S:
        failures.append(f"needed {max(recoveries):.1f} s to settle")
    return BumpResult(not failures, failures, felt, round(max(offsets), 3), round(max(tilts), 1), round(max(recoveries), 2))


def _read_truth(folder: Path) -> list[dict[str, float]]:
    with (folder / "truth.csv").open(encoding="utf-8") as file:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(file) if None not in row.values()]


def _read_lines(path: Path) -> list[dict[str, object]]:
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line] if path.exists() else []


def load_bumps(folder: Path) -> BumpResult:
    """Judge the bump part of a run folder, and save bump_result.json next to the logs."""
    bumps = [{k: float(str(v)) for k, v in row.items()} for row in _read_lines(folder / "bumps.jsonl")]
    landing = [float(str(e["time_s"])) for e in _read_lines(folder / "events.jsonl") if e["phase"] == "landing"]
    result = evaluate_bumps(_read_truth(folder), bumps, landing[0] if landing else math.inf)
    (folder / "bump_result.json").write_text(json.dumps(asdict(result), indent=2), encoding="utf-8")
    return result


def load_run(folder: Path, min_hold_s: float = MIN_HOLD_S) -> HoverResult:
    """Read truth.csv and events.jsonl from a run folder, and save result.json next to them."""
    truth, events = _read_truth(folder), _read_lines(folder / "events.jsonl")
    result = evaluate(truth, events, min_hold_s=min_hold_s)
    (folder / "result.json").write_text(json.dumps(asdict(result), indent=2), encoding="utf-8")
    return result
