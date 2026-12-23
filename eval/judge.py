"""Plan and judge flights. Runs inside the simulator container, so the host needs no Python packages.

  python -m eval.judge plan <config.json> [meta.json]     prints {"mission": ..., "goals": [...]}
  python -m eval.judge flight <run folder> [meta.json]    prints {"passed": ..., "lines": [...]}, headline first
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

from eval.flight_report import detection_delay, judge, read_truth
from eval.goals import pick_goal, to_drone_frame
from eval.hover_report import load_bumps, load_run
from eval.map_picture import draw
from eval.map_report import judge_map, levels_visited
from sim.worldgen.metadata import load_scene
from station.mapping.layout import load_layout

Config = dict[str, Any]
MAX_ONBOARD_CORES, MAX_ONBOARD_MB, MAX_REACTION_MS = 1.0, 1024, 50  # docs/budgets.md
MAX_STATION_CORES, MAX_STATION_MB, MAX_UPDATE_MS = 4.0, 6144, 500
MAX_SLOWDOWN = 3.0      # slower than this, the computer cannot run the simulator and the drone in time
SLOWDOWN_SAMPLES = 25   # 5 s of sim/sensors/load_probe.py


def plan(config: Config, meta: Path | None) -> dict[str, Any]:
    """The mission text for the pilot, and the goals to check afterwards."""
    if not config["go"]:
        return {"mission": f"launch; hold {config['hold_s']}; land", "goals": []}
    assert meta is not None
    scene = load_scene(meta)
    goal = to_drone_frame(scene, pick_goal(scene, scene.seed, level=config.get("level", 0)))
    return {"mission": f"launch; go {goal[0]} {goal[1]} {goal[2]}; hold 2; home", "goals": [goal]}


def judge_hover(config: Config, folder: Path) -> tuple[list[str], str]:
    result = load_run(folder, min_hold_s=config["hold_s"])
    failures = list(result.failures)
    headline = (f"held {result.hold_s} s, rms {result.rms_horizontal_m} m, max {result.max_horizontal_m} m sideways, "
                f"{result.max_vertical_m} m vertical")
    if config["cameras"] and not (folder / "cameras.json").exists():
        failures.append("the cameras delivered no usable picture in flight")
    if config["bumps"]:
        bump = load_bumps(folder)
        # A shoved drone is supposed to move, so only the bump limits apply to its position.
        failures = [f for f in failures if "sideways" not in f and "height" not in f] + bump.failures
        headline = (f"{bump.bumps_felt} bumps, max offset {bump.max_offset_m} m, max tilt {bump.max_tilt_deg} deg, "
                    f"slowest recovery {bump.slowest_recovery_s} s")
    return failures, headline


def judge_trip(config: Config, folder: Path, meta: Path) -> tuple[list[str], str]:
    goals = [tuple(g) for g in config["goals"]] if config["needs_goal"] else []
    result = judge(folder, load_scene(meta), goals, config["expect_home"], may_back_out=bool(config["fault"]))
    failures, drift = list(result.failures), result.drift
    nearest = f"closest {result.closest_m} m to a {result.closest_to}" if result.closest_to else "never close to anything"
    headline = (f"{result.goals_reached}/{len(goals)} goals, {drift.travelled_m} m in {result.flight_s} s, {nearest}, "
                f"drift {drift.max_m} m ({drift.percent}%), {result.unseen_percent}% flown unseen, landed {result.landed_from_start_m} m from the start")
    if config["fault"]:
        delay = detection_delay(folder)
        headline += f", fault noticed after {delay} s"
        if not delay <= 1.0:
            failures.append("the fault was not noticed within 1 s")
    return failures, headline


def reaction_ms(track: Path) -> float:
    """From a depth picture to the command that takes it into account, in 99 of 100 cases.

    The pilot sends that command in the same step. At worst the picture has to wait for one portion of route planning.
    """
    with track.open(encoding="utf-8") as lines:
        rows = [row for row in csv.DictReader(lines) if None not in row.values()]
    worst = [sorted(float(row[name]) for row in rows)[int(0.99 * (len(rows) - 1))] for name in ("avoid_ms", "planning_ms")]
    return sum(worst)


def judge_budget(folder: Path, alone: bool) -> tuple[str, list[str]]:
    """What the onboard software cost, and which limits it broke.

    A second flight on the same computer makes the same work take up to half again as much processor time, because
    they share caches and cores. So processor time and latency only count for flights that had the computer alone.
    """
    try:
        usage = json.loads((folder / "onboard_usage.json").read_text(encoding="utf-8"))
        reaction = reaction_ms(folder / "track.csv")
    except (OSError, ValueError, KeyError, IndexError):
        return "no CPU and memory figures were saved", ["budget unknown"]
    report = (f"onboard used {usage['cores']:.2f} cores (vision {usage['vision_cores']:.2f}) and {usage['peak_mb']:.0f} MB, "
              f"depth picture to command {reaction:.0f} ms{'' if alone else ', next to another flight'}")
    failures = []
    if usage["vision_cores"] < 0:
        failures.append("the vision program crashed")
    if usage["peak_mb"] > MAX_ONBOARD_MB:
        failures.append(f"over the onboard budget of {MAX_ONBOARD_MB} MB")
    if alone and usage["cores"] > MAX_ONBOARD_CORES:
        failures.append(f"over the onboard budget of {MAX_ONBOARD_CORES} core")
    if alone and reaction > MAX_REACTION_MS:
        failures.append(f"over the onboard budget of {MAX_REACTION_MS} ms from depth picture to command")
    return report, failures


def judge_station(folder: Path, meta: Path) -> tuple[list[str], list[str]]:
    """The map the station drew during the flight against the true building, and what it cost. Returns report lines and failures."""
    try:
        scene, layout = load_scene(meta), load_layout(folder / "map.npz")
        usage = json.loads((folder / "station_usage.json").read_text(encoding="utf-8"))
        rows = [json.loads(line) for line in (folder / "station.jsonl").read_text(encoding="utf-8").splitlines()]
        updates = sorted(row["add_ms"] + row["refresh_ms"] for row in rows)
        update_ms = updates[int(0.99 * (len(updates) - 1))]
    except (OSError, ValueError, KeyError, IndexError) as error:
        return [], [f"the station saved no map ({type(error).__name__})"]
    path = read_truth(folder / "truth.csv")[1]
    report = judge_map(scene, layout, levels_visited(scene, path))
    draw(scene, layout, path, folder / "map.png")
    (folder / "map.json").write_text(json.dumps(report.as_dict(), indent=2), encoding="utf-8")
    cores = usage["cpu_s"] / usage["seconds"]
    lines = [f"map: {100 * report.walls_right:.1f}% of {sum(s.wall_cells for s in report.storeys)} wall cells within 15 cm, "
             f"{100 * report.walls_found:.0f}% of the walls next to seen space found, floors at {[s.floor_z for s in layout.storeys]} m",
             f"station used {cores:.2f} cores and {usage['peak_mb']} MB, {update_ms:.0f} ms per map update, {usage['scans']} scans"]
    failures = [f"map: {problem}" for problem in report.problems]
    if cores > MAX_STATION_CORES or usage["peak_mb"] > MAX_STATION_MB or update_ms > MAX_UPDATE_MS:
        failures.append(f"over the station budget of {MAX_STATION_CORES:.0f} cores, {MAX_STATION_MB} MB or {MAX_UPDATE_MS} ms per update")
    return lines, failures


def slowdown(folder: Path) -> float | None:
    """How many times slower the computer was in its worst 5 s than at its best during this flight. None if unknown."""
    try:
        work = [float(line) for line in (folder / "load.csv").read_text(encoding="utf-8").splitlines()[1:-1]]
    except (OSError, ValueError):
        return None
    if len(work) < SLOWDOWN_SAMPLES:
        return None
    windows = [sum(work[i:i + SLOWDOWN_SAMPLES]) / SLOWDOWN_SAMPLES for i in range(len(work) - SLOWDOWN_SAMPLES + 1)]
    return max(windows) / min(work)


def judge_flight(folder: Path, meta: Path | None) -> dict[str, Any]:
    config = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    try:
        failures, headline = judge_trip(config, folder, meta) if config["go"] and meta else judge_hover(config, folder)
    except (OSError, IndexError, ValueError, KeyError) as error:
        failures, headline = ["no usable logs"], f"no usable logs ({type(error).__name__}: {error})"
    lines = [headline, *(f for f in failures if f != "no usable logs")]
    slower = slowdown(folder)
    if config["cameras"]:
        report, over = judge_budget(folder, alone=config.get("alone", False))
        failures += over
        lines += [f"{report}, computer up to {slower:.1f} times slower than idle" if slower else report, *over]
        if meta and config["go"]:
            told, wrong = judge_station(folder, meta)
            failures += wrong
            lines += [*told, *wrong]
    return {"passed": not failures, "lines": lines, "overloaded": slower is not None and slower > MAX_SLOWDOWN, "slowdown": slower}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=["plan", "flight"])
    parser.add_argument("path", type=Path)
    parser.add_argument("meta", type=Path, nargs="?")
    args = parser.parse_args()
    if args.what == "plan":
        print(json.dumps(plan(json.loads(args.path.read_text(encoding="utf-8")), args.meta)))
    else:
        print(json.dumps(judge_flight(args.path, args.meta)))


if __name__ == "__main__":
    main()
