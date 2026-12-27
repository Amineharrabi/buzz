"""Plan and judge flights. Runs inside the simulator container, so the host needs no Python packages.

  python -m eval.judge plan <config.json> [meta.json]     prints {"mission": ..., "goals": [...]}, or {"refused": why} if the operator cannot do that there
  python -m eval.judge flight <run folder> [meta.json]    prints {"passed": ..., "lines": [...]}, headline first
  python -m eval.judge rate <folder of runs> --trials <JSON>   the same for many trials with a standing operator, see docking_rate in runner/flying.py
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any

from eval.coverage import explored
from eval.dock_report import LANDS_BESIDE, DockResult, dock_failures, dock_line, judge_dock, judge_rate, read_track, save
from eval.flight_report import Home, detection_delay, judge, read_truth
from eval.goals import pick_goal, to_drone_frame
from eval.heat_report import judge_heat
from eval.hover_report import load_bumps, load_run
from eval.map_picture import draw
from eval.map_report import judge_map, levels_visited
from eval.phone_report import judge_phone
from sim.person.mover import walk_config
from sim.person.route import NoWay
from sim.person.walk import Walk
from sim.worldgen.metadata import load_scene
from station.mapping.layout import load_layout

Config = dict[str, Any]
MAX_ONBOARD_CORES, MAX_ONBOARD_MB, MAX_REACTION_MS = 0.65, 1024, 50  # docs/budgets.md. Cores: as on a computer that does nothing else, not even simulate
MAX_VISION_MS = 130     # per picture, also as on an idle computer. In 28 flights it was 35 to 95
MAX_STATION_CORES, MAX_STATION_MB, MAX_UPDATE_MS = 4.0, 6144, 500
RESERVE = 0.20          # of the battery, never to be used
LONGEST_FLIGHT_S = 900.0
LINK_PATIENCE_S = 8.0       # after so long without the station the drone comes home
MAX_SLOWDOWN = 3.5      # slower than this, the computer cannot run the simulator and the drone in time
SLOWDOWN_SAMPLES = 25   # 5 s of sim/sensors/load_probe.py
STILL_MS = 40.0         # of simulated time in which every program stood still. After that, PX4 has added up its motion wrongly, see D64
FAIR_PART = 0.3         # of a storey's reachable floor. Less can be seen from the stairs
LATE_MS, MAX_LATE = 300, 0.02  # of simulated time: pictures worked out later than this hardly help the autopilot, and it may be this share of them


def plan(config: Config, meta: Path | None) -> dict[str, Any]:
    """The mission text for the pilot, and the goals to check afterwards."""
    if config.get("scout"):
        plan_ = {"mission": "hold 0", "goals": []}  # everything comes from the station
        return {**plan_, **with_operator(config, meta)} if config.get("operator") else plan_
    if not config["go"]:
        return {"mission": f"launch; hold {config['hold_s']}; land", "goals": []}
    assert meta is not None
    scene = load_scene(meta)
    goal = to_drone_frame(scene, pick_goal(scene, scene.seed, level=config.get("level", 0)))
    return {"mission": f"launch; go {goal[0]} {goal[1]} {goal[2]}; hold 2; home", "goals": [goal]}


def with_operator(config: Config, meta: Path | None) -> dict[str, Any]:
    """How high the dock is. Rubble may be in the operator's way. Then there is nothing to fly, and that is better known before the simulator starts."""
    if meta is None:
        return {"refused": "an operator needs a building to walk in"}
    scene = load_scene(meta)
    try:
        Walk(scene, config["operator"], config["operator_seed"], walk_config(config["operator_start_s"]))
    except NoWay as error:
        return {"refused": str(error)}
    return {"dock_height_m": scene.start[2]}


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


def scout_failures(events: list[Any], charge: list[float], home_cause: str) -> list[str]:
    """What must hold on every exploring flight, whatever went wrong on it. charge is the true one, not what the drone believed."""
    failures = []
    cause = events[-1]["home_cause"]
    if home_cause and cause != home_cause:
        failures.append(f"came home because of {cause}, not {home_cause}")
    if min(charge) < RESERVE:
        failures.append(f"broke the battery reserve: only {100 * min(charge):.0f}% left")
    return failures


def fault_missing(config: Config, fault: dict[str, Any] | None, charge: list[tuple[float, float]], turned_s: float) -> list[str]:
    """A flight proves nothing about a fault that did not happen, or only after the drone had turned back at turned_s.

    charge is the true one, as (time, share) pairs.
    """
    kind = config["fault"]
    if not kind:
        return []
    if fault is None or fault["kind"] != kind:
        return [f"the planned fault, {kind}, did not happen, so this proves nothing"]
    if kind == "blocked" and not fault["done"]:
        return ["the simulator did not let the rubble fall, so this proves nothing"]
    if fault["time_s"] > turned_s:
        return [f"the planned fault, {kind}, came after the drone had turned back, so this proves nothing"]
    after = [c for t, c in charge if fault["time_s"] + 0.3 < t < fault["time_s"] + 2.0]
    if kind == "battery" and (not after or after[0] > config["charge_after"] + 0.01):
        return ["the battery did not fail, so this proves nothing"]
    return []


def dropout_failures(config: Config, events: list[dict[str, Any]]) -> list[str]:
    """After a radio link that was only gone for a while, the drone has to turn round again and carry on."""
    if config.get("link_lost_after_s") is None or config.get("link_lost_for_s", math.inf) >= LONGEST_FLIGHT_S:
        return []
    causes = [e["home_cause"] for e in events]
    return [] if ("link_lost", "none") in zip(causes, causes[1:]) else ["did not carry on after the dropout"]


def back_to_operator(config: Config, folder: Path, events: list[dict[str, Any]]) -> tuple[DockResult, Home]:
    """How it met the operator and docked, and what that means for the rest of the judging: the place is up to dock_failures, and so is every landing beside them."""
    lands_beside, track = not config.get("expect_dock", True), read_track(folder)
    lost_s = next((e["time_s"] - LINK_PATIENCE_S for e in events if e["home_cause"] == "link_lost"), math.inf)
    dock = save(judge_dock(track, lost_s if lands_beside else math.inf), folder)
    x, y = track.dock[-1, :2]
    return dock, Home((float(x), float(y)), "the operator", math.inf, LANDS_BESIDE if lands_beside else ())


def judge_scout(config: Config, folder: Path, meta: Path) -> tuple[list[str], list[str]]:
    """Exploring: home again for the right reason and with the battery reserve untouched. Returns report lines and failures."""
    scene = load_scene(meta)
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text(encoding="utf-8").splitlines()]
    dock, home = back_to_operator(config, folder, events) if config.get("operator") else (None, Home())
    result = judge(folder, scene, [], expect_home=True, may_back_out=True, home=home)
    cause = events[-1]["home_cause"]
    turned = next((e for e in events if e["home_cause"] != "none"), None)
    down = next((e for e in events if e["phase"] == "landing"), None)
    with (folder / "battery.csv").open(encoding="utf-8") as lines:
        timed = [(float(row["time_s"]), float(row["charge"])) for row in csv.DictReader(lines) if row["charge"]]
    charge = [c for _, c in timed]
    fault = json.loads((folder / "faults.jsonl").read_text(encoding="utf-8")) if (folder / "faults.jsonl").exists() else None
    failures = [*result.failures, *dropout_failures(config, events), *scout_failures(events, charge, config["home_cause"]), *fault_missing(config, fault, timed, turned["time_s"] if turned else math.inf)]
    nearest = f"closest {result.closest_m} m to a {result.closest_to}" if result.closest_to else "never close to anything"
    lines_ = [f"home because of {cause}, {result.drift.travelled_m} m in {result.flight_s} s, {100 * min(charge):.0f}% battery left, {nearest}, "
              f"drift {result.drift.max_m} m ({result.drift.percent}%), landed {result.landed_from_start_m} m from the {'operator' if config.get('operator') else 'start'}"]
    if turned and down:
        lines_.append(f"turned back at {turned['time_s']:.0f} s with {100 * turned['charge']:.0f}% battery, over the takeoff point {down['time_s'] - turned['time_s']:.0f} s later")
    share, levels = explored(scene, load_layout(folder / "map.npz"))
    lines_.append(f"explored {100 * share:.0f}% of the floor it could have reached, per storey {[round(100 * s) for s in levels]}%")
    if (done := sum(s >= FAIR_PART for s in levels)) < (wanted := config.get("storeys", 0)):
        failures.append(f"explored only {done} of {wanted} storeys")
    if dock:
        lines_.append(dock_line(dock))
        failures += dock_failures(dock, config.get("expect_dock", True), config.get("must_meet", False))
    if fault:
        where = f" at {[round(v, 1) for v in fault['centre']]}" if "centre" in fault else ""
        lines_.append(f"fault: {fault['kind']}{where}, from {fault['time_s']:.0f} s on")
    return lines_, failures


def reaction_ms(track: Path) -> float:
    """From a depth picture to the command that takes it into account, in 99 of 100 cases.

    The pilot sends that command in the same step. At worst the picture has to wait for one portion of route planning.
    """
    with track.open(encoding="utf-8") as lines:
        rows = [row for row in csv.DictReader(lines) if None not in row.values()]
    worst = [sorted(float(row[name]) for row in rows)[int(0.99 * (len(rows) - 1))] for name in ("avoid_ms", "planning_ms")]
    return sum(worst)


def _vision_ms(track: Path) -> list[float]:
    """How old each position from vision was, in simulated milliseconds."""
    try:
        with track.open(encoding="utf-8") as lines:
            return [float(row["vision_ms"]) for row in csv.DictReader(lines) if None not in row.values() and float(row["vision_ms"]) > 0]
    except (OSError, ValueError, KeyError):
        return []


def late_pictures(track: Path) -> float:
    """The share of the flight in which vision was too late to be of use. The pictures take 60 to 90 ms on a quiet computer."""
    ages = _vision_ms(track)
    return sum(age > LATE_MS for age in ages) / len(ages) if ages else 0.0


def judge_budget(folder: Path, config: Config) -> tuple[str, list[str]]:
    """What the onboard software cost, and which limits it broke.

    Whatever else runs on the computer makes the same work take up to twice as much processor time, because they share caches and cores.
    So processor time and latency only count for flights that had the simulator alone, and both are divided by how much longer a small fixed
    piece of work took meanwhile than on an idle computer. Processor time is per simulated second, of which there are pace in a second.
    Single pictures that come late are not counted here: they make the flight void, see overload.
    """
    alone, pace = config.get("alone", False), config.get("pace", 1.0)
    try:
        usage = json.loads((folder / "onboard_usage.json").read_text(encoding="utf-8"))
        reaction = reaction_ms(folder / "track.csv")
    except (OSError, ValueError, KeyError, IndexError):
        return "no CPU and memory figures were saved", ["budget unknown"]
    work, ages = _load(folder, "work_ms"), sorted(_vision_ms(folder / "track.csv"))
    slower = max(1.0, sum(work) / len(work) / _idle_ms(work, config)) if work else 1.0
    used, vision_ms = usage["cores"] / pace, ages[len(ages) // 2] / pace / slower if ages else 0.0
    cores = used / slower
    report = (f"onboard used {used:.2f} cores (vision {usage['vision_cores'] / pace:.2f}), {cores:.2f} on an idle computer, and {usage['peak_mb']:.0f} MB, "
              f"depth picture to command {reaction:.0f} ms{'' if alone else ', next to another flight'}{'' if pace == 1.0 else f', simulated at {pace} times real speed'}")
    failures = []
    if usage["vision_cores"] < 0:
        failures.append("the vision program crashed")
    if usage["peak_mb"] > MAX_ONBOARD_MB:
        failures.append(f"over the onboard budget of {MAX_ONBOARD_MB} MB")
    if alone and cores > MAX_ONBOARD_CORES:
        failures.append(f"over the onboard budget of {MAX_ONBOARD_CORES} cores")
    if alone and reaction > MAX_REACTION_MS:
        failures.append(f"over the onboard budget of {MAX_REACTION_MS} ms from depth picture to command")
    if alone and vision_ms > MAX_VISION_MS:
        failures.append(f"vision takes {vision_ms:.0f} ms per picture")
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


def heat_line(folder: Path, meta: Path) -> list[str]:
    """How good the "Heat signature here" markers were. Not a failure: how many there should be depends on where the drone got to."""
    file = folder / "markers.json"
    if not file.exists():
        return []
    markers = json.loads(file.read_text(encoding="utf-8"))
    heat = judge_heat(load_scene(meta), [m["at"] for m in markers if m["kind"] == "heat"])
    return [f"heat: {heat.found} of {heat.things} warm things in the building marked, {heat.wrong} markers in the wrong place, {heat.twice} doubled; "
            f"{sum(m['kind'] == 'open_space' for m in markers)} open spaces"]


def judge_radio(folder: Path, config: Config) -> tuple[list[str], list[str]]:
    """What the radio did, and whether the station ended up with the map it would have drawn without dropouts. Returns report lines and failures."""
    try:
        with (folder / "radio.csv").open(encoding="utf-8") as lines:
            rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(lines) if None not in row.values()]
        same = json.loads((folder / "same_map.json").read_text(encoding="utf-8"))
        silence = json.loads((folder / "station_usage.json").read_text(encoding="utf-8"))["longest_silence_s"]
        first, last = rows[0], rows[-1]
    except (OSError, ValueError, KeyError, IndexError) as error:
        return [], [f"no record of the radio ({type(error).__name__})"]
    offered, arrived, size = (sum(last[f"{way}_{what}"] for way in ("up", "down")) for what in ("offered", "arrived", "bytes"))
    report = (f"radio: {100 * (1 - arrived / max(offered, 1)):.0f}% of the packets lost, {size * 8 / 1000 / max(last['time_s'] - first['time_s'], 1):.0f} kbit/s, "
              f"longest silence {silence} s, {same['arrived']} of {same['scans']} scans on the map")
    failures = []
    if same["arrived"] != same["scans"] or same["cells_different"]:
        failures.append(f"{same['cells_different']} cells of the map are not as they would be without dropouts")
    cut, cut_for_s = config.get("link_lost_with_fault") or config.get("link_lost_after_s") is not None, config.get("link_lost_for_s", math.inf)
    if cut and silence < (cut_for_s - 1 if cut_for_s < LONGEST_FLIGHT_S else LINK_PATIENCE_S):
        failures.append("the radio did not drop out as planned, so this proves nothing")
    return [report], failures


def _load(folder: Path, column: str) -> list[float]:
    """What sim/sensors/load_probe.py noted while the drone was in the air. Before and after, the computer is busy with other things. Empty if unknown."""
    try:
        events = [json.loads(line) for line in (folder / "events.jsonl").read_text(encoding="utf-8").splitlines()]
        first, last = next(e["time_s"] for e in events if e["phase"] == "climbing"), events[-1]["time_s"]
        with (folder / "load.csv").open(encoding="utf-8") as lines:
            return [float(row[column]) for row in csv.DictReader(lines) if None not in row.values() and first <= float(row["time_s"]) <= last]
    except (OSError, ValueError, KeyError, StopIteration):
        return []


def _idle_ms(work: list[float], config: Config) -> float:
    """How long that small piece of work takes with nothing else to do. The runner remembers the best flight ever, because a computer can be busy for a whole one."""
    here = sorted(work)[len(work) // 100]
    return min(here, config.get("idle_ms") or here)


def slowdown(folder: Path, config: Config) -> float | None:
    """How many times slower than idle the computer was in the worst 5 s of this flight. None if unknown."""
    work = _load(folder, "work_ms")
    if len(work) < SLOWDOWN_SAMPLES:
        return None
    windows = [sum(work[i:i + SLOWDOWN_SAMPLES]) / SLOWDOWN_SAMPLES for i in range(len(work) - SLOWDOWN_SAMPLES + 1)]
    return max(windows) / _idle_ms(work, config)


def overload(folder: Path, config: Config, slower: float | None) -> str:
    """How the computer was too busy to stand in for a simulator and a drone, or empty if it was not.

    The real drone has a processor to itself. In the simulator it shares one with everything else on the computer. Vision that is always too slow
    does not get through as void: judge_budget looks at the usual time, and a flight that is void every time has failed.
    """
    pace = config.get("pace", 1.0)
    still_ms = max(_load(folder, "still_ms"), default=0.0) * pace
    if (folder / "sim.log").exists() and "fail:  TIMEOUT" in (folder / "sim.log").read_text(encoding="utf-8", errors="replace"):
        return "the simulated motion sensor reached PX4 too late"
    if still_ms > STILL_MS:
        return f"every program stood still for {still_ms:.0f} ms of the flight"
    if slower is not None and slower * pace > MAX_SLOWDOWN:
        return f"{slower:.1f} times slower than idle"
    late = late_pictures(folder / "track.csv") if config["cameras"] else 0.0
    return f"{100 * late:.0f}% of the pictures were worked out too late" if late > MAX_LATE else ""


def judge_flight(folder: Path, meta: Path | None) -> dict[str, Any]:
    config = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    more: list[str] = []
    try:
        if config.get("scout") and meta:
            (headline, *more), failures = judge_scout(config, folder, meta)
        else:
            failures, headline = judge_trip(config, folder, meta) if config["go"] and meta else judge_hover(config, folder)
    except (OSError, IndexError, ValueError, KeyError) as error:
        failures, headline = ["no usable logs"], f"no usable logs ({type(error).__name__}: {error})"
    lines = [headline, *more, *(f for f in failures if f != "no usable logs")]
    slower = slowdown(folder, config)
    if config["cameras"]:
        report, over = judge_budget(folder, config)
        failures += over
        lines += [f"{report}, computer up to {slower:.1f} times slower than idle" if slower else report, *over]
        if meta and (config["go"] or config.get("scout")):
            for told, wrong in (judge_station(folder, meta), judge_radio(folder, config)):
                failures += wrong
                lines += [*told, *wrong]
            lines += heat_line(folder, meta)
            if config.get("phone"):
                told, wrong = judge_phone(folder, config["phone"])
                failures += wrong
                lines += [*told, *wrong]
    return {"passed": not failures, "lines": lines, "overloaded": overload(folder, config, slower)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=["plan", "flight", "rate"])
    parser.add_argument("path", type=Path)
    parser.add_argument("meta", type=Path, nargs="?")
    parser.add_argument("--trials", type=json.loads, default=[])
    args = parser.parse_args()
    if args.what == "rate":
        passed, lines = judge_rate(args.trials, args.path)
        print(json.dumps({"passed": passed, "lines": lines}))
    elif args.what == "plan":
        print(json.dumps(plan(json.loads(args.path.read_text(encoding="utf-8")), args.meta)))
    else:
        print(json.dumps(judge_flight(args.path, args.meta)))


if __name__ == "__main__":
    main()
