"""Fast tier: many whole missions with the drone's real pilot and the real station on a simplified drone.

  python -m eval.missions --seeds 0 1 2 --faults none recall link battery vision blocked [--operators stand follow] [--save folder]
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path
from typing import Any

import numpy as np

from eval.coverage import explored
from eval.dock_report import CATCH_UP_S, LANDS_BESIDE, LEAST_DOCKED, LOST, LOST_M, MET, MET_M, NEVER_NEAR, NOBODY_WALKED, DockResult, Track, hurt, judge_dock, landed_beside, not_met, proves_meeting
from eval.heat_report import judge_heat
from eval.same_map import cells_different, draw
from sim.airframes.spec import load
from sim.fastsim.mission import FAULTS, Mission, Plan
from sim.fastsim.together import Together, mission
from sim.person.route import NoWay
from sim.person.walk import SCRIPTS
from sim.worldgen.metadata import load_scene
from station.phone.view import MarkerKind

LEAST_RETURNED = 0.95
LEAST_MET = 0.90      # of the missions in which the drone could have met somebody who walks
LEAST_PROVEN = 0.25   # of the missions with somebody who walks about inside must be of that kind. If not, the drone hangs back, or the test is no good
LEAST_CARRIED_ON = 0.8  # after a dropout. Some are nearly home, or have too little battery left to go back
LONGEST_OBEY_S = 9.0  # from RECALL until the drone turns back. If it cannot hear the station, it does so by itself after 8 s
SET_OUT_M = 5.0  # coming home counts for nothing if the drone never left
NO_NEWS, NO_CAMERAS = "link", "vision"  # after these faults the drone cannot dock. It lands in front of where it last knew the operator
STAYS = ("stand", "follow", "leave")    # these end somewhere for good, so the drone has all the time it needs to dock
MEETS = ("follow", "tour")              # and these walk where the drone comes along. Who leaves by the street walks away from it, faster than it flies home
AFTER_M = {"recall": 15.0, "link": 15.0, "dropout": 15.0, "battery": 12.0, "vision": 12.0, "blocked": 12.0}


def fly(job: tuple[Path, Path, Plan]) -> dict[str, Any]:
    """One mission. If the operator cannot walk there, only the building, the plan and the reason."""
    world, airframe, plan = job
    scene = load_scene(world / "meta.json")
    try:
        flight = mission(scene, load(airframe), plan)
    except NoWay as error:
        return {"world": scene.seed, "plan": asdict(plan), "refused": str(error)}
    outcome = flight.run()
    share, outcome.seen_storeys = explored(scene, flight.commander.mapper.layout)
    outcome.seen_share = round(share, 3)
    if plan.fault == "dropout":
        outcome.cells_different = cells_different(draw(flight.air.taken, flight.commander.mapper.config).layout, flight.commander.mapper.layout)
    return judged(flight)


def judged(flight: Mission) -> dict[str, Any]:
    """What a mission that is over looks like to the verdict."""
    warm = [marker.at for marker in flight.watcher.markers() if marker.kind is MarkerKind.HEAT]
    result = {**flight.out.as_dict(), "heat": judge_heat(flight.scene, warm).as_dict()}
    if not isinstance(flight, Together):
        return result
    rows, zero = np.array(flight.rows), np.zeros(len(flight.rows))
    turned = np.stack([np.cos(rows[:, 4] / 2), zero, zero, np.sin(rows[:, 4] / 2)], -1)
    dock = judge_dock(Track.of(rows[:, 0], rows[:, 1:4], turned, rows[:, 5:8], np.unwrap(rows[:, 8]), flight.events),
                      flight.known_s if happened(result, NO_NEWS) else math.inf, flight.wearer.config)
    return {**result, "dock": asdict(dock), "returned": dock.seated or is_beside(result, dock)}


def happened(result: dict[str, Any], *faults: str) -> bool:
    """One of these faults was planned, and the drone did not come home for another reason before it was due."""
    return result["plan"]["fault"] in faults and result["fault_s"] >= 0


def is_beside(result: dict[str, Any], dock: DockResult) -> bool:
    """It gave up docking, said so, and landed near where it last knew the operator."""
    return result["phase"] == "aborted" and result["reason"] in LANDS_BESIDE and dock.landed_off_m <= MET_M


def reserve_kept(result: dict[str, Any]) -> bool:
    return bool(result["lowest_margin"] >= 0.0)


def map_complete(result: dict[str, Any]) -> bool:
    """Everything the drone saw is on the map, however bad the radio was."""
    return bool(result["scans_missing"] == 0 and result["cells_different"] == 0)


def recall_worked(result: dict[str, Any]) -> bool:
    """If the operator recalled the drone, it turned back at once, or for lack of a station."""
    recalled = result["plan"]["fault"] in ("recall", "blocked") and result["fault_s"] >= 0
    return not recalled or 0 <= result["obeyed_s"] <= LONGEST_OBEY_S


def dropouts_overcome(results: list[dict[str, Any]]) -> tuple[bool, list[str]]:
    """Whether the drone turned round again when the radio came back. Says nothing if hardly any of them was on its way home then. Also returns a line for the report."""
    dropouts = [r for r in results if r["plan"]["fault"] == "dropout"]
    called = [r for r in dropouts if r["called_back"]]
    good = sum(r["carried_on"] for r in called)
    line = f"after a dropout {good} of {len(called)} drones turned round and carried on. The other {len(dropouts) - len(called)} were not on their way home because of it, or already there"
    enough = len(dropouts) < 8 or len(called) >= len(dropouts) / 4
    return enough and good >= LEAST_CARRIED_ON * len(called), [line] if dropouts else []


def came_home(result: dict[str, Any]) -> bool:
    """Landed where it started, after a real trip, or came back to the operator. A short one only counts if the drone had a reason to turn back."""
    gave_up = result["flown_m"] < SET_OUT_M and result["cause"] == "asked"
    return bool(result["returned"]) and not gave_up


def summary(results: list[dict[str, Any]]) -> dict[str, Any]:
    groups: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for r in results:
        groups[r["plan"]["fault"] or "none"].append(r)
        if r["plan"]["person"]:
            groups["operator: " + r["plan"]["person"]].append(r)
        groups["all"].append(r)

    def of(rs: list[dict[str, Any]]) -> dict[str, Any]:
        n = len(rs)
        return {"missions": n, "returned": sum(came_home(r) for r in rs), "reserve_kept": sum(reserve_kept(r) for r in rs),
                "maps_complete": sum(map_complete(r) for r in rs), "silent_share": round(sum(r["silent_s"] for r in rs) / max(sum(r["seconds"] for r in rs), 1.0), 3),
                "lowest_charge": min(r["charge_left"] for r in rs), "mean_minutes": round(sum(r["seconds"] for r in rs) / n / 60, 2),
                "mean_flown_m": round(sum(r["flown_m"] for r in rs) / n, 1), "mean_seen": round(sum(r["seen_share"] for r in rs) / n, 3),
                "touches": sum(r["touches"] for r in rs)}

    return {name: of(rs) for name, rs in groups.items()}


def verdict(results: list[dict[str, Any]]) -> dict[str, Any]:
    """The reserve must hold and a RECALL must work every time, and at least 95% must come home, whatever went wrong. Whenever the drone comes home, its map must be complete:
    one that had to land behind walls may be out of the radio's reach for good."""
    refused, results = [r for r in results if "refused" in r], [r for r in results if "refused" not in r]
    left_out = [f"not flown: {r['refused']}" for r in refused]
    if not results:
        return {"passed": False, "groups": {}, "lines": left_out, "headline": "fast tier: nothing was flown"}
    total = summary(results)
    everything = total["all"]
    share = everything["returned"] / everything["missions"]
    lines = [f"{name:8} {g['returned']:3} of {g['missions']} came home, lowest charge {100 * g['lowest_charge']:.0f}%, {g['mean_minutes']} min and {g['mean_flown_m']} m on average, "
             f"{100 * g['mean_seen']:.0f}% explored" for name, g in total.items() if name != "all"]
    lines += [f"building {r['world']}, {r['plan']['fault'] or 'no fault'}: {_what_went_wrong(r)}" for r in results if not came_home(r) or not reserve_kept(r)]
    lines += [f"building {r['world']}, {r['plan']['fault'] or 'no fault'}: {r['scans_missing']} scans missing, {r['cells_different']} cells of the map different"
              for r in results if not map_complete(r)]
    lines += [f"building {r['world']}, {r['plan']['fault']}: turned back {r['obeyed_s']} s after RECALL" for r in results if not recall_worked(r)]
    heard = [r["recall_s"] for r in results if r["recall_s"] >= 0]
    lines += [f"RECALL reached the drone after {sorted(heard)[len(heard) // 2]} s in half of the cases, after {max(heard)} s at worst"] if heard else []
    warm = [r["heat"] for r in results if "heat" in r]
    lines += [f"heat markers: {sum(h['found'] for h in warm)} of {sum(h['things'] for h in warm)} warm things marked, {sum(h['wrong'] for h in warm)} markers in the wrong place, "
              f"{sum(h['twice'] for h in warm)} doubled"] if warm else []
    lines += [f"building {r['world']}, {r['plan']['fault']}: ended ({r['cause']}) before the fault was due" for r in results if r["plan"]["fault"] and r["fault_s"] < 0]
    overcome, more = dropouts_overcome(results)
    always = overcome and everything["reserve_kept"] == everything["missions"] and all(map(recall_worked, results)) and all(map_complete(r) for r in results if came_home(r))
    with_somebody, about_them = with_operator([r for r in results if r["plan"]["person"]])
    return {"passed": share >= LEAST_RETURNED and always and with_somebody, "groups": total, "lines": lines + more + about_them + left_out,
            "headline": f"fast tier: {everything['returned']} of {everything['missions']} missions came home, battery reserve kept in {everything['reserve_kept']}, "
                        f"map complete in {everything['maps_complete']}" + (f", {len(refused)} not flown" if refused else "")}


def with_operator(worn: list[dict[str, Any]]) -> tuple[bool, list[str]]:
    """The four things that are asked when somebody wears the dock, see eval/dock_report.py. Returns the verdict and report lines."""
    if not worn:
        return True, []
    seen = [(r, DockResult(**r["dock"])) for r in worn]
    safe = [f"{_name(r)}: {problem}" for r, dock in seen for problem in hurt(dock)]
    gaps = min(((dock.nearest_m, _name(r)) for r, dock in seen))
    lines = [f"nobody was touched, the drone's hull came no closer than {gaps[0]} m ({gaps[1]})"] if not safe else safe
    (docked, about_docking), (met, about_meeting) = _docking(seen), _meeting(seen)
    return not safe and docked and met, lines + about_docking + about_meeting


Seen = list[tuple[dict[str, Any], DockResult]]


def _name(r: dict[str, Any]) -> str:
    return f"building {r['world']}, operator: {r['plan']['person']}, {r['plan']['fault'] or 'no fault'}"


def _docking(seen: Seen) -> tuple[bool, list[str]]:
    """90% of those with somebody who stands, a radio and cameras. The others are listed with what they should do instead."""
    blind = [(r, d) for r, d in seen if happened(r, NO_NEWS, NO_CAMERAS)]
    able = [(r, d) for r, d in seen if not happened(r, NO_NEWS, NO_CAMERAS)]
    counted, moving = [(r, d) for r, d in able if r["plan"]["person"] in STAYS], [(r, d) for r, d in able if r["plan"]["person"] not in STAYS]
    lines, good = [], True
    for person in (*STAYS, "all of these"):
        part = [d for r, d in counted if person in (r["plan"]["person"], "all of these")]
        if not part:
            continue
        docked, first = sum(d.docked for d in part), sum(d.docked and d.tries == 1 for d in part)
        good &= person not in ("stand", "all of these") or docked >= LEAST_DOCKED * len(part)
        lines.append(f"operator: {person}: {docked} of {len(part)} docked within 2 cm, {first} at the first try. {sum(d.seated for d in part)} ended in the dock at all")
    # Smoke and darkness belong to the building, and the cameras still work. So these are counted, but it helps to know how much they cost.
    blinded, clear = ([d for r, d in counted if (r["cause"] == "vision") is failed] for failed in (True, False))
    lines += [f"in {len(blinded)} of these the drone came home because its vision had failed on the way, and {sum(d.docked for d in blinded)} of them docked all the same. "
              f"Of the others {sum(d.docked for d in clear)} of {len(clear)} docked"] if blinded else []
    off = sorted(d.came_down_off_m for _, d in able if d.seated)
    lines += [f"came down {1000 * off[len(off) // 2]:.0f} mm off the middle in half of the dockings, {1000 * off[math.ceil(0.95 * len(off)) - 1]:.0f} mm in 95%, {1000 * off[-1]:.0f} mm at worst"] if off else []
    lines += [f"{_name(r)}, air {100 * r['air']:.1f}%: {_missed(r, d)}" for r, d in counted if not d.docked]
    lines += [f"operator: tour, who never stands for long: {sum(d.docked for _, d in moving)} of {len(moving)} docked at one of the stops"] if moving else []
    wrong = [f"{_name(r)}: {problem}" for r, d in blind for problem in landed_beside(d)]
    lines += [f"without a radio or cameras: {len({id(r) for r, d in blind if not landed_beside(d)})} of {len(blind)} landed clear of the operator, where the drone last knew them"] if blind else []
    return good and not wrong, lines + wrong


def _missed(r: dict[str, Any], dock: DockResult) -> str:
    if dock.seated:
        return f"in the dock, but came down {1000 * dock.came_down_off_m:.0f} mm off the middle"
    return f"not docked after {dock.tries} tries, landed {r['missed_home_m']} m away, {r['reason'] or r['phase']}" + (f" ({r['dock_reason']})" if r["dock_reason"] else "")


def _meeting(seen: Seen) -> tuple[bool, list[str]]:
    """Only missions in which somebody walked near the drone while it came home say anything."""
    walking = [(r, d) for r, d in seen if r["plan"]["person"] != "stand" and r["plan"]["fault"] not in (NO_NEWS, NO_CAMERAS)]
    if not walking:
        return True, []
    proof = [(r, d) for r, d in walking if proves_meeting(d)]
    words = Counter(d.meeting for _, d in walking)
    met, inside = words[MET], [d for r, d in walking if r["plan"]["person"] in MEETS]
    lines = [f"met the walking operator within {MET_M} m in {met + words[LOST]} of {len(proof)} missions, and in {met} of them never lost them again for more than {CATCH_UP_S} s "
             f"(further than {LOST_M} m away)",
             f"{len(walking) - len(proof)} missions say nothing about meeting them: nobody walked while the drone came home in {words[NOBODY_WALKED]}, "
             f"and they had stopped before it was near in {words[NEVER_NEAR]}"]
    lines += [f"{_name(r)}: {problem}" for r, d in proof for problem in not_met(d)]
    enough = sum(map(proves_meeting, inside)) >= max(1, LEAST_PROVEN * len(inside)) if inside else True
    lines += [] if enough else ["too few missions show whether the drone meets somebody who walks, so this proves nothing"]
    return enough and met >= LEAST_MET * len(proof), lines


def _what_went_wrong(r: dict[str, Any]) -> str:
    if r["returned"] and not came_home(r):
        return "gave up at the start: " + r["station"]
    broke = "" if reserve_kept(r) else f"used the reserve, {100 * r['charge_left']:.1f}% left; "
    return f"{broke}landed {r['missed_home_m']:.1f} m from home with {100 * r['charge_left']:.0f}% charge, {r['reason'] or 'position ' + format(r['drift_m'], '.1f') + ' m off'}"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worlds", type=Path, default=Path("sim/worlds"))
    parser.add_argument("--airframe", type=Path, default=Path("config/airframes/buzz_100.toml"))
    parser.add_argument("--seeds", type=int, nargs="+", default=list(range(24)))
    parser.add_argument("--faults", nargs="+", default=["none"], choices=["none", *FAULTS[1:]])
    parser.add_argument("--operators", nargs="+", default=[""], choices=SCRIPTS, help="what somebody who wears the dock does. Without it the drone starts and lands on the ground")
    parser.add_argument("--repeat", type=int, default=1, help="with other sensor errors every time")
    parser.add_argument("--kbit", type=float, default=Plan.kbit, help="what the radio carries per second")
    parser.add_argument("--delay-ms", type=float, default=1000 * Plan.delay_s, help="how long a packet takes at least")
    parser.add_argument("--loss", type=float, default=Plan.loss, help="share of transmissions lost to interference")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    plans = [Plan(person=person, fault="" if f == "none" else f, after_m=AFTER_M.get(f, 0.0), noise_seed=k, kbit=args.kbit, delay_s=args.delay_ms / 1000, loss=args.loss)
             for person in args.operators for f in args.faults for k in range(args.repeat)]
    jobs = [(args.worlds / f"seed_{seed:04d}", args.airframe, plan) for plan in plans for seed in args.seeds]
    results = []
    with ProcessPoolExecutor(args.jobs) as pool:
        for result in pool.map(fly, jobs):
            results.append(result)
            print(json.dumps(result), flush=True)
    total = verdict(results)
    print(json.dumps(total, indent=1))
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)
        (args.save / "missions.jsonl").write_text("".join(json.dumps(r) + "\n" for r in results), encoding="utf-8")
        (args.save / "summary.json").write_text(json.dumps(total, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
