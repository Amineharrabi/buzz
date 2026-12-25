"""Fast tier: many whole missions with the drone's real pilot and the real station on a simplified drone.

  python -m eval.missions --seeds 0 1 2 --faults none recall link battery vision blocked [--save folder]
"""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

from eval.coverage import explored
from eval.same_map import cells_different, draw
from sim.airframes.spec import load
from sim.fastsim.mission import FAULTS, Mission, Plan
from sim.worldgen.metadata import load_scene

LEAST_RETURNED = 0.95
LEAST_CARRIED_ON = 0.8  # after a dropout. Some are nearly home, or have too little battery left to go back
LONGEST_OBEY_S = 9.0  # from RECALL until the drone turns back. If it cannot hear the station, it does so by itself after 8 s
SET_OUT_M = 5.0  # coming home counts for nothing if the drone never left
AFTER_M = {"recall": 15.0, "link": 15.0, "dropout": 15.0, "battery": 12.0, "vision": 12.0, "blocked": 12.0}


def fly(job: tuple[Path, Path, Plan]) -> dict[str, Any]:
    world, airframe, plan = job
    scene = load_scene(world / "meta.json")
    mission = Mission(scene, load(airframe), plan)
    outcome = mission.run()
    share, outcome.seen_storeys = explored(scene, mission.commander.mapper.layout)
    outcome.seen_share = round(share, 3)
    if plan.fault == "dropout":
        outcome.cells_different = cells_different(draw(mission.air.taken).layout, mission.commander.mapper.layout)
    return outcome.as_dict()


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
    """Landed where it started, after a real trip. A short one only counts if the drone had a reason to turn back."""
    gave_up = result["flown_m"] < SET_OUT_M and result["cause"] == "asked"
    return bool(result["returned"]) and not gave_up


def summary(results: list[dict[str, Any]]) -> dict[str, Any]:
    groups: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for r in results:
        groups[r["plan"]["fault"] or "none"].append(r)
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
    lines += [f"building {r['world']}, {r['plan']['fault']}: ended ({r['cause']}) before the fault was due" for r in results if r["plan"]["fault"] and r["fault_s"] < 0]
    overcome, more = dropouts_overcome(results)
    always = overcome and everything["reserve_kept"] == everything["missions"] and all(map(recall_worked, results)) and all(map_complete(r) for r in results if came_home(r))
    return {"passed": share >= LEAST_RETURNED and always, "groups": total, "lines": lines + more,
            "headline": f"fast tier: {everything['returned']} of {everything['missions']} missions came home, battery reserve kept in {everything['reserve_kept']}, "
                        f"map complete in {everything['maps_complete']}"}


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
    parser.add_argument("--repeat", type=int, default=1, help="with other sensor errors every time")
    parser.add_argument("--kbit", type=float, default=Plan.kbit, help="what the radio carries per second")
    parser.add_argument("--delay-ms", type=float, default=1000 * Plan.delay_s, help="how long a packet takes at least")
    parser.add_argument("--loss", type=float, default=Plan.loss, help="share of transmissions lost to interference")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    plans = [Plan(fault="" if f == "none" else f, after_m=AFTER_M.get(f, 0.0), noise_seed=k, kbit=args.kbit, delay_s=args.delay_ms / 1000, loss=args.loss)
             for f in args.faults for k in range(args.repeat)]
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
