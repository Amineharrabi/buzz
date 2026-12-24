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
from sim.airframes.spec import load
from sim.fastsim.mission import FAULTS, Mission, Plan
from sim.worldgen.metadata import load_scene

LEAST_RETURNED = 0.95
SET_OUT_M = 5.0  # coming home counts for nothing if the drone never left
AFTER_M = {"recall": 15.0, "link": 15.0, "battery": 12.0, "vision": 12.0, "blocked": 12.0}


def fly(job: tuple[Path, Path, Plan]) -> dict[str, Any]:
    world, airframe, plan = job
    scene = load_scene(world / "meta.json")
    mission = Mission(scene, load(airframe), plan)
    outcome = mission.run()
    share, outcome.seen_storeys = explored(scene, mission.commander.mapper.layout)
    outcome.seen_share = round(share, 3)
    return outcome.as_dict()


def reserve_kept(result: dict[str, Any]) -> bool:
    return bool(result["lowest_margin"] >= 0.0)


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
                "lowest_charge": min(r["charge_left"] for r in rs), "mean_minutes": round(sum(r["seconds"] for r in rs) / n / 60, 2),
                "mean_flown_m": round(sum(r["flown_m"] for r in rs) / n, 1), "mean_seen": round(sum(r["seen_share"] for r in rs) / n, 3),
                "touches": sum(r["touches"] for r in rs)}

    return {name: of(rs) for name, rs in groups.items()}


def verdict(results: list[dict[str, Any]]) -> dict[str, Any]:
    """The reserve must hold every time. At least 95% must come home, whatever went wrong."""
    total = summary(results)
    everything = total["all"]
    share = everything["returned"] / everything["missions"]
    lines = [f"{name:8} {g['returned']:3} of {g['missions']} came home, lowest charge {100 * g['lowest_charge']:.0f}%, {g['mean_minutes']} min and {g['mean_flown_m']} m on average, "
             f"{100 * g['mean_seen']:.0f}% explored" for name, g in total.items() if name != "all"]
    lines += [f"building {r['world']}, {r['plan']['fault'] or 'no fault'}: {_what_went_wrong(r)}" for r in results if not came_home(r) or not reserve_kept(r)]
    lines += [f"building {r['world']}, {r['plan']['fault']}: ended ({r['cause']}) before the fault was due" for r in results if r["plan"]["fault"] and r["fault_s"] < 0]
    return {"passed": share >= LEAST_RETURNED and everything["reserve_kept"] == everything["missions"], "groups": total, "lines": lines,
            "headline": f"fast tier: {everything['returned']} of {everything['missions']} missions came home, battery reserve kept in {everything['reserve_kept']}"}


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
    parser.add_argument("--save", type=Path)
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    plans = [Plan(fault="" if f == "none" else f, after_m=AFTER_M.get(f, 0.0), noise_seed=k) for f in args.faults for k in range(args.repeat)]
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
