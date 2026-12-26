"""Flies the same 24 buildings under five conditions with two sizes of drone, in the fast tier.

  python -m eval.conditions --save folder [--jobs 8] [--seeds 0 1 2]

Every building is flown lit and clear, dark, dusty, with a radio that fails for good, and with an operator who walks about and wears the dock. So the
conditions can be compared: nothing else changes. eval/summary.py turns the result into one page.
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from eval.missions import AFTER_M, fly
from sim.fastsim.mission import Plan

CONDITIONS = {
    "normal": Plan(light="clear"),
    "dark": Plan(light="dark"),
    "dust": Plan(light="dusty"),
    "link loss": Plan(light="clear", fault="link", after_m=AFTER_M["link"]),
    "moving operator": Plan(light="clear", person="follow", fault="recall", after_m=AFTER_M["recall"]),
}
AIRFRAMES = {"10 cm": "buzz_100", "15 cm": "buzz_150"}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worlds", type=Path, default=Path("sim/worlds"))
    parser.add_argument("--seeds", type=int, nargs="+", default=list(range(24)))
    parser.add_argument("--save", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    todo = [(condition, size, seed) for condition in CONDITIONS for size in AIRFRAMES for seed in args.seeds]
    jobs = [(args.worlds / f"seed_{seed:04d}", Path(f"config/airframes/{AIRFRAMES[size]}.toml"), CONDITIONS[condition]) for condition, size, seed in todo]
    args.save.mkdir(parents=True, exist_ok=True)
    with (args.save / "conditions.jsonl").open("w", encoding="utf-8") as out, ProcessPoolExecutor(args.jobs) as pool:
        for (condition, size, _), result in zip(todo, pool.map(fly, jobs), strict=True):
            out.write(json.dumps({"condition": condition, "size": size, **result}) + "\n")
            out.flush()


if __name__ == "__main__":
    main()
