"""Rebuild the maps of earlier flights from the scans they recorded, and judge them again. Needs no simulator.

  python -m eval.remap eval/runs/20261223-191104-go-03 ... [--uncorrected] [--save folder]
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

from eval.flight_report import read_truth
from eval.map_report import judge_map, levels_visited
from sim.worldgen.metadata import load_scene
from station.link import from_file, to_scan
from station.mapping.aligner import AlignerConfig
from station.mapping.layout import save_layout
from station.mapping.mapper import Mapper, MapperConfig


def remap(run: Path, aligner: AlignerConfig | None, save: Path | None) -> dict[str, Any]:
    config = json.loads((run / "config.json").read_text(encoding="utf-8"))
    scene, mapper = load_scene(Path(f"sim/worlds/seed_{config['world']:04d}/meta.json")), Mapper(MapperConfig(aligner=aligner))
    for message in from_file(run / "link.bin"):
        if message.WhichOneof("what") == "scan":
            mapper.add(to_scan(message.scan, mapper.camera))
    mapper.refresh()
    if save:
        save.mkdir(parents=True, exist_ok=True)
        save_layout(mapper.layout, save / f"{run.name}.npz")
    report = judge_map(scene, mapper.layout, levels_visited(scene, read_truth(run / "truth.csv")[1]))
    return {"run": run.name, "scans": mapper.scans, "shift": [round(v, 2) for v in mapper.correction.shift], "yaw": round(mapper.correction.yaw, 4), **report.as_dict()}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--uncorrected", action="store_true", help="trust the drone's own position")
    parser.add_argument("--any-angles", action="store_true", help="correct drift without using that walls meet at right angles")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    aligner = None if args.uncorrected else AlignerConfig(right_angles=not args.any_angles)
    with ProcessPoolExecutor(args.jobs) as pool:
        for result in pool.map(remap, args.runs, [aligner] * len(args.runs), [args.save] * len(args.runs)):
            print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
