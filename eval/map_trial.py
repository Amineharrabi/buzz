"""Fast tier: map generated buildings without the simulator, with ray-cast depth along a made-up tour.

  python -m eval.map_trial --seeds 0 1 2 --drift 1.0 [--save folder]

The tour uses the true building, which a drone cannot know. This only tests the mapping, not the exploring.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from collections.abc import Iterator
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from eval.map_report import judge_map
from eval.tour import Pictures, cached_pictures
from sim.worldgen.metadata import load_scene
from station.mapping.aligner import AlignerConfig
from station.mapping.mapper import Mapper, MapperConfig
from station.mapping.scan import Scan


@dataclass(frozen=True)
class DriftModel:
    """How the drone's idea of its position goes wrong: the heading turns slowly, and distances are slightly off."""

    percent: float = 1.0           # typical error, in percent of the distance flown. Scales both of the following
    yaw_deg_per_m: float = 0.05


def with_drift(pictures: Pictures, drift: DriftModel, seed: int) -> Iterator[tuple[Scan, np.ndarray]]:
    """Scans as the station would get them, in the drone's own drifting frame, with the true position next to each."""
    rng = np.random.default_rng(seed)
    stretch = rng.normal(0, drift.percent / 100 * 0.5, 3)
    turn_rate = math.radians(drift.yaw_deg_per_m) * rng.choice([-1, 1]) * drift.percent
    before, believed = pictures.at[0], pictures.at[0].copy()
    for seq, (own, yaw, flown, depth) in enumerate(zip(pictures.at, pictures.yaw, pictures.flown, pictures.depth, strict=True)):
        error, step = turn_rate * flown, (own - before) * (1 + stretch)
        c, s = math.cos(error), math.sin(error)
        believed = believed + np.array([c * step[0] - s * step[1], s * step[0] + c * step[1], step[2]])
        before, heading = own, yaw + error
        yield Scan(seq, float(flown) / 0.8, tuple(believed), (math.cos(heading / 2), 0.0, 0.0, math.sin(heading / 2)), depth), own


def trial(world: Path, percent: float, save: Path | None, cache: Path, aligner: AlignerConfig | None) -> dict[str, Any]:
    scene = load_scene(world / "meta.json")
    mapper = Mapper(MapperConfig(aligner=aligner))
    levels: set[int] = set()
    inserts, refreshes, worst, left = [], [], 0.0, []
    for scan, own in with_drift(cached_pictures(world, scene, mapper.camera, cache), DriftModel(percent), scene.seed):
        levels.add(int(own[2] // scene.level_height))
        worst = max(worst, float(np.linalg.norm(own - np.array(scan.position))))
        started = time.perf_counter()
        mapper.add(scan)
        inserts.append(time.perf_counter() - started)
        left.append(float(np.linalg.norm(own - mapper.correction.point(scan.position))))
        if scan.seq % 10 == 0:
            started = time.perf_counter()
            mapper.refresh()
            refreshes.append(time.perf_counter() - started)
    mapper.refresh()
    report = judge_map(scene, mapper.layout, levels)
    if save:
        save.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(save / f"{world.name}.npz", state=mapper.state, floors=[s.floor_z for s in mapper.layout.storeys],
                            cells=np.stack([s.cells for s in mapper.layout.storeys]), origin=mapper.layout.origin)
    return {"world": world.name, "scans": mapper.scans, "drift_m": round(worst, 2), "left_m": round(max(left), 2), "levels": sorted(levels), **report.as_dict(),
            "insert_ms": round(1e3 * float(np.percentile(inserts, 99)), 1), "refresh_ms": round(1e3 * float(np.percentile(refreshes, 99)), 1),
            "tree_mb": round(mapper.tree.memory_bytes() / 1e6, 1)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worlds", type=Path, default=Path("sim/worlds"))
    parser.add_argument("--seeds", type=int, nargs="+", default=list(range(24)))
    parser.add_argument("--drift", type=float, default=0.0, help="percent of the distance flown")
    parser.add_argument("--uncorrected", action="store_true", help="trust the drone's own position")
    parser.add_argument("--any-angles", action="store_true", help="correct drift without using that walls meet at right angles")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--cache", type=Path, default=Path("/tmp/pictures"), help="keeps the depth pictures between trials")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()
    aligner = None if args.uncorrected else AlignerConfig(right_angles=not args.any_angles)
    folders = [args.worlds / f"seed_{seed:04d}" for seed in args.seeds]
    with ProcessPoolExecutor(args.jobs) as pool:
        for result in pool.map(trial, folders, [args.drift] * len(folders), [args.save] * len(folders), [args.cache] * len(folders), [aligner] * len(folders)):
            print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
