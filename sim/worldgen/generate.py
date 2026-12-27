"""Generate damaged buildings from seeds: Gazebo world, metadata and preview for each."""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.worldgen.building import Builder, LayoutError
from sim.worldgen.gazebo import meshes, world_sdf, write_textures
from sim.worldgen.heat import place_heat
from sim.worldgen.mesh import MATERIAL_FILE
from sim.worldgen.metadata import to_dict
from sim.worldgen.params import WorldParams, sample
from sim.worldgen.png import write_rgb
from sim.worldgen.preview import contact_sheet, world_image
from sim.worldgen.scene import Scene
from sim.worldgen.voxels import Reach, reach

MIN_REACH = 0.6         # of all flyable floor
MIN_LEVEL_REACH = 0.3   # on every level, so no floor is a dead end
ATTEMPTS = 60


@dataclass(frozen=True)
class World:
    scene: Scene
    params: WorldParams
    reach: Reach
    attempt: int


def make_world(params: WorldParams) -> World:
    """Draw layouts until the drone can reach enough of one. Same settings, same result."""
    for attempt in range(ATTEMPTS):
        try:
            builder = Builder(params, attempt)
            scene = builder.build()
        except LayoutError:
            continue
        result = reach(scene)
        if result.share >= MIN_REACH and min(result.per_level) >= MIN_LEVEL_REACH:
            place_heat(scene, builder.plans, result)  # only now, so that it has no say in which layout is taken
            return World(scene, params, result, attempt)
    raise LayoutError(f"seed {params.seed}: no usable building in {ATTEMPTS} attempts")


def folder_hash(folder: Path) -> str:
    """One hash over the names and contents of every file in a world folder."""
    digest = hashlib.sha256()
    for path in sorted(p for p in folder.rglob("*") if p.is_file()):
        digest.update(path.relative_to(folder).as_posix().encode() + b"\0" + path.read_bytes())
    return digest.hexdigest()


def write_world(world: World, out_dir: Path) -> tuple[Path, np.ndarray]:
    """Write one world folder, replacing an older version of the same seed."""
    name = f"seed_{world.scene.seed:04d}"
    folder = out_dir / name
    if folder.exists():
        shutil.rmtree(folder)
    (folder / "meshes").mkdir(parents=True)
    for look, mesh in meshes(world.scene).items():
        (folder / "meshes" / f"{look}.obj").write_text(mesh.text(), encoding="utf-8", newline="\n")
    (folder / "meshes" / "surface.mtl").write_text(MATERIAL_FILE, encoding="utf-8", newline="\n")
    (folder / "world.sdf").write_text(world_sdf(world.scene, name), encoding="utf-8", newline="\n")
    meta = to_dict(world.scene, world.params, world.reach, world.attempt)
    (folder / "meta.json").write_text(json.dumps(meta, indent=1, sort_keys=True) + "\n", encoding="utf-8", newline="\n")
    image = world_image(world.scene, world.reach)
    write_rgb(folder / "preview.png", image.shape[1], image.shape[0], image.tobytes())
    return folder, image


def _one(job: tuple[int, Path]) -> tuple[dict[str, object], np.ndarray]:
    seed, out_dir = job
    world = make_world(sample(seed))
    folder, image = write_world(world, out_dir)
    return {"seed": seed, "attempt": world.attempt, "levels": world.scene.levels, "solids": len(world.scene.solids),
            "reachable": world.reach.share, "hazards": world.scene.counts, "sha256": folder_hash(folder)}, image


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--first", type=int, default=0)
    parser.add_argument("--count", type=int, default=24)
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    write_textures(args.out_dir / "textures")
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(_one, [(seed, args.out_dir) for seed in range(args.first, args.first + args.count)]))
    rows = [row for row, _ in results]
    (args.out_dir / "index.json").write_text(json.dumps(rows, indent=1, sort_keys=True) + "\n", encoding="utf-8", newline="\n")
    sheet = contact_sheet([image for _, image in results])
    write_rgb(args.out_dir / "overview.png", sheet.shape[1], sheet.shape[0], sheet.tobytes())
    for row in rows:
        print(f"seed {row['seed']:>3}  {row['levels']} level(s)  {row['solids']:>3} solids  "
              f"{100 * float(str(row['reachable'])):5.1f}% reachable  {str(row['sha256'])[:12]}")


if __name__ == "__main__":
    main()
