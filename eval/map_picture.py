"""A picture of the station's floor plans, with the outline of the true walls and the true flight path on top.

  python -m eval.map_picture eval/runs/20261223-191104-go-03 out.png
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from eval.flight_report import read_truth
from eval.map_report import WALL_KINDS
from sim.worldgen.metadata import load_scene
from sim.worldgen.png import write_rgb
from sim.worldgen.scene import Scene
from sim.worldgen.voxels import distance_to, half_extent
from station.mapping.layout import Cell, Layout, Storey, load_layout

PIXEL_M = 0.025
MARGIN_M = 1.0
COLOURS = {Cell.UNKNOWN: (246, 246, 244), Cell.FREE: (214, 234, 214), Cell.WALL: (52, 56, 66), Cell.OBSTACLE: (190, 160, 110), Cell.HOLE: (250, 200, 120)}
TRUE_WALL, PATH = (30, 120, 220), (220, 50, 50)


def storey_image(scene: Scene, layout: Layout, storey: Storey, path: np.ndarray) -> np.ndarray:
    """RGB, y of the building pointing up. path holds the drone's true positions in the building."""
    xs = np.arange(-MARGIN_M, scene.width + MARGIN_M, PIXEL_M) + PIXEL_M / 2
    ys = np.arange(-MARGIN_M - 1.5, scene.depth + MARGIN_M, PIXEL_M) + PIXEL_M / 2
    gx, gy = np.meshgrid(xs, ys)
    c, s = math.cos(scene.start_yaw), math.sin(scene.start_yaw)
    dx, dy = gx - scene.start[0], gy - scene.start[1]
    cells = np.floor((np.stack([c * dx + s * dy, -s * dx + c * dy], -1) - layout.origin) / layout.resolution).astype(int)
    inside = np.all((cells >= 0) & (cells < layout.shape), axis=-1)
    value = np.zeros(gx.shape, dtype=int)
    value[inside] = storey.cells[cells[inside][:, 0], cells[inside][:, 1]]
    image = np.array([COLOURS[Cell(k)] for k in range(len(Cell))], dtype=np.uint8)[value]
    height = round(storey.floor_z / scene.level_height) * scene.level_height + 1.2
    points = np.stack([gx, gy, np.full_like(gx, height)], -1).reshape(-1, 3)
    for solid in scene.solids:
        if solid.kind in WALL_KINDS and abs(solid.centre[2] - height) <= half_extent(solid)[2]:
            near = np.flatnonzero(np.all(np.abs(points[:, :2] - np.array(solid.centre[:2])) <= half_extent(solid)[:2] + 0.1, axis=1))
            edge = np.abs(distance_to(solid, points[near]) - PIXEL_M / 2) < PIXEL_M / 2 + 1e-6
            image.reshape(-1, 3)[near[edge & (distance_to(solid, points[near]) > 0)]] = TRUE_WALL
    here = path[np.abs(path[:, 2] - height) < scene.level_height / 2]
    col, row = ((here[:, 0] - xs[0]) / PIXEL_M).astype(int), ((here[:, 1] - ys[0]) / PIXEL_M).astype(int)
    good = (col >= 0) & (col < len(xs) - 1) & (row >= 0) & (row < len(ys) - 1)
    for a, b in ((0, 0), (0, 1), (1, 0), (1, 1)):
        image[row[good] + a, col[good] + b] = PATH
    return image[::-1]


def draw(scene: Scene, layout: Layout, path: np.ndarray, file: Path) -> None:
    """All storeys side by side, the ground floor on the left."""
    images = [storey_image(scene, layout, storey, path) for storey in layout.storeys]
    if images:
        gap = np.full((images[0].shape[0], 12, 3), 255, dtype=np.uint8)
        whole = np.concatenate([part for image in images for part in (image, gap)][:-1], axis=1)
        write_rgb(file, whole.shape[1], whole.shape[0], whole.tobytes())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    world = json.loads((args.run / "config.json").read_text(encoding="utf-8"))["world"]
    scene = load_scene(Path(f"sim/worlds/seed_{world:04d}/meta.json"))
    draw(scene, load_layout(args.run / "map.npz"), read_truth(args.run / "truth.csv")[1], args.out)


if __name__ == "__main__":
    main()
