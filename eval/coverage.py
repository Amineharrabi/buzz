"""How much of a building the station's map covers, out of the floor that the drone could have reached."""

from __future__ import annotations

import numpy as np

from eval.map_report import to_world
from sim.worldgen.scene import Scene
from sim.worldgen.voxels import VOXEL, reach
from station.mapping.layout import Cell, Layout


def explored(scene: Scene, layout: Layout) -> tuple[float, list[float]]:
    """Share of the reachable floor that is on the map, for the whole building and per storey."""
    columns = reach(scene).columns
    seen, total = [0] * scene.levels, [int(c.sum()) for c in columns]
    for level in range(scene.levels):
        storey = next((s for s in layout.storeys if abs(s.floor_z - level * scene.level_height) < 0.6), None)
        if storey is None or not total[level]:
            continue
        cells = np.argwhere(storey.cells != Cell.UNKNOWN)
        index = np.floor(to_world(scene, np.array(layout.origin) + (cells + 0.5) * layout.resolution) / VOXEL).astype(int)
        inside = np.all((index >= 0) & (index < columns[level].shape), axis=1)
        drawn = np.zeros_like(columns[level])
        drawn[index[inside, 0], index[inside, 1]] = True
        # The two grids are turned against each other, so single cells may stay empty.
        filled = drawn.copy()
        filled[1:-1, 1:-1] |= drawn[:-2, 1:-1] & drawn[2:, 1:-1] | drawn[1:-1, :-2] & drawn[1:-1, 2:]
        seen[level] = int((filled & columns[level]).sum())
    return sum(seen) / max(1, sum(total)), [round(s / max(1, t), 3) for s, t in zip(seen, total)]
