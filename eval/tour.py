"""A made-up tour through a generated building, and the depth pictures a drone would take on it, without the simulator."""

from __future__ import annotations

import hashlib
import math
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import breadth_first_order

from sim.sensors import corruption, raycast
from sim.sensors.corruption import DepthModel, corrupt_ranges, true_ranges
from sim.sensors.raycast import SceneRays
from sim.worldgen import voxels
from sim.worldgen.scene import Scene
from sim.worldgen.voxels import VOXEL, Grid
from station.mapping.scan import Camera, pixel_rays, quantise

ROOM_TO_FLY = 0.2
SPOTS_APART_M = 2.5
SCAN_EVERY_M = 0.3
FLY_AT_M = 1.1


class Tour:
    """Visits spots all over the reachable part of the building, always flying to the nearest one next."""

    def __init__(self, scene: Scene) -> None:
        self.scene, self.grid = scene, Grid(scene)
        for solid in scene.solids:
            self.grid.fill(solid, ROOM_TO_FLY)
        self.free = ~self.grid.blocked
        number = np.full(self.free.shape, -1)
        number[self.free] = np.arange(np.count_nonzero(self.free))
        pairs = []
        for axis in range(3):
            a = [slice(None)] * 3
            b = [slice(None)] * 3
            a[axis], b[axis] = slice(0, -1), slice(1, None)
            both = self.free[tuple(a)] & self.free[tuple(b)]
            pairs.append(np.stack([number[tuple(a)][both], number[tuple(b)][both]]))
        i, j = np.concatenate(pairs, axis=1)
        n = int(self.free.sum())
        self.graph = coo_matrix((np.ones(len(i), dtype=np.int8), (i, j)), shape=(n, n)).tocsr()
        self.number, self.cells = number, np.argwhere(self.free)

    def _spots(self, reached: np.ndarray) -> list[int]:
        """Reachable cells at flying height, spread out."""
        spots: list[np.ndarray] = []
        out = []
        inside = (self.cells[:, 0] * VOXEL > 2.3) & (self.cells[:, 1] * VOXEL > 2.3)
        for level in range(self.scene.levels):
            layer = int((level * self.scene.level_height + FLY_AT_M) / VOXEL)
            here = np.flatnonzero((self.cells[:, 2] == layer) & reached & inside
                                  & (self.cells[:, 0] * VOXEL < 1.7 + self.scene.width) & (self.cells[:, 1] * VOXEL < 1.7 + self.scene.depth))
            for index in here[::7]:
                if all(np.linalg.norm(self.cells[index] - s) * VOXEL >= SPOTS_APART_M for s in spots):
                    spots.append(self.cells[index])
                    out.append(int(index))
        return out

    def path(self) -> np.ndarray:
        """Points 10 cm apart, in the building's frame."""
        start = self.number[self.grid.index((self.scene.start[0], self.scene.start[1], FLY_AT_M))]
        order, _ = breadth_first_order(self.graph, start, directed=False)
        reached = np.zeros(len(self.cells), dtype=bool)
        reached[order] = True
        todo, at, points = self._spots(reached), int(start), [int(start)]
        while todo:
            order, before = breadth_first_order(self.graph, at, directed=False)
            rank = np.full(len(self.cells), len(order))
            rank[order] = np.arange(len(order))
            goal = min(todo, key=lambda s: rank[s])
            leg = [goal]
            while leg[-1] != at:
                leg.append(int(before[leg[-1]]))
            points += leg[-2::-1]
            todo.remove(goal)
            at = goal
        return self.grid.origin + (self.cells[points] + 0.5) * VOXEL


def _smooth(path: np.ndarray, width: int = 7) -> np.ndarray:
    padded = np.concatenate([np.repeat(path[:1], width // 2, 0), path, np.repeat(path[-1:], width // 2, 0)])
    return np.stack([np.convolve(padded[:, k], np.ones(width) / width, mode="valid") for k in range(3)], axis=-1)


def poses(path: np.ndarray) -> Iterator[tuple[np.ndarray, float, float]]:
    """Position, heading and distance flown for every scan: along the way, and a look all around now and then."""
    smooth, flown, since, yaw = _smooth(path), 0.0, 1e9, 0.0
    for i in range(1, len(smooth)):
        step = smooth[i] - smooth[i - 1]
        flown += float(np.linalg.norm(step))
        since += float(np.linalg.norm(step))
        ahead = smooth[min(i + 3, len(smooth) - 1)] - smooth[i]
        if np.hypot(ahead[0], ahead[1]) > 0.05:
            yaw = math.atan2(ahead[1], ahead[0])
        if since >= SCAN_EVERY_M:
            since = 0.0
            yield smooth[i], yaw, flown
        if i % round(SPOTS_APART_M / VOXEL) == 0:
            for turn in (0.5, 1.0, 1.5):
                yield smooth[i], yaw + turn * math.pi, flown


def _without_lone_echoes(depth: np.ndarray) -> np.ndarray:
    """What onboard/buzz_core/src/depth_rays.cpp does about dust, on a small picture."""
    same = np.zeros(depth.shape, dtype=int)
    padded = np.pad(depth, 1, constant_values=np.nan)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx or dy:
                other = padded[1 + dy:padded.shape[0] - 1 + dy, 1 + dx:padded.shape[1] - 1 + dx]
                same += np.abs(other - depth) < 0.05 + 0.05 * depth
    lone = (depth < 1.7) & (same < 3)
    return np.where(lone, np.nan, depth) if lone.mean() > 0.03 else depth


@dataclass(frozen=True)
class Pictures:
    """Depth pictures along a tour, without any drift: positions in the drone's frame, headings, distance flown."""

    at: np.ndarray
    yaw: np.ndarray
    flown: np.ndarray
    depth: np.ndarray


def take_pictures(scene: Scene, camera: Camera) -> Pictures:
    """Fly the tour and look around. This takes most of the time, but does not depend on the mapping or the drift."""
    rng, rays, pixels, model = np.random.default_rng(scene.seed), SceneRays(scene), pixel_rays(camera), DepthModel()
    length = np.linalg.norm(pixels, axis=1)
    c0, s0 = math.cos(-scene.start_yaw), math.sin(-scene.start_yaw)
    rows = []
    for at, yaw, flown in poses(Tour(scene).path()):
        c, s = math.cos(yaw), math.sin(yaw)
        turn = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        eye, look = at + turn @ np.array(camera.mount), (pixels / length[:, None]) @ turn.T
        ranges = corrupt_ranges(scene, eye, look, true_ranges(rays, eye, look, model), model, rng)
        depth = _without_lone_echoes((ranges / length).reshape(camera.height, camera.width))
        dx, dy = at[0] - scene.start[0], at[1] - scene.start[1]
        rows.append(((c0 * dx - s0 * dy, s0 * dx + c0 * dy, at[2]), yaw - scene.start_yaw, flown, quantise(depth, model.max_range)))
    return Pictures(*(np.array(column) for column in zip(*rows, strict=True)))


def cached_pictures(world: Path, scene: Scene, camera: Camera, cache: Path) -> Pictures:
    """Pictures from an earlier trial, if neither the building nor the code that takes them has changed since."""
    code = [Path(str(module)) for module in (__file__, corruption.__file__, raycast.__file__, voxels.__file__)]
    key = hashlib.sha256(b"".join(file.read_bytes() for file in [world / "meta.json", *code]) + repr(camera).encode()).hexdigest()[:12]
    file = cache / f"{world.name}-{key}.npz"
    if file.exists():
        with np.load(file) as saved:
            return Pictures(**{name: saved[name] for name in ("at", "yaw", "flown", "depth")})
    pictures = take_pictures(scene, camera)
    cache.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(file, **vars(pictures))
    return pictures
