"""Distances from a point to a Scene's solids. Used by the sensor models, and by the fast simulator later."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from sim.worldgen.scene import Scene, Solid, rotation

CHUNK = 4096  # rays handled at once, to keep memory small
WORLD_M = 1e3  # further than anything in a scene
SLACK_M = 1e-6  # so that rounding never loses a solid that a ray just touches


@dataclass(frozen=True)
class Hits:
    distance: np.ndarray  # metres along each ray, inf if nothing was hit
    solid: np.ndarray     # index into SolidRays.materials, -1 if nothing was hit
    normal: np.ndarray    # unit surface normal, facing the ray


class SolidRays:
    """Solids as arrays. Wires and bars are treated as square rods of the same thickness."""

    def __init__(self, solids: Sequence[Solid]) -> None:
        self.materials = np.array([s.material for s in solids])
        self.centre = np.array([s.centre for s in solids])
        self.half = np.array([s.size for s in solids]) / 2
        self.axes = np.array([rotation(s.rpy) for s in solids])  # columns are the solid's own axes
        self.radius = np.linalg.norm(self.half, axis=1)
        self.extent = np.einsum("nij,nj->ni", np.abs(self.axes), self.half)  # half the upright box around each solid

    def cast(self, origin: np.ndarray, directions: np.ndarray, max_range: float, skip: tuple[str, ...] = ()) -> Hits:
        """First surface along each unit direction (n, 3). Materials in skip are looked through."""
        n = len(directions)
        distance, solid, normal = np.full(n, np.inf), np.full(n, -1), np.zeros((n, 3))
        if not n:
            return Hits(distance, solid, normal)
        close = np.linalg.norm(self.centre - origin, axis=1) - self.radius <= max_range
        chosen = np.flatnonzero(close & self._in_the_way(origin, directions, max_range) & ~np.isin(self.materials, skip))
        if not chosen.size:
            return Hits(distance, solid, normal)
        for start in range(0, n, CHUNK):
            part = slice(start, min(n, start + CHUNK))
            distance[part], solid[part], normal[part] = self._cast_some(origin, directions[part], chosen, max_range)
        return Hits(distance, solid, normal)

    def _in_the_way(self, origin: np.ndarray, directions: np.ndarray, max_range: float) -> np.ndarray:
        """Solids inside the upright box around all the rays. The others cannot be hit, and few rays in one direction leave out most of them."""
        ends = origin + directions * min(max_range, WORLD_M)
        low, high = np.minimum(origin, ends.min(axis=0)) - SLACK_M, np.maximum(origin, ends.max(axis=0)) + SLACK_M
        return np.all((self.centre - self.extent <= high) & (self.centre + self.extent >= low), axis=1)

    def _cast_some(self, origin: np.ndarray, directions: np.ndarray, chosen: np.ndarray, max_range: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        axes, half = self.axes[chosen], self.half[chosen]
        start = np.einsum("nij,ni->nj", axes, origin - self.centre[chosen])[:, None, :]  # (solids, 1, 3)
        along = np.einsum("nij,mi->nmj", axes, directions)                               # (solids, rays, 3)
        along = np.where(np.abs(along) < 1e-12, 1e-12, along)
        a, b = (-half[:, None, :] - start) / along, (half[:, None, :] - start) / along
        enter, leave = np.minimum(a, b), np.maximum(a, b)
        first, last = enter.max(axis=2), leave.min(axis=2)
        t = np.where((first <= last) & (first > 1e-6), first, np.inf)
        best = t.argmin(axis=0)
        rays = np.arange(len(directions))
        found = t[best, rays]
        hit = np.isfinite(found) & (found <= max_range)  # with an endless range, too, a miss is not a hit
        face = enter[best, rays].argmax(axis=1)
        normal = axes[best, :, face] * -np.sign(along[best, rays, face])[:, None]
        return np.where(hit, found, np.inf), np.where(hit, chosen[best], -1), np.where(hit[:, None], normal, 0.0)


class SceneRays(SolidRays):
    """A whole building with the ground it stands on."""

    def __init__(self, scene: Scene) -> None:
        super().__init__([*scene.solids, scene.ground()])


def camera_rays(width: int, height: int, hfov: float, step: int = 1) -> np.ndarray:
    """Unit rays through the pixel centres of a pinhole camera (x forward, y left, z up), row by row."""
    focal = width / 2 / math.tan(hfov / 2)
    u, v = np.meshgrid(np.arange(step // 2, width, step), np.arange(step // 2, height, step))
    rays = np.stack([np.ones(u.shape), (width / 2 - 0.5 - u) / focal, (height / 2 - 0.5 - v) / focal], axis=-1).reshape(-1, 3)
    return rays / np.linalg.norm(rays, axis=1, keepdims=True)
