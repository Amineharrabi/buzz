"""Seeded wall textures. Visual odometry needs corners to track, plain walls have none."""

from __future__ import annotations

import math
import random

import numpy as np

RGB = tuple[int, int, int]


def _clamp(value: float) -> int:
    return max(0, min(255, int(value)))


def speckled(size: int, base: RGB, contrast: int, patches: int, seed: int) -> bytes:
    """Random rectangular patches plus fine grain on a base colour.

    contrast 0 gives a perfectly plain wall, which is the texture-poor case.
    """
    if size <= 0:
        raise ValueError("size must be positive")
    rng = random.Random(seed)
    shade = [[0.0] * size for _ in range(size)]
    for _ in range(patches):
        w, h = rng.randint(size // 64 + 1, size // 8), rng.randint(size // 64 + 1, size // 8)
        x0, y0 = rng.randrange(size), rng.randrange(size)
        delta = rng.uniform(-contrast, contrast)
        for y in range(y0, min(size, y0 + h)):
            row = shade[y]
            for x in range(x0, min(size, x0 + w)):
                row[x] = delta
    grain = contrast * 0.15
    out = bytearray()
    for row in shade:
        for value in row:
            v = value + rng.uniform(-grain, grain)
            out += bytes(_clamp(c + v) for c in base)
    return bytes(out)


def _soft_noise(rng: np.random.Generator, size: int, cells: int) -> np.ndarray:
    """Smooth random blotches, about size / cells pixels wide, that repeat without a seam."""
    knots = rng.random((cells, cells)) * 2 - 1
    at = np.arange(size) * cells / size
    i = at.astype(int)
    f = at - i
    f = f * f * (3 - 2 * f)
    j = (i + 1) % cells
    rows = knots[i] * (1 - f)[:, None] + knots[j] * f[:, None]
    return rows[:, i] * (1 - f) + rows[:, j] * f


def weathered(size: int, base: RGB, contrast: float, cracks: int, seed: int) -> bytes:
    """Damaged plaster or concrete: stains at several scales, fine grain and thin dark cracks.

    Contrast is roughly the brightness spread in grey levels. Real walls sit near 10 to 20.
    """
    if size <= 0:
        raise ValueError("size must be positive")
    rng = np.random.Generator(np.random.PCG64(seed))
    shade = np.zeros((size, size))
    for cells in (3, 7, 17, 41, 97):
        shade += _soft_noise(rng, size, cells) * cells ** -0.25
    shade += (rng.random((size, size)) - 0.5) * 0.8
    shade *= contrast / shade.std()
    walk = random.Random(seed)
    for _ in range(cracks):
        x, y, heading = walk.uniform(0, size), walk.uniform(0, size), walk.uniform(0, 2 * math.pi)
        depth = walk.uniform(1.5, 4.0) * contrast
        for _ in range(walk.randint(size // 8, size)):
            heading += walk.gauss(0, 0.25)
            x, y = x + math.cos(heading), y + math.sin(heading)
            shade[int(y) % size, int(x) % size] = -depth
    return np.clip(shade[:, :, None] + np.array(base), 0, 255).astype(np.uint8).tobytes()
