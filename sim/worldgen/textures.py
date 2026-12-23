"""Seeded wall textures. Visual odometry needs corners to track, plain walls have none."""

from __future__ import annotations

import random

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
