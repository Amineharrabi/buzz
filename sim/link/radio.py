"""How well a radio reaches from one place in a building to another.

Loss with distance: 40 dB in the first metre and an exponent of 3, measured indoors at 2.45 GHz (Kang and Seo 2020).
Loss in walls: from the material and the length of the way through it, with the constants of ITU-R P.2040-2. For 25 cm of
concrete this gives 18 dB including the two surfaces. Kang and Seo measured 17.8 dB per wall of that thickness.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from sim.worldgen.scene import Scene, Solid, rotation

GHZ = 2.45
FIRST_METRE_DB = 40.2      # free space at 2.45 GHz
EXPONENT = 3.0
SURFACE_DB = 0.9           # reflected at each of the two faces of a slab
METAL_DB = 30.0            # a wire or a bar. The radio finds a way around it
THIN_M = 0.05              # metal thinner than this does not count at all: the wave is 12 cm long
# Relative permittivity, and the c and d of the conductivity c * f^d, from table 3 of ITU-R P.2040-2.
CONCRETE, BRICK, WOOD, GLASS = (5.24, 0.0462, 0.7822), (3.91, 0.0238, 0.16), (1.99, 0.0047, 1.0718), (6.31, 0.0036, 1.3394)
MATERIALS = {"wall": CONCRETE, "plain_wall": CONCRETE, "floor": CONCRETE, "ceiling": CONCRETE, "concrete": CONCRETE, "ground": CONCRETE,
             "wood": WOOD, "glass": GLASS, "mirror": GLASS}


def decibels_per_metre(material: tuple[float, float, float]) -> float:
    permittivity, c, d = material
    return 1636.0 * c * GHZ**d / math.sqrt(permittivity)


@dataclass(frozen=True)
class RadioConfig:
    """A small 2.4 GHz radio, slow and far-reaching. Typical values, to be replaced by those of the real one."""

    power_dbm: float = 18.0
    floor_dbm: float = -92.0        # half of the packets are lost at this strength
    softness_db: float = 1.5        # how quickly it gets worse around there
    fading_db: float = 4.0          # moving by half a wavelength changes the strength by about this much
    fading_s: float = 0.4           # so long one such change lasts at walking pace
    least_loss: float = 0.005       # even next to each other


class Walls:
    """Finds what lies between two places."""

    def __init__(self, solids: Sequence[Solid]) -> None:
        kept = [s for s in solids if s.material != "metal" or min(s.size) >= THIN_M]
        self.centre = np.array([s.centre for s in kept]).reshape(-1, 3)
        self.half = np.array([s.size for s in kept]).reshape(-1, 3) / 2
        self.turn = np.array([rotation(s.rpy) for s in kept]).reshape(-1, 3, 3)
        self.metal = np.array([s.material == "metal" for s in kept], dtype=bool)
        self.per_metre = np.array([0.0 if s.material == "metal" else decibels_per_metre(MATERIALS[s.material]) for s in kept])

    def loss_db(self, a: np.ndarray, b: np.ndarray) -> float:
        """Lost in everything the straight line passes through."""
        if not len(self.centre):
            return 0.0
        way = b - a
        start, step = np.einsum("nij,ni->nj", self.turn, a - self.centre), np.einsum("nij,i->nj", self.turn, way)
        step = np.where(np.abs(step) < 1e-9, 1e-9, step)
        first, second = (-self.half - start) / step, (self.half - start) / step
        enter, leave = np.minimum(first, second).max(axis=1), np.maximum(first, second).min(axis=1)
        inside = np.clip(leave, 0, 1) - np.clip(enter, 0, 1)
        hit = inside > 0
        through = inside[hit] * float(np.linalg.norm(way))
        return float((through * self.per_metre[hit] + np.where(self.metal[hit], METAL_DB, 2 * SURFACE_DB)).sum())


class Radio:
    """The strength of the signal between two moving places, and how likely a packet gets through."""

    def __init__(self, scene: Scene, config: RadioConfig, rng: np.random.Generator) -> None:
        self.walls, self.config, self.rng = Walls([*scene.solids, scene.ground()]), config, rng
        self.fading, self.faded_s = 0.0, -math.inf

    def strength_dbm(self, a: np.ndarray, b: np.ndarray, now_s: float) -> float:
        far = max(1.0, float(np.linalg.norm(b - a)))
        return self.config.power_dbm - FIRST_METRE_DB - 10 * EXPONENT * math.log10(far) - self.walls.loss_db(a, b) + self._fade(now_s)

    def _fade(self, now_s: float) -> float:
        """Reflections add up differently every few centimetres, so the strength wanders around its mean."""
        keep = math.exp(-max(0.0, now_s - self.faded_s) / self.config.fading_s) if math.isfinite(self.faded_s) else 0.0
        self.faded_s = now_s
        self.fading = keep * self.fading + math.sqrt(1 - keep**2) * float(self.rng.normal(0.0, self.config.fading_db))
        return self.fading

    def loss(self, strength_dbm: float) -> float:
        """The share of packets that get lost."""
        c = self.config
        return c.least_loss + (1 - c.least_loss) / (1 + math.exp(min(60.0, (strength_dbm - c.floor_dbm) / c.softness_db)))
