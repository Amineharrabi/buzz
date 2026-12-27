"""Were the "Heat signature here" markers right? Compares them with the warm things that the generator put into the building."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any

import numpy as np

from eval.map_report import to_world
from sim.worldgen.heat import SUN_PATCH
from sim.worldgen.scene import Heat, Scene

NEAR_M = 1.0   # a marker this close to something warm points at it


@dataclass(frozen=True)
class HeatReport:
    things: int       # that are warm enough to be marked, in the whole building
    found: int        # of them. The drone never sees every room
    wrong: int        # markers where nothing is warm, or only a sunny wall
    off_m: float      # from a marker to the edge of its thing, at worst
    twice: int        # markers more than one on the same thing

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def _distance(thing: Heat, xy: np.ndarray) -> float:
    """From a place on the floor plan to the edge of the thing, 0 inside."""
    out = np.maximum(np.abs(xy - np.array(thing.centre[:2])) - np.array(thing.size[:2]) / 2, 0.0)
    return float(np.hypot(*out))


def judge_heat(scene: Scene, markers: list[tuple[float, float]]) -> HeatReport:
    """markers: on the map, so from where the drone took off."""
    things = [h for h in scene.heat if h.kind != SUN_PATCH.name]
    places = to_world(scene, np.array(markers).reshape(-1, 2))
    hits: dict[int, list[float]] = {}
    wrong = 0
    for place in places:
        distance, number = min(((_distance(thing, place), i) for i, thing in enumerate(things)), default=(math.inf, -1))
        if distance > NEAR_M:
            wrong += 1
        else:
            hits.setdefault(number, []).append(distance)
    return HeatReport(len(things), len(hits), wrong, round(max((d for ds in hits.values() for d in ds), default=0.0), 2), sum(len(ds) - 1 for ds in hits.values()))
