"""The two small downward sensors: optical flow and a laser range finder.

Values follow typical parts for tiny drones (PMW3901-class flow, VL53L1-class range), not a measured device.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from sim.sensors.raycast import SceneRays, SolidRays
from sim.worldgen.scene import Solid


@dataclass(frozen=True)
class RangeModel:
    shortest: float = 0.04
    longest: float = 3.5
    noise_base: float = 0.004
    noise_per_metre: float = 0.01


@dataclass(frozen=True)
class FlowModel:
    noise: float = 0.05          # rad/s
    scale_error: float = 0.02    # constant share of the reading
    max_rate: float = 7.4        # rad/s
    shortest: float = 0.08       # metres above ground, below this the floor is out of focus
    dark: float = 2.0            # brightness of the floor, as a camera would see it (0-255), below which it sees nothing
    dim: float = 8.0             # below this it gets worse
    own_light: float = 8.0       # brightness its own small LED adds to a floor 1 m below. Falls with the square of the height


@dataclass(frozen=True)
class Flow:
    x: float
    y: float
    quality: int


def measure_range(rays: SceneRays | None, position: np.ndarray, turn: np.ndarray, model: RangeModel, rng: np.random.Generator, more: Sequence[Solid] = ()) -> float:
    """Distance to whatever is below the drone, NaN out of range. Without a building the floor is at height zero. more: what moves about in it."""
    down = turn @ np.array([0.0, 0.0, -1.0])
    if rays is not None:
        true = float(rays.cast(position, down[None, :], model.longest).distance[0])
    else:
        true = position[2] / -down[2] if down[2] < -0.1 else math.inf
    if more:
        true = min(true, float(SolidRays(more).cast(position, down[None, :], model.longest).distance[0]))
    if not true <= model.longest:
        return math.nan
    return max(model.shortest, true + float(rng.normal()) * (model.noise_base + model.noise_per_metre * true))


def floor_light(surroundings: float, height: float, model: FlowModel) -> float:
    """Brightness of the floor below. What the forward camera sees stands in for the light in the room."""
    return surroundings + (model.own_light / max(height, 0.05) ** 2 if math.isfinite(height) else 0.0)


def measure_flow(velocity: np.ndarray, rate: np.ndarray, height: float, light: float, period_s: float, model: FlowModel,
                 rng: np.random.Generator) -> Flow:
    """Angles the ground appears to move by in one period, in PX4's axes (x forward, y right) and signs.

    Velocity and rate are in the drone's own axes with x forward and y left. PX4 counts flow as positive
    when it looks like a right-handed turn of the sensor.
    """
    if not math.isfinite(height) or height < model.shortest or light < model.dark:
        return Flow(0.0, 0.0, 0)
    about_x = rate[0] - (-velocity[1]) / height
    about_y = -rate[1] + velocity[0] / height
    if math.hypot(about_x, about_y) > model.max_rate:
        return Flow(0.0, 0.0, 0)
    clear = min(1.0, (light - model.dark) / (model.dim - model.dark))
    noise = model.noise * (1.0 + 3.0 * (1.0 - clear))
    x, y = (float(v * (1.0 + model.scale_error) + rng.normal() * noise) * period_s for v in (about_x, about_y))
    return Flow(x, y, round(60 + 195 * clear))
