"""What real sensors get wrong and Gazebo does not model: glass, mirrors, dust, smoke and low light.

The constants are plausible values from general sensor behaviour. They are not fitted to a real device,
so they must be replaced with measurements once hardware is chosen.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from sim.sensors.raycast import SceneRays
from sim.worldgen.scene import Scene


@dataclass(frozen=True)
class DepthModel:
    """An infrared time-of-flight camera."""

    max_range: float = 5.0         # on a matt wall in clear air
    noise_base: float = 0.005      # metres
    noise_per_metre: float = 0.008
    glass_angle: float = math.radians(12)  # glass answers only when looked at almost straight on
    speckle: float = 0.25          # spread of the signal strength
    backscatter: float = 0.3       # chance of a false echo in fully opaque dust


@dataclass(frozen=True)
class CameraModel:
    """A small global-shutter camera with automatic gain."""

    full_well: float = 4000.0      # electrons at brightness 255 before gain
    read_noise: float = 6.0        # electrons
    target: float = 90.0           # brightness the automatic gain aims for
    max_gain: float = 12.0


def optical_depth(scene: Scene, origin: np.ndarray, directions: np.ndarray, distance: np.ndarray) -> np.ndarray:
    """How much dust and smoke lies between the sensor and each distance. 1 leaves 37% of the light."""
    depth = scene.dust * distance
    for cloud in scene.smoke:
        to_centre = np.array(cloud.centre) - origin
        middle = directions @ to_centre
        half_chord = np.sqrt(np.maximum(cloud.radius ** 2 - (to_centre @ to_centre - middle ** 2), 0.0))
        inside = np.minimum(distance, middle + half_chord) - np.maximum(0.0, middle - half_chord)
        depth = depth + cloud.extinction * np.maximum(inside, 0.0)
    return depth


def _mirror_ranges(rays: SceneRays, origin: np.ndarray, directions: np.ndarray, distance: np.ndarray, normal: np.ndarray, max_range: float) -> np.ndarray:
    """A mirror shows whatever it reflects, at the length of the folded path."""
    out = np.full(len(directions), np.inf)
    bounced = directions - 2 * np.sum(directions * normal, axis=1, keepdims=True) * normal
    points = origin + directions * distance[:, None]
    # One origin per call, so group the pixels by a coarse patch of the mirror. The error stays under 5 cm.
    patch = np.round(points / 0.05).astype(int)
    _, group = np.unique(patch, axis=0, return_inverse=True)
    group = group.ravel()
    for g in range(group.max() + 1 if group.size else 0):
        members = np.flatnonzero(group == g)
        spot = points[members].mean(axis=0) + normal[members[0]] * 1e-3
        out[members] = distance[members] + rays.cast(spot, bounced[members], max_range).distance
    return out


def apply_panes(rays: SceneRays, origin: np.ndarray, directions: np.ndarray, ranges: np.ndarray, model: DepthModel) -> np.ndarray:
    """Correct ranges that treat mirrors as walls and glass as air, whether they come from Gazebo or a ray-caster."""
    present = np.unique(rays.materials)
    mirror = rays.cast(origin, directions, model.max_range, skip=tuple(m for m in present if m != "mirror"))
    shown = np.flatnonzero((mirror.solid >= 0) & (mirror.distance <= ranges + 0.015))
    out = ranges.copy()
    if shown.size:
        out[shown] = _mirror_ranges(rays, origin, directions[shown], mirror.distance[shown], mirror.normal[shown], model.max_range)
    glass = rays.cast(origin, directions, model.max_range, skip=tuple(m for m in present if m != "glass"))
    straight = -np.sum(directions * glass.normal, axis=1) >= math.cos(model.glass_angle)
    return np.where((glass.solid >= 0) & straight & (glass.distance < out), glass.distance, out)


def true_ranges(rays: SceneRays, origin: np.ndarray, directions: np.ndarray, model: DepthModel) -> np.ndarray:
    """Distance an ideal infrared sensor would report, without needing Gazebo."""
    base = rays.cast(origin, directions, model.max_range, skip=("glass",)).distance
    return apply_panes(rays, origin, directions, base, model)


def corrupt_ranges(scene: Scene, origin: np.ndarray, directions: np.ndarray, ranges: np.ndarray, model: DepthModel, rng: np.random.Generator) -> np.ndarray:
    """Add noise, lost returns and false echoes. Lost returns are NaN, as in most depth drivers."""
    reach = np.minimum(ranges, model.max_range)
    thickness = optical_depth(scene, origin, directions, reach)
    with np.errstate(divide="ignore"):
        signal = np.exp(-2 * thickness) * (model.max_range / np.maximum(reach, 0.05)) ** 2 * np.exp(rng.normal(0, model.speckle, len(ranges)))
    out = np.where((ranges <= model.max_range) & (signal >= 1.0), ranges, np.nan)
    out = out + rng.normal(0, 1, len(ranges)) * (model.noise_base + model.noise_per_metre * reach)
    echo = rng.random(len(ranges)) < model.backscatter * -np.expm1(-2 * thickness)
    out[echo] = 0.1 + rng.random(int(echo.sum())) ** 2 * np.minimum(reach[echo], 1.5)
    return out


@lru_cache(maxsize=8)
def _stretch_weights(coarse: int, fine: int) -> np.ndarray:
    """Linear interpolation from the centres of coarse cells to the centres of pixels, as a (fine, coarse) matrix."""
    at = np.clip((np.arange(fine) + 0.5) * coarse / fine - 0.5, 0, coarse - 1)
    low = np.minimum(at.astype(int), max(coarse - 2, 0))
    weights = np.zeros((fine, coarse), dtype=np.float32)
    weights[np.arange(fine), low] = 1 - (at - low)
    if coarse > 1:
        weights[np.arange(fine), low + 1] = at - low
    return weights


def corrupt_image(grey: np.ndarray, thickness: np.ndarray | None, model: CameraModel, rng: np.random.Generator, views: int = 1) -> np.ndarray:
    """Haze from dust or smoke, then automatic gain with the noise that comes with it.

    Thickness is the optical depth on a coarse grid over one view, or None in clear air. It must be stretched
    smoothly: hard steps would stand still in the picture and tell visual odometry that the drone does too.
    With several views, they lie side by side in the image and share the thickness and the gain.
    """
    light = grey.astype(np.float32)
    if thickness is not None:
        height, width = grey.shape[0], grey.shape[1] // views
        rows, cols = _stretch_weights(thickness.shape[0], height), _stretch_weights(thickness.shape[1], width)
        kept = np.tile(rows @ np.exp(-thickness).astype(np.float32) @ cols.T, (1, views))
        light = light * kept + light.mean() * (1 - kept)
    gain = min(model.max_gain, max(1.0, model.target / max(float(light.mean()), 0.1)))
    electrons = light * (model.full_well / 255)
    noise = rng.standard_normal(grey.shape, dtype=np.float32) * np.sqrt(electrons + model.read_noise ** 2)
    return np.clip((electrons + noise) * (255 / model.full_well) * gain, 0, 255).astype(np.uint8)
