"""A small thermal camera. Gazebo knows no temperatures, so the picture is made here, from the warm boxes of a scene and the ray-caster.

Inside, everything is in kelvin above the surroundings: a room without anything warm is zero all over, apart from the noise. Glass is opaque to
such a camera and mirrors reflect heat badly, so both hide what is behind them and show the temperature of the room, like any other surface.
Only the few rays that point at something warm have to be checked for walls in between. That makes it fast.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

from sim.sensors.corruption import optical_depth
from sim.sensors.raycast import SceneRays, camera_rays
from sim.worldgen.scene import Scene, Solid, Vec3

TOUCH_M = 0.02          # the surface that a ray meets belongs to a warm box if it is this close to it. A sun patch sticks out of its wall by half of that
PARALLEL = 1e-12        # a ray that runs along a box is turned by this much, instead of dividing by zero
COUNTS_PER_K = 100.0    # in the picture that the drone gets
MOST_COUNTS = 65535


@dataclass(frozen=True)
class ThermalModel:
    """Like a FLIR Lepton 2.5 or 3 (assumed). The one in buzz/warm_spots.hpp must see as much as this one."""

    width: int = 80
    height: int = 60
    hz: float = 9.0
    hfov: float = 1.0                      # radians
    mount: Vec3 = (0.05, 0.0, 0.01)        # on the drone, right beside the depth camera
    noise_k: float = 0.05
    blur: float = 0.25                     # share of a pixel's warmth that goes to each of its neighbours, first in one direction, then in the other
    dust_share: float = 1 / 3              # long waves pass dust and smoke more easily: this much of the extinction of light (assumed)
    surroundings_c: float = 15.0           # everything that is not warm, in degrees Celsius (assumed)


@dataclass(frozen=True)
class ScanModel:
    """What buzz::WarmSpots makes of the picture, for the fast tier. Keep the numbers the same as there."""

    stands_out_k: float = 6.0              # (assumed) above the surroundings
    most_runs: int = 30
    one_surface_m: float = 0.6             # (assumed) between the depths in one pixel of the scan


class ThermalCamera:
    def __init__(self, scene: Scene, rays: SceneRays | None = None, model: ThermalModel = ThermalModel()) -> None:
        self.scene, self.rays, self.model = scene, rays or SceneRays(scene), model
        self.pixels = camera_rays(model.width, model.height, model.hfov)
        centre, half = np.array([h.centre for h in scene.heat]).reshape(-1, 3), np.array([h.size for h in scene.heat]).reshape(-1, 3) / 2
        self.low, self.high, self.kelvin = centre - half, centre + half, np.array([h.kelvin for h in scene.heat])

    def picture(self, position: np.ndarray, turn: np.ndarray, rng: np.random.Generator) -> np.ndarray:
        """Kelvin above the surroundings, height x width, as the camera would measure them. turn holds the drone's axes as columns."""
        m = self.model
        sharp = self._warmth(position + turn @ np.array(m.mount), self.pixels @ turn.T).reshape(m.height, m.width)
        return blurred(sharp, m.blur) + rng.normal(0.0, m.noise_k, sharp.shape)

    def warm_pixels(self, position: np.ndarray, turn: np.ndarray, rays: np.ndarray, least_k: float = ScanModel().stands_out_k) -> np.ndarray:
        """For the fast tier: kelvin above the surroundings for the pixels of a scan, 0 where nothing stands out or this camera does not look.

        The rays are unit vectors in the drone's own axes. This leaves out the picture in between, and with it noise and blur: a pixel of a scan is as
        wide as three of the picture, and the noise is a hundredth of what has to stand out.
        """
        m, out = self.model, np.zeros(len(rays))
        side = math.tan(m.hfov / 2)
        seen = np.flatnonzero((rays[:, 0] > 0) & (np.abs(rays[:, 1]) <= side * rays[:, 0]) & (np.abs(rays[:, 2]) <= side * m.height / m.width * rays[:, 0]))
        warmth = self._warmth(position + turn @ np.array(m.mount), rays[seen] @ turn.T)
        out[seen] = np.where(warmth > least_k, warmth, 0.0)
        return out

    def put_in_the_way(self, solid: Solid) -> None:
        """Something that came down during the flight, like the rubble behind the drone. Without it, heat would show through and get a marker on the rubble."""
        self.scene = replace(self.scene, solids=[*self.scene.solids, solid])
        self.rays = SceneRays(self.scene)

    def _warmth(self, origin: np.ndarray, directions: np.ndarray) -> np.ndarray:
        """Per ray, how much warmer than its surroundings the first surface looks through the dust."""
        out = np.zeros(len(directions))
        distance, box = self._first_box(origin, directions)
        for i, kelvin in enumerate(self.kelvin):  # one after the other: a narrow and short bundle of rays has to be checked against few solids
            aimed = np.flatnonzero(np.isfinite(distance) & (box == i))
            if not aimed.size:
                continue
            surface = self.rays.cast(origin, directions[aimed], float(distance[aimed].max()) + TOUCH_M).distance
            seen = aimed[surface >= distance[aimed] - TOUCH_M]
            out[seen] = kelvin * np.exp(-self.model.dust_share * optical_depth(self.scene, origin, directions[seen], distance[seen]))
        return out

    def _first_box(self, origin: np.ndarray, directions: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Distance to the nearest warm box along each ray, inf without one, and which box that is. Walls do not count yet."""
        best, box = np.full(len(directions), np.inf), np.zeros(len(directions), dtype=int)
        if not len(self.kelvin):
            return best, box
        along = 1.0 / np.where(np.abs(directions) < PARALLEL, PARALLEL, directions).T  # (3, rays): much faster than the other way round
        for i, (low, high) in enumerate(zip(self.low - origin, self.high - origin, strict=True)):
            a, b = low[:, None] * along, high[:, None] * along
            enter, leave = np.minimum(a, b).max(axis=0), np.maximum(a, b).min(axis=0)
            nearer = (enter <= leave) & (enter > 0) & (enter < best)
            best[nearer], box[nearer] = enter[nearer], i
        return best, box


def blurred(sharp: np.ndarray, share: float) -> np.ndarray:
    """Every pixel gives this share of its warmth to the pixels on both sides, along the rows and then along the columns."""
    p, middle = np.pad(sharp, 1, mode="edge"), 1 - 2 * share
    rows = share * (p[:-2] + p[2:]) + middle * p[1:-1]
    return share * (rows[:, :-2] + rows[:, 2:]) + middle * rows[:, 1:-1]


def one_surface(depth: np.ndarray, times: int = 2, most_m: float = ScanModel().one_surface_m) -> np.ndarray:
    """For every pixel of a scan, which is times x times pixels of the depth picture: whether they are about equally far away. Where nothing came back, nobody knows."""
    rows, cols = depth.shape[0] // times, depth.shape[1] // times
    blocks = depth.reshape(rows, times, cols, times)
    known = blocks > 0  # not NaN either
    nearest, farthest = np.where(known, blocks, np.inf).min(axis=(1, 3)), np.where(known, blocks, 0.0).max(axis=(1, 3))
    return np.asarray(~np.isfinite(nearest) | (farthest <= nearest + most_m))


def to_counts(kelvin: np.ndarray, model: ThermalModel = ThermalModel()) -> np.ndarray:
    """The picture as the drone gets it on /drone/thermal: mono16, hundredths of a kelvin above 0 degrees Celsius."""
    return np.clip(np.round((kelvin + model.surroundings_c) * COUNTS_PER_K), 0, MOST_COUNTS).astype(np.uint16)


def to_runs(warm: np.ndarray, most: int = ScanModel().most_runs) -> bytes:
    """The field "warm" of a Scan from its warm pixels (height x width): row, first column, count and kelvin at the warmest pixel, one byte each.

    If there are too many runs, the warmest stay. They are in reading order, as buzz::WarmSpots writes them.
    """
    found: list[tuple[int, int, int, float]] = []
    for row in np.flatnonzero(warm.any(axis=1)):
        edges = np.flatnonzero(np.diff(np.concatenate([[False], warm[row] > 0, [False]]).astype(int)))
        found += [(int(row), int(a), int(b - a), float(warm[row, a:b].max())) for a, b in zip(edges[::2], edges[1::2], strict=True)]
    kept = sorted(sorted(found, key=lambda run: -run[3])[:most])
    return bytes(value for row, col, count, kelvin in kept for value in (row, col, count, min(255, round(kelvin))))
