"""One depth picture from the drone, small enough for a weak radio link, and how to turn it into points."""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from scipy.ndimage import uniform_filter

# Values of a pixel. Everything in between is a distance along the camera axis.
SILENT = 0        # nothing came back
CLEAR = 255       # nothing within reach
STEP_M = 0.02     # one unit, so 254 units reach 5.08 m
SILENT_CLEAR_M = 1.5  # even dark surfaces answer up to here, so silence means there is nothing


@dataclass(frozen=True)
class Camera:
    width: int = 56
    height: int = 43
    hfov: float = 1.85
    mount: tuple[float, float, float] = (0.05, 0.0, 0.01)  # in the drone's body frame


@dataclass(frozen=True)
class Scan:
    """Pose in the drone's own frame: metres, z up, x along the nose at takeoff."""

    seq: int
    time_s: float
    position: tuple[float, float, float]
    attitude: tuple[float, float, float, float]  # w, x, y, z
    depth: np.ndarray                            # uint8, height x width
    drift_m: float = 0.0                         # how far the position may have drifted since the previous scan
    own_map: tuple[float, float, float] | None = None  # the same position on the drone's own map
    warm: bytes = b""                            # runs of pixels that are warmer than what is around them, see station/watching/heat.py


def rotate(q: tuple[float, float, float, float], v: np.ndarray) -> np.ndarray:
    """Turn vectors (n, 3) by a unit quaternion."""
    w, u = q[0], np.array(q[1:])
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


@lru_cache(maxsize=4)
def pixel_rays(camera: Camera) -> np.ndarray:
    """Per pixel, the vector whose length along the camera axis is 1 (x forward, y left, z up)."""
    focal = camera.width / 2 / math.tan(camera.hfov / 2)
    u, v = np.meshgrid(np.arange(camera.width), np.arange(camera.height))
    return np.stack([np.ones(u.shape), (camera.width / 2 - 0.5 - u) / focal, (camera.height / 2 - 0.5 - v) / focal], axis=-1).reshape(-1, 3)


def quantise(depth_m: np.ndarray, max_range: float) -> np.ndarray:
    """Distances in metres (NaN = silent, inf = clear) to pixel values."""
    out = np.clip(np.round(np.nan_to_num(np.minimum(depth_m, 1e3), nan=0.0) / STEP_M), 1, CLEAR - 1).astype(np.uint8)
    out[~(depth_m <= max_range)] = CLEAR
    out[np.isnan(depth_m)] = SILENT
    return out


def to_points(scan: Scan, camera: Camera) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Camera position, points on surfaces, and points up to which the view is clear."""
    rays = pixel_rays(camera)
    value = scan.depth.ravel()
    origin = np.array(scan.position) + rotate(scan.attitude, np.array([camera.mount]))[0]
    hit = (value != SILENT) & (value != CLEAR)
    length = np.linalg.norm(rays, axis=1)
    reach = np.where(value == CLEAR, (CLEAR - 1) * STEP_M / length, SILENT_CLEAR_M / length)
    hits = origin + rotate(scan.attitude, rays[hit] * (value[hit, None] * STEP_M))
    clear = origin + rotate(scan.attitude, rays[~hit] * reach[~hit, None])
    return origin, hits, clear


PATCH = 5            # pixels on a side
LEAST_PIXELS = 13    # of the 25
ROUGH_M, ROUGH_SHARE = 0.012, 0.012  # largest typical deviation from a plane: in metres, and as a share of the distance.
#                                      A little more than the noise of the sensor, so a patch across a corner does not pass


def surface(scan: Scan, camera: Camera) -> tuple[np.ndarray, np.ndarray]:
    """Points on flat surfaces and the way these face, towards the camera. Edges and lone points are left out.

    On a plane, one divided by the depth is linear across the picture. So a plane is fitted to the patch around every
    pixel by least squares, which also averages the noise away.
    """
    rays = pixel_rays(camera).reshape(camera.height, camera.width, 3)
    hit = (scan.depth != SILENT) & (scan.depth != CLEAR)
    q = np.where(hit, 1.0 / np.maximum(scan.depth * STEP_M, STEP_M), 0.0)
    terms = np.stack([np.ones_like(q), rays[..., 1], rays[..., 2]])

    def around(values: np.ndarray) -> np.ndarray:
        return uniform_filter(values, PATCH, mode="constant") * PATCH**2

    count = around(hit.astype(float))
    good = hit & (count >= LEAST_PIXELS - 0.5)
    matrix = np.array([[around(hit * a * b)[good] for a in terms] for b in terms]).transpose(2, 0, 1)
    right = np.array([around(q * a)[good] for a in terms]).T
    even = np.linalg.det(matrix) > 1e-9  # the pixels do not all lie on one line
    matrix, right, ray, at = matrix[even], right[even], rays[good][even], q[good][even]
    plane = np.linalg.solve(matrix, right[..., None])[..., 0]
    left = np.maximum(around(q * q)[good][even] - np.sum(plane * right, axis=1), 0.0)  # sum of squared deviations
    fitted = np.sum(plane * ray, axis=1)
    rough = (ROUGH_SHARE + ROUGH_M * at) * at  # in units of one over depth
    flat = (fitted > 0.15) & (np.sqrt(left / count[good][even]) < rough) & (np.abs(fitted - at) < 2.5 * rough)
    points = ray[flat] / fitted[flat, None]
    normals = -plane[flat] / np.linalg.norm(plane[flat], axis=1, keepdims=True)
    eye = np.array(scan.position) + rotate(scan.attitude, np.array([camera.mount]))[0]
    return eye + rotate(scan.attitude, points), rotate(scan.attitude, normals)
