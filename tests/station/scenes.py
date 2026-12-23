"""Simple made-up surroundings for the mapping tests."""

from __future__ import annotations

import math

import numpy as np

from station.mapping.scan import Camera, Scan, pixel_rays, quantise

CAMERA = Camera()
Box = tuple[tuple[float, float, float], tuple[float, float, float]]


def scan_box(seq: int, at: tuple[float, float, float], yaw: float, box: Box, told: tuple[tuple[float, float, float], float] | None = None,
             noise: float = 0.0) -> Scan:
    """What the drone sees inside an empty box, given by two corners. told is where the drone thinks it is, if it is wrong."""
    rays, (c, s) = pixel_rays(CAMERA), (math.cos(yaw), math.sin(yaw))
    look = np.stack([c * rays[:, 0] - s * rays[:, 1], s * rays[:, 0] + c * rays[:, 1], rays[:, 2]], axis=-1)
    look = np.where(np.abs(look) < 1e-9, 1e-9, look)
    eye = np.array(at) + [c * CAMERA.mount[0], s * CAMERA.mount[0], CAMERA.mount[2]]
    low, high = np.array(box[0]), np.array(box[1])
    depth = np.where(look > 0, (high - eye) / look, (low - eye) / look).min(axis=1)
    depth = depth * (1 + noise * np.random.default_rng(seq).normal(size=len(depth)))
    place, heading = told or (at, yaw)
    return Scan(seq, seq * 0.3, place, (math.cos(heading / 2), 0.0, 0.0, math.sin(heading / 2)), quantise(depth.reshape(CAMERA.height, CAMERA.width), 5.0))
