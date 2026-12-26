"""Finds the storeys in a voxel map and flattens each one to a floor plan."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from station.mapping.layout import Cell

UNKNOWN, FREE, SOLID = 0, 1, 2


@dataclass(frozen=True)
class StoreyConfig:
    takeoff_m: float = 0.0           # height of the takeoff point above the ground. Not 0 if the drone starts from somebody's chest
    takeoff_spread_m: float = 0.3    # and people are not all of the same height
    least_height_m: float = 2.0      # from one floor to the next
    least_floor_m2: float = 3.0      # of floor seen, before it counts as a storey
    headroom_m: float = 0.6          # free space above something that counts as floor
    band_low_m: float = 0.3          # walls are looked for between these heights above the floor
    band_high_m: float = 1.9
    wall_share: float = 0.5          # of the band, seen as solid, that makes a wall
    least_wall_m: float = 0.4        # and at least this much
    hole_depth_m: float = 0.5        # nothing solid down to here means the floor is missing


def _floor_area(state: np.ndarray, resolution: float, config: StoreyConfig) -> np.ndarray:
    """Per layer, the square metres of solid cells with free space above them."""
    room = max(1, round(config.headroom_m / resolution))
    layers = state.shape[2]
    area = np.zeros(layers)
    for z in range(layers - room):
        solid = state[:, :, z] == SOLID
        if solid.any():
            area[z] = np.count_nonzero(solid & np.all(state[:, :, z + 1:z + 1 + room] == FREE, axis=2)) * resolution**2
    return area


def find_floors(state: np.ndarray, resolution: float, first_layer: int, config: StoreyConfig) -> list[int]:
    """Layers that hold a floor, from the bottom up. first_layer is the height of layer 0 in cells above the takeoff point.

    There is always a floor where the drone took off, or below the dock it started from. Others need enough visible floor. Heights are
    a little uncertain, so a floor may be spread over neighbouring layers.
    """
    area = _floor_area(state, resolution, config)
    smooth = np.convolve(area, np.ones(5), mode="same")
    apart = round(config.least_height_m / resolution)
    ground = -1 - first_layer - round(config.takeoff_m / resolution)
    reach = 3 + (round(config.takeoff_spread_m / resolution) if config.takeoff_m else 0)
    lowest = max(0, ground - reach)
    near_ground = area[lowest:ground + reach + 1]
    floors = [lowest + int(near_ground.argmax()) if near_ground.any() else ground]
    for z in np.argsort(-smooth):
        if smooth[z] < config.least_floor_m2:
            break
        if all(abs(int(z) - f) >= apart for f in floors):
            nearby = slice(max(0, z - 2), z + 3)
            floors.append(nearby.start + int(area[nearby].argmax()))
    return sorted(floors)


def draw_storey(state: np.ndarray, floor: int, resolution: float, config: StoreyConfig) -> np.ndarray:
    """The floor plan above one floor layer, as values of Cell."""
    low, high = floor + round(config.band_low_m / resolution), floor + round(config.band_high_m / resolution)
    band = state[:, :, max(0, low):high]
    solid, free = np.count_nonzero(band == SOLID, axis=2), np.count_nonzero(band == FREE, axis=2)
    out = np.full(state.shape[:2], Cell.UNKNOWN, dtype=np.uint8)
    out[free >= 2] = Cell.FREE
    deep = round(config.hole_depth_m / resolution)
    below = state[:, :, max(0, floor - deep):floor + 2]
    out[(out == Cell.FREE) & np.all(below == FREE, axis=2)] = Cell.HOLE
    out[solid >= 1] = Cell.OBSTACLE
    wall = (solid * resolution >= config.least_wall_m) & (solid >= config.wall_share * (solid + free))
    out[wall] = Cell.WALL
    return out
