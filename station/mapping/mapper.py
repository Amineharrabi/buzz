"""Builds the station's map: OctoMap keeps the evidence, and this keeps the floor plans that follow from it."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from buzz_octomap import OctoMap

from station.mapping.aligner import Aligner, AlignerConfig, Correction
from station.mapping.layout import Layout
from station.mapping.scan import Camera, Scan, to_points
from station.mapping.storeys import StoreyConfig, draw_storey, find_floors

UNKNOWN, FREE, SOLID = 0, 1, 2


@dataclass(frozen=True)
class MapperConfig:
    resolution: float = 0.1
    size: tuple[float, float, float] = (44.0, 44.0, 14.0)  # metres around the takeoff point
    below_start: float = 2.0
    storeys: StoreyConfig = StoreyConfig()
    aligner: AlignerConfig | None = AlignerConfig()  # None trusts the drone's own position

    @classmethod
    def from_dock(cls, height_m: float) -> MapperConfig:
        """For a drone that starts so high above the ground, on somebody's chest."""
        return cls(storeys=StoreyConfig(takeoff_m=height_m))


class Mapper:
    def __init__(self, config: MapperConfig | None = None, camera: Camera | None = None) -> None:
        self.config = config or MapperConfig()
        self.camera = camera or Camera()
        r = self.config.resolution
        self.shape = tuple(int(round(s / r)) for s in self.config.size)
        # The first cell, counted in cells from the takeoff point.
        self.first = np.array([-self.shape[0] // 2, -self.shape[1] // 2, -int(round(self.config.below_start / r))])
        self.tree = OctoMap(r)
        self.aligner = Aligner(self.camera, self.config.aligner) if self.config.aligner else None
        self.state = np.zeros(self.shape, dtype=np.uint8)
        self.layout = Layout(r, (float(self.first[0] * r), float(self.first[1] * r)), (self.shape[0], self.shape[1]))
        self.touched: tuple[np.ndarray, np.ndarray] | None = None  # lowest and highest column that holds anything
        self.scans = 0

    def add(self, scan: Scan) -> int:
        """Take in one scan. Returns how many cells changed."""
        if self.aligner:
            scan = self.aligner.align(scan)
        origin, hits, clear = to_points(scan, self.camera)
        changed = self.tree.insert(tuple(origin), hits.astype(np.float32), clear.astype(np.float32))
        cells = changed[:, :3] - self.first
        inside = np.all((cells >= 0) & (cells < self.shape), axis=1)
        x, y, z = cells[inside].T
        if x.size:
            low, high = cells[inside, :2].min(axis=0), cells[inside, :2].max(axis=0)
            if self.touched:
                low, high = np.minimum(low, self.touched[0]), np.maximum(high, self.touched[1])
            self.touched = (low, high)
        self.state[x, y, z] = np.where(changed[inside, 3] == 1, SOLID, FREE)
        self.scans += 1
        return int(inside.sum())

    @property
    def correction(self) -> Correction:
        """From the drone's own frame to the map."""
        return self.aligner.correction if self.aligner else Correction()

    def refresh(self) -> bool:
        """Redraw the floor plans. Returns True if they changed."""
        r, z0 = self.config.resolution, int(self.first[2])
        if not self.touched:
            return False
        low, high = self.touched
        window = (slice(low[0], high[0] + 1), slice(low[1], high[1] + 1))
        part = self.state[window]
        plans = []
        for floor in find_floors(part, r, z0, self.config.storeys):
            cells = np.zeros(self.shape[:2], dtype=np.uint8)
            cells[window] = draw_storey(part, floor, r, self.config.storeys)
            plans.append(((floor + 0.5 + z0) * r + self.config.storeys.takeoff_m, cells))  # above the ground
        return self.layout.update(plans)
