"""The floor plans the rest of the system works with: one grid per storey, with a version, so only changes need sending."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
from pathlib import Path
from typing import Any

import numpy as np

SCHEMA_VERSION = 1
SAME_STOREY_M = 1.0  # a floor this close to an earlier one is the same storey


class Cell(IntEnum):
    UNKNOWN = 0
    FREE = 1
    WALL = 2       # solid over most of the height the drone flies at
    OBSTACLE = 3   # something in the way, but one can pass above or below it
    HOLE = 4       # free, and the floor is missing


@dataclass
class Storey:
    """One floor of the building. cells[ix, iy] covers origin + (ix, iy) * resolution and the next resolution metres."""

    number: int                 # stays the same for good, even if storeys are found below it later
    floor_z: float  # above the ground outside, wherever the drone took off
    cells: np.ndarray           # uint8, values of Cell
    changed_in: np.ndarray      # uint32, layout version in which each cell last changed


@dataclass
class Layout:
    """Floor plans in the drone's own frame: metres, z = 0 at the takeoff point, x along the nose at takeoff."""

    resolution: float
    origin: tuple[float, float]  # corner of cell (0, 0)
    shape: tuple[int, int]
    version: int = 0
    storeys: list[Storey] = field(default_factory=list)
    next_number: int = 0

    def update(self, floors: list[tuple[float, np.ndarray]]) -> bool:
        """Take over new floor plans, sorted by height. Returns True if anything is different, which makes a new version."""
        version = self.version + 1
        changed = len(floors) != len(self.storeys)
        storeys: list[Storey] = []
        for floor_z, cells in floors:
            taken = {s.number for s in storeys}
            old = min((s for s in self.storeys if s.number not in taken), key=lambda s: abs(s.floor_z - floor_z), default=None)
            if old is None or abs(old.floor_z - floor_z) > SAME_STOREY_M:
                number, self.next_number = self.next_number, self.next_number + 1
                changed_in = np.where(cells != Cell.UNKNOWN, version, 0).astype(np.uint32)
            else:
                number = old.number
                changed_in = np.where(cells != old.cells, version, old.changed_in).astype(np.uint32)
            changed |= bool(np.any(changed_in == version))
            storeys.append(Storey(number, round(floor_z, 2), cells, changed_in))
        self.storeys = storeys
        if changed:
            self.version = version
        return changed

    def changes_since(self, version: int) -> dict[str, Any]:
        """What a receiver that has this version still needs, ready for JSON. Version 0 gives everything."""
        storeys = []
        for storey in self.storeys:
            index = np.flatnonzero(storey.changed_in.ravel() > version)
            storeys.append({"number": storey.number, "floor_z": storey.floor_z, "runs": _runs(index, storey.cells.ravel()[index])})
        return {"schema": SCHEMA_VERSION, "version": self.version, "since": version, "resolution": self.resolution,
                "origin": list(self.origin), "shape": list(self.shape), "storeys": storeys}


def _runs(index: np.ndarray, values: np.ndarray) -> list[list[int]]:
    """Neighbouring cells with the same value as [first index, count, value]."""
    if not index.size:
        return []
    starts = np.flatnonzero(np.r_[True, (np.diff(index) != 1) | (np.diff(values.astype(int)) != 0)])
    counts = np.diff(np.r_[starts, index.size])
    return [[int(index[s]), int(n), int(values[s])] for s, n in zip(starts, counts, strict=True)]


def apply_changes(cells: dict[int, np.ndarray], message: dict[str, Any]) -> dict[int, np.ndarray]:
    """The receiving side of changes_since, by storey number. The phone does the same in TypeScript."""
    size = message["shape"][0] * message["shape"][1]
    out = {}
    for storey in message["storeys"]:
        old = cells.get(storey["number"])
        flat = np.zeros(size, dtype=np.uint8) if old is None else old.ravel().copy()
        for first, count, value in storey["runs"]:
            flat[first:first + count] = value
        out[storey["number"]] = flat.reshape(message["shape"])
    return out


def save_layout(layout: Layout, path: Path) -> None:
    """All floor plans in one file, replaced in one go so that a reader never sees half of it."""
    part = path.with_suffix(".part.npz")
    np.savez_compressed(part, resolution=layout.resolution, origin=layout.origin, version=layout.version,
                        numbers=[s.number for s in layout.storeys], floors=[s.floor_z for s in layout.storeys],
                        cells=np.array([s.cells for s in layout.storeys], dtype=np.uint8).reshape(-1, *layout.shape))
    part.replace(path)


def load_layout(path: Path) -> Layout:
    with np.load(path) as saved:
        cells = saved["cells"]
        layout = Layout(float(saved["resolution"]), (float(saved["origin"][0]), float(saved["origin"][1])), cells.shape[1:], int(saved["version"]))
        layout.storeys = [Storey(int(n), float(z), c, np.full(c.shape, layout.version, dtype=np.uint32))
                          for n, z, c in zip(saved["numbers"], saved["floors"], cells, strict=True)]
        layout.next_number = max((s.number for s in layout.storeys), default=-1) + 1
    return layout
