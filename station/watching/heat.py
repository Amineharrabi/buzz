"""Turns the warm pixels of the scans into places on the map: "something warm is here", and never what or who.

The drone marks the pixels that are clearly warmer than what is around them (Scan.warm). With the depth of the same pixel that is a point on the
map. Warm points close to each other are one thing, and a thing becomes a marker once it was seen from several places.

Nothing here knows how large or how warm a thing is, and nothing is followed. While something warm moves, the map does not change. Only if it
stays for a while in another place that the drone can see, the marker is put there, so it does not leave one everywhere it goes.

Pure logic, on the station's thread. Scans without anything warm, nearly all of them, cost nothing.
"""

from __future__ import annotations

import itertools
from collections.abc import Iterator
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import label
from scipy.spatial import cKDTree

from station.mapping.aligner import Correction
from station.mapping.layout import Cell, Layout
from station.mapping.scan import CLEAR, SILENT, STEP_M, Camera, Scan, pixel_rays, rotate
from station.mapping.storeys import StoreyConfig

RUN_BYTES = 4  # row, first column, count, and the kelvin above the surroundings, which the station does not need
MOST_RUNS = 30  # as in buzz/warm_spots.hpp. More are nonsense, and must not keep the station busy
TOUCHING = np.ones((3, 3), dtype=int)  # pixels that share a corner belong together
HEIGHTS = StoreyConfig()  # what the floor plans show


@dataclass(frozen=True)
class HeatConfig:
    together_m: float = 0.6       # warm points this close to each other are one thing (assumed)
    least_views: int = 3          # a marker appears after a thing was seen from so many places (assumed)
    apart_m: float = 0.3          # that are this far apart. The drone takes a picture every 30 cm, see buzz/scan_picker.hpp
    least_pixels: int = 2         # on the thing. The depth of a lone one may be a false echo from dust (assumed)
    share: float = 1 / 3          # of a warm patch in the picture that makes its nearest part the thing (assumed). Few false echoes get through to the
    #                               station, see buzz/depth_rays.hpp, and in the thickest dust they are 30% of the pixels (DepthModel.backscatter)
    cell_m: float = 0.1           # warm places are remembered as finely as the map is
    behind_m: float = 0.4         # behind a wall only counts from here on: a thing may stand against it, and drift moves both a little (assumed)
    rays: int = 32                # as many points of a thing are checked for walls in front of them. More would say the same
    beside_m: float = 0.3         # this close to a marker something solid has to be on the map, or it was an echo from dust or has gone on (assumed)
    rest_s: float = 10.0          # heat that has left its marker is at rest after so long in one place (assumed). People stop for a moment, too
    still_m: float = 0.3          # and only if it is no further from where it was at the beginning. Something slow must not take its marker along (assumed)
    forget_s: float = 10.0        # after so long out of sight nobody knows any more where it came from (assumed)
    most: int = 200               # places remembered. A building has 2 to 5 warm things


@dataclass(frozen=True)
class HeatMarker:
    id: int
    at: tuple[float, float, float]  # on the map: the middle of what the drone saw of it


@dataclass(eq=False)
class _Place:
    """Where something warm was seen, once or many times."""

    at: np.ndarray            # on the map, the average over all looks
    first: np.ndarray         # the same from the first look only,
    last: np.ndarray          # and from the newest one
    cells: np.ndarray         # (n, 3), where its surface was
    since_s: float
    seen_s: float
    views: list[np.ndarray]   # where the drone was the last few times
    looks: int = 1
    marker: int = 0           # the number of its marker, if it has one
    belongs_to: int = 0       # the number of a marker close by, or of the one it was at a moment ago

    def look(self, at: np.ndarray, cells: np.ndarray, eye: np.ndarray, now_s: float, c: HeatConfig) -> None:
        self.looks, self.last, self.seen_s = self.looks + 1, at, now_s
        self.at = self.at + (at - self.at) / self.looks
        self.cells = np.unique(np.concatenate([self.cells, cells]), axis=0)
        if all(np.linalg.norm(eye - v) >= c.apart_m for v in self.views):
            self.views = [*self.views, eye][-c.least_views:]


class HeatFinder:
    def __init__(self, camera: Camera, config: HeatConfig | None = None, numbers: Iterator[int] | None = None) -> None:
        """numbers: where the ids of the markers come from, if others draw from the same ones."""
        self.camera, self.config = camera, config or HeatConfig()
        self.numbers = numbers or itertools.count(1)
        self.places: list[_Place] = []

    def take(self, scan: Scan, correction: Correction, layout: Layout) -> None:
        """Every scan, in the order they were taken, with the correction that the map has found for it."""
        self._forget(scan.time_s)
        if scan.warm:
            scan = correction.scan(scan)
            eye = np.array(scan.position) + rotate(scan.attitude, np.array([self.camera.mount]))[0]
            for points in self._things(scan, eye):
                some = points[::max(1, len(points) // self.config.rays)]
                if np.mean(hidden(layout, eye, some, self.config.behind_m)) <= 0.5:  # else it is a reflection
                    self._see(points, eye, scan.time_s)
        for place in list(self.places):  # also without news of them, because the floor plans are drawn a little later than the scans come
            if not place.marker and scan.time_s - place.seen_s <= self.config.forget_s:
                self._settle(place, layout)

    def markers(self) -> list[HeatMarker]:
        """The oldest first."""
        return [HeatMarker(p.marker, (float(p.at[0]), float(p.at[1]), float(p.at[2]))) for p in sorted(self.places, key=lambda p: p.marker) if p.marker]

    def _things(self, scan: Scan, eye: np.ndarray) -> Iterator[np.ndarray]:
        """The points on the map of each warm patch in the picture. Without a depth it is a direction, not a place."""
        c = self.config
        patches, count = label(warm_pixels(scan.warm, self.camera), structure=TOUCHING)
        known = (scan.depth != SILENT) & (scan.depth != CLEAR)
        rays = pixel_rays(self.camera).reshape(self.camera.height, self.camera.width, 3)
        for patch in range(1, count + 1):
            warm = patches == patch
            pixels = known & warm
            depth = scan.depth[pixels] * STEP_M
            # A share of all its pixels, also of those without a depth: if most have none, the others are only the edges of a hole that it is seen through.
            thing = _nearest_part(depth, c.together_m, max(c.least_pixels, c.share * np.count_nonzero(warm)))
            if thing.any():
                yield eye + rotate(scan.attitude, rays[pixels][thing] * depth[thing, None])

    def _see(self, points: np.ndarray, eye: np.ndarray, now_s: float) -> None:
        c, at = self.config, points.mean(axis=0)
        cells = np.unique(np.floor(points / c.cell_m).astype(int), axis=0)
        near = self._close_to(cells)
        if len(joined := sorted({p.marker for p in near if p.marker})) > 1:
            self._join(joined)
            near = self._close_to(cells)
        here = [p for p in near if np.linalg.norm(p.at - at) <= c.together_m]
        if here:
            min(here, key=lambda p: (p.marker == 0, float(np.linalg.norm(p.at - at)))).look(at, cells, eye, now_s, c)
        else:
            self._remember(_Place(at, at, at, cells, now_s, now_s, [eye], belongs_to=self._origin(near)))

    def _remember(self, place: _Place) -> None:
        if len(self.places) >= self.config.most:
            others = [p for p in self.places if not p.marker]
            if not others:
                return  # there are markers all over the map already
            self.places.remove(min(others, key=lambda p: p.seen_s))
        self.places.append(place)

    def _close_to(self, cells: np.ndarray) -> list[_Place]:
        """Places with a point close to one of these."""
        if not self.places:
            return []
        known = np.concatenate([p.cells for p in self.places])
        away, _ = cKDTree(cells).query(known, distance_upper_bound=self.config.together_m / self.config.cell_m)
        starts = np.cumsum([0] + [len(p.cells) for p in self.places[:-1]])
        return [p for p, least in zip(self.places, np.minimum.reduceat(away, starts), strict=True) if np.isfinite(least)]

    def _origin(self, near: list[_Place]) -> int:
        """The marker that heat in a new place belongs to: one right beside it, or the one that it has left step by step."""
        markers = [p.marker for p in near if p.marker]
        steps = [p for p in near if p.belongs_to]
        return min(markers) if markers else max(steps, key=lambda p: p.seen_s).belongs_to if steps else 0

    def _settle(self, place: _Place, layout: Layout) -> None:
        """Give it a marker, if it has earned one."""
        c = self.config
        if len(place.views) < c.least_views or in_the_air(layout, place.at, c.beside_m):
            return
        beside = [p for p in self._close_to(place.cells) if p.marker]
        owner = next((p for p in self.places if p.marker and p.marker == place.belongs_to), None) or (beside[0] if beside else None)
        if owner is None:
            place.marker = next(self.numbers)
            return
        place.belongs_to = owner.marker
        if place.seen_s - place.since_s < c.rest_s or np.linalg.norm(place.last - place.first) > c.still_m:
            return  # still moving, or only another side of the same thing
        if owner.seen_s < place.since_s:  # it is no longer there, but here
            place.marker, place.belongs_to = owner.marker, 0
            self.places.remove(owner)
        elif owner not in beside:  # it is still there, so this is something else
            place.marker, place.belongs_to = next(self.numbers), 0

    def _join(self, markers: list[int]) -> None:
        """What looked like several things has turned out to be one. It keeps the oldest number."""
        same = sorted((p for p in self.places if p.marker in markers), key=lambda p: p.marker)
        first, looks = same[0], sum(p.looks for p in same)
        first.at = sum((p.at * p.looks for p in same), np.zeros(3)) / looks
        first.cells = np.unique(np.concatenate([p.cells for p in same]), axis=0)
        first.looks, first.since_s, first.seen_s = looks, min(p.since_s for p in same), max(p.seen_s for p in same)
        self.places = [p for p in self.places if p is first or p not in same]
        for p in self.places:
            p.belongs_to = first.marker if p.belongs_to in markers else p.belongs_to

    def _forget(self, now_s: float) -> None:
        """Markers stay. The steps of something that has moved on do not, or they would hide what is found there later."""
        self.places = [p for p in self.places if p.marker or not p.belongs_to or now_s - p.seen_s <= self.config.forget_s]


def warm_pixels(runs: bytes, camera: Camera) -> np.ndarray:
    """Which pixels of the picture are warm. Runs that do not fit into it are left out, and everything is if the bytes cannot be runs."""
    warm = np.zeros((camera.height, camera.width), dtype=bool)
    if len(runs) % RUN_BYTES == 0:
        for row, first, count, _ in np.frombuffer(runs, dtype=np.uint8).reshape(-1, RUN_BYTES)[:MOST_RUNS].tolist():
            if row < camera.height and first + count <= camera.width:
                warm[row, first:first + count] = True
    return warm


def _nearest_part(depth: np.ndarray, reach_m: float, least: float) -> np.ndarray:
    """Picks the pixels on the thing itself: the nearest stretch of depth that holds at least so many. None if they are all over the place.

    The rim of a warm patch often shows the depth of the wall behind it, and dust gives false echoes right in front of the drone.
    """
    order = np.sort(depth)
    enough = np.searchsorted(order, order + reach_m, side="right") - np.arange(len(order)) >= least
    if not enough.any():
        return np.zeros(len(depth), dtype=bool)
    start = order[enough.argmax()]
    return (depth >= start) & (depth <= start + reach_m)


def hidden(layout: Layout, eye: np.ndarray, points: np.ndarray, spare_m: float) -> np.ndarray:
    """Which points lie behind a wall of the floor plans, seen from the eye. Such depth is that of a reflection.

    Behind means that the ray comes out of the wall again and goes on for more than spare_m. One that runs along a wall may touch it long before it
    ends there.
    """
    way = points - eye
    length = np.maximum(np.linalg.norm(way, axis=1), layout.resolution)
    step = layout.resolution / 2
    along = np.arange(0.0, float(length.max()), step)
    at = eye + way[:, None] * (along / length[:, None])[..., None]
    cells = np.floor((at[..., :2] - layout.origin) / layout.resolution).astype(int)
    known = np.all((cells >= 0) & (cells < layout.shape), axis=-1)
    kind = np.full(known.shape, Cell.UNKNOWN, dtype=np.uint8)
    storey = _storeys_at(layout, at[..., 2])
    for k, plan in enumerate(layout.storeys):
        here = known & (storey == k)
        kind[here] = plan.cells[tuple(cells[here].T)]
    beyond = np.logical_or.accumulate(kind == Cell.WALL, axis=1) & (along < length[:, None])
    out: np.ndarray = np.count_nonzero(beyond & (kind != Cell.WALL) & (kind != Cell.OBSTACLE), axis=1) * step > spare_m
    return out


def in_the_air(layout: Layout, at: np.ndarray, reach_m: float) -> bool:
    """Whether the floor plans show nothing at all around this place. They know only what is as high as a drone flies."""
    if not layout.storeys:
        return False
    plan = layout.storeys[int(_storeys_at(layout, at[2]))]
    if not HEIGHTS.band_low_m <= at[2] - plan.floor_z <= HEIGHTS.band_high_m:
        return False
    low = np.maximum(np.floor((at[:2] - reach_m - layout.origin) / layout.resolution).astype(int), 0)
    high = np.floor((at[:2] + reach_m - layout.origin) / layout.resolution).astype(int) + 1
    around = plan.cells[low[0]:high[0], low[1]:high[1]]
    return bool(around.size) and bool(np.all((around == Cell.FREE) | (around == Cell.HOLE)))


def _storeys_at(layout: Layout, z: np.ndarray) -> np.ndarray:
    """The index of the storey at each height. The storeys are sorted by it, and heights are a cell uncertain."""
    floors = np.array([s.floor_z for s in layout.storeys]) - layout.resolution
    return np.maximum(np.searchsorted(floors, z, side="right") - 1, 0)
