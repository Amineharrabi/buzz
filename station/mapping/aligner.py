"""Takes the drone's drift out of the map, by fitting every scan to the surfaces mapped before it.

The drone's own frame drifts by about 1% of the distance flown. Drift is a turn and a shift that grow slowly, so the
station keeps one correction (shift x, y, z and heading) with its uncertainty. A scan is a measurement of it: its
points should lie on the surfaces already known. Where the surroundings say nothing, such as the direction along a bare
corridor, the uncertainty of the correction keeps the drone's own estimate.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial import cKDTree

from station.mapping.scan import Camera, Scan, surface


SQRT_HALF = math.sqrt(0.5)  # the level drift goes both ways


@dataclass(frozen=True)
class AlignerConfig:
    cell_m: float = 0.2              # one surface element per cell and direction
    size: tuple[float, float, float] = (44.0, 44.0, 14.0)
    below_start: float = 2.0
    settled: int = 40                # points after which an element no longer moves
    reach_m: float = 0.35            # how far a point may be from its element at first
    reach_end_m: float = 0.15        # and in the last rounds
    rounds: int = 6
    same_way: float = 0.8            # cosine between normals. Keeps the two faces of a wall apart
    point_sigma_m: float = 0.03
    points_per_fact: float = 20.0    # neighbouring points err together, so this many count as one
    least_matches: int = 80
    floor_reach_m: float = 0.6       # storeys are metres apart, so a known floor this close in height is the same floor
    shift_sigma: tuple[float, float] = (0.004, 0.015)      # drift per scan, and per metre flown
    height_part: float = 0.33        # height drifts this much of what the level position does
    turn_sigma: tuple[float, float] = (0.0008, 0.0025)     # the same for the heading, in radians
    lost_below: float = 0.6          # if fewer of the points next to known walls lie on them, the position may have jumped
    jump_m: float = 0.3              # then look this far around for a better fit,
    jump_better: float = 0.2         # and believe it if so many more of the points fit
    hint_s: float = 3.0              # the drone corrects itself on its own map. Compare how far both think it moved in this time.
    hint_m: float = 0.12             # If they disagree by more, try the drone's answer too,
    hint_better: float = 0.2         # and believe it if so many more of the points fit
    right_angles: bool = True        # use that most walls of most buildings stand at right angles to each other


class WallDirections:
    """The direction of the walls, modulo a quarter turn, as a compass that does not drift.

    It is learnt at the start of the flight, when there is no drift yet. It stays silent in a building whose walls do
    not agree on one direction, and for scans that mostly show something else.
    """

    LEARN_FROM = 4000   # wall points
    LEARN_SCANS = 12    # from at least this many places
    AGREEMENT = 0.4     # 1 if all walls are at right angles, 0 if they face everywhere
    NEAR = math.radians(4)    # surfaces turned further away are not walls, but open doors or rubble
    NOISE = math.radians(12)  # of the direction of one point, counting that neighbours share their errors
    FLOOR = math.radians(0.4)

    def __init__(self) -> None:
        self.first: list[np.ndarray] = []
        self.direction: float | None = None
        self.learning = True

    def learn(self, normals: np.ndarray) -> None:
        """Normals on the map, from scans that are still free of drift."""
        if not self.learning:
            return
        self.first.append(self._walls(normals))
        angles = np.concatenate(self.first)
        if len(self.first) < self.LEARN_SCANS or len(angles) < self.LEARN_FROM:
            return
        self.learning = False
        self.first.clear()
        if abs(np.exp(4j * angles).mean()) >= self.AGREEMENT:
            count, _ = np.histogram(angles % (math.pi / 2), bins=90, range=(0, math.pi / 2))
            peak = sum(np.roll(count, k) for k in range(-3, 4)).argmax()
            rough = math.radians(float(peak) + 0.5)
            self.direction = rough + float(self._main_group(self._turned(angles, rough), self.NEAR).mean())

    def off(self, normals: np.ndarray, spread: float) -> tuple[float, float] | None:
        """How far normals that should be on the map are turned from the walls' direction, and the uncertainty of that.

        spread is the uncertainty of the heading so far. Without it, any slanted surface could pass for a wall.
        """
        if self.direction is None:
            return None
        turned = self._turned(self._walls(normals), self.direction)
        near = self._main_group(turned, self.NEAR + 3 * spread)
        if len(near) < 60 or len(near) < 0.5 * len(turned):
            return None
        return float(near.mean()), math.hypot(self.NOISE / math.sqrt(len(near)), self.FLOOR)

    @staticmethod
    def _walls(normals: np.ndarray) -> np.ndarray:
        upright = normals[np.abs(normals[:, 2]) < 0.3]
        return np.arctan2(upright[:, 1], upright[:, 0])

    @staticmethod
    def _turned(angles: np.ndarray, direction: float) -> np.ndarray:
        """Angles to the nearest of the four directions at right angles."""
        return (angles - direction + math.pi / 4) % (math.pi / 2) - math.pi / 4

    @staticmethod
    def _main_group(turned: np.ndarray, reach: float) -> np.ndarray:
        """What lies around zero, or a little beside it if that is where most of it is."""
        near = turned[np.abs(turned) < reach]
        for _ in range(2):
            near = turned[np.abs(turned - (np.median(near) if len(near) else 0.0)) < reach]
        return near


def _yaw_matrix(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class Correction:
    """From the drone's own frame to the map: turn around the z axis, then shift."""

    yaw: float = 0.0
    shift: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def point(self, p: tuple[float, float, float]) -> np.ndarray:
        return _yaw_matrix(self.yaw) @ np.array(p) + np.array(self.shift)

    def back(self, p: tuple[float, float, float]) -> np.ndarray:
        """From the map to the drone's own frame, for goals."""
        return _yaw_matrix(-self.yaw) @ (np.array(p) - np.array(self.shift))

    def scan(self, scan: Scan) -> Scan:
        c, s = math.cos(self.yaw / 2), math.sin(self.yaw / 2)
        w, x, y, z = scan.attitude
        return replace(scan, position=tuple(self.point(scan.position)), attitude=(c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w))


class Surfaces:
    """Small flat pieces of everything seen so far. Each keeps the place where it was seen first, when drift was smallest."""

    def __init__(self, config: AlignerConfig) -> None:
        self.config = config
        self.shape = tuple(int(round(s / config.cell_m)) for s in config.size)
        self.first = np.array([-config.size[0] / 2, -config.size[1] / 2, -config.below_start])
        self.lookup = np.zeros((*self.shape, 6), dtype=np.int32)  # number of the element + 1. Pages stay unused until needed
        self.count = np.zeros(1024, dtype=np.int32)
        self.sums = np.zeros((1024, 6))  # of positions and normals
        self.used = 0

    def add(self, points: np.ndarray, normals: np.ndarray) -> None:
        cells = np.floor((points - self.first) / self.config.cell_m).astype(int)
        inside = np.all((cells >= 0) & (cells < self.shape), axis=1)
        cells, points, normals = cells[inside], points[inside], normals[inside]
        axis = np.abs(normals).argmax(axis=1)
        face = 2 * axis + (normals[np.arange(len(axis)), axis] < 0)
        flat = np.ravel_multi_index((*cells.T, face), self.lookup.shape)
        keys, which = np.unique(flat, return_inverse=True)
        numbers = self.lookup.ravel()[keys]
        new = np.flatnonzero(numbers == 0)
        while self.used + len(new) > len(self.count):
            self.count = np.concatenate([self.count, np.zeros_like(self.count)])
            self.sums = np.concatenate([self.sums, np.zeros_like(self.sums)])
        numbers[new] = np.arange(self.used, self.used + len(new)) + 1
        self.lookup.ravel()[keys[new]] = numbers[new]
        self.used += len(new)
        element = numbers[which.ravel()] - 1
        growing = self.count[element] < self.config.settled
        np.add.at(self.sums, element[growing], np.hstack([points, normals])[growing])
        np.add.at(self.count, element[growing], 1)

    def near(self, centre: np.ndarray, radius: float) -> tuple[np.ndarray, np.ndarray]:
        """Positions and normals of elements that were seen often enough to be trusted, the oldest first."""
        count, sums = self.count[:self.used], self.sums[:self.used]
        chosen = np.flatnonzero(count >= 3)
        places = sums[chosen, :3] / count[chosen, None]
        close = np.all(np.abs(places - centre) <= radius, axis=1)
        normals = sums[chosen[close], 3:]
        return places[close], normals / np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-9)


class Aligner:
    def __init__(self, camera: Camera, config: AlignerConfig | None = None) -> None:
        self.config, self.camera = config or AlignerConfig(), camera
        self.surfaces, self.walls = Surfaces(self.config), WallDirections()
        self.correction = Correction()
        self.spread = np.diag([1e-4, 1e-4, 1e-4, 1e-5]) * 0.01  # covariance of shift at the drone, and heading
        self.last: np.ndarray | None = None
        self.matched = 0.0  # share of the last scan's points that lie on known surfaces
        self.agreed = 1.0   # the same, but only of the points close to a wall that faces the same way. New rooms do not
        # lower it, and floors do not hide a jump sideways
        self.lately: deque[tuple[float, np.ndarray, np.ndarray]] = deque()  # time, and the place on this map and on the drone's

    def align(self, scan: Scan) -> Scan:
        """The scan with its pose corrected. Also remembers its surfaces."""
        points, normals = surface(scan, self.camera)
        at = np.array(scan.position)
        self._drift_since(at, scan.drift_m)
        self.correction = self._fit_with_a_hint(points, normals, at, scan)
        turn = _yaw_matrix(self.correction.yaw)
        self.surfaces.add(points @ turn.T + self.correction.shift, normals @ turn.T)
        if self.config.right_angles:
            self.walls.learn(normals @ turn.T)
        self.last = at
        return self.correction.scan(scan)

    def _drift_since(self, at: np.ndarray, drift_m: float) -> None:
        """The correction gets less certain with every metre flown, and much more so where the drone had lost its vision."""
        if self.last is None:
            return
        c = self.config
        step = _yaw_matrix(self.correction.yaw) @ (at - self.last)
        far = float(np.linalg.norm(step))
        carry = np.eye(4)
        carry[0, 3], carry[1, 3] = -step[1], step[0]
        shift, turn = c.shift_sigma[0] + c.shift_sigma[1] * far, c.turn_sigma[0] + c.turn_sigma[1] * far
        self.spread = carry @ self.spread @ carry.T + np.diag([shift**2 + (part * drift_m) ** 2 for part in (SQRT_HALF, SQRT_HALF, c.height_part)] + [turn**2])

    def _height_above_known_floor(self, points: np.ndarray, normals: np.ndarray, places: np.ndarray, facing: np.ndarray) -> float:
        """How far the floor in view lies above the floor that was mapped at the same spot first. 0 if there is no clear answer.

        Height drifts most in stairwells, where little of any floor is in view. Afterwards the known floor can be too far
        off for the least squares to find it.
        """
        seen, known = points[normals[:, 2] > 0.95], places[facing[:, 2] > 0.95]
        if len(seen) < 60 or not len(known):
            return 0.0
        known = known[np.abs(known[:, 2] - np.median(seen[:, 2])) < self.config.floor_reach_m]
        corner = seen[:, :2].min(axis=0) - self.config.cell_m
        width = tuple(np.ceil((seen[:, :2].max(axis=0) - corner) / self.config.cell_m).astype(int) + 1)
        column = np.floor((known[:, :2] - corner) / self.config.cell_m).astype(int)
        inside = np.all((column >= 0) & (column < width), axis=1)
        first = np.full(width, np.nan)
        for (x, y), z in zip(column[inside][::-1], known[inside][::-1, 2]):  # backwards, so that the oldest stays
            first[x, y] = z
        spot = np.floor((seen[:, :2] - corner) / self.config.cell_m).astype(int)
        above = seen[:, 2] - first[spot[:, 0], spot[:, 1]]
        above = above[np.isfinite(above)]
        if len(above) < 60:
            return 0.0
        middle = float(np.median(above))
        agree = np.mean(np.abs(above - middle) < 0.05)
        return middle if agree > 0.6 and 0.08 < abs(middle) < self.config.floor_reach_m else 0.0

    def _fit_with_a_hint(self, points: np.ndarray, normals: np.ndarray, at: np.ndarray, scan: Scan) -> Correction:
        """The drone's position can jump further than any search around it reaches. On its own map the drone sees that many times
        a second, so its answer is worth a try when nothing here fits any more."""
        c, before, spread = self.config, self.correction, self.spread.copy()
        alone = self._fit_even_after_a_jump(points, normals, at)
        if scan.own_map is None:
            return alone
        own, here = np.array(scan.own_map), alone.point(scan.position)
        while self.lately and self.lately[0][0] < scan.time_s - c.hint_s:
            self.lately.popleft()
        best = alone
        if self.lately:
            _, was_here, was_own = self.lately[0]
            hint = was_here + own - was_own
            if np.linalg.norm(hint - here) > c.hint_m:
                best = self._better_from(hint, alone, before, spread, points, normals, at)
        self.lately.append((scan.time_s, best.point(scan.position), own))
        return best

    def _better_from(self, hint: np.ndarray, alone: Correction, before: Correction, spread: np.ndarray, points: np.ndarray, normals: np.ndarray,
                     at: np.ndarray) -> Correction:
        """The fit that starts at the hint, if clearly more points agree with it. Otherwise the one that was found alone."""
        c, found = self.config, (self.matched, self.agreed, self.spread)
        shift = hint - _yaw_matrix(before.yaw) @ at
        self.correction = Correction(before.yaw, (float(shift[0]), float(shift[1]), float(shift[2])))
        self.spread = spread + np.diag([c.hint_m**2, c.hint_m**2, (c.hint_m * c.height_part) ** 2, 0.0])
        hinted = self._fit(points, normals, at)
        self.correction = before
        if self.matched > found[0] + c.hint_better:
            return hinted
        self.matched, self.agreed, self.spread = found
        return alone

    def _fit_even_after_a_jump(self, points: np.ndarray, normals: np.ndarray, at: np.ndarray) -> Correction:
        """When vision comes back after it was lost, the drone's position can jump within a second, and the drone does not notice."""
        c, spread = self.config, self.spread.copy()
        calm = self._fit(points, normals, at)
        matched, agreed, settled = self.matched, self.agreed, self.spread
        if agreed >= c.lost_below:
            return calm
        self.spread = spread + np.diag([c.jump_m**2, c.jump_m**2, (c.jump_m * c.height_part) ** 2, 0.0])
        jumped = self._fit(points, normals, at)
        if self.agreed >= max(c.lost_below, agreed + c.jump_better) and self.matched > matched:
            return jumped
        self.matched, self.agreed, self.spread = matched, agreed, settled
        return calm

    def _fit(self, points: np.ndarray, normals: np.ndarray, at: np.ndarray) -> Correction:
        """Least squares between the drone's own estimate and the known surfaces, a few rounds with a shrinking reach."""
        c = self.config
        start = np.append(self.correction.point(tuple(at)), self.correction.yaw)  # where the drone is on the map
        places, facing = self.surfaces.near(start[:3], 6.5)
        self.matched, self.agreed = 0.0, 1.0
        if len(places) < c.least_matches or len(points) < c.least_matches:
            return self.correction
        if wrong_height := self._height_above_known_floor((points - at) @ _yaw_matrix(start[3]).T + start[:3], normals, places, facing):
            start[2] -= wrong_height
        tree, trust, aim = cKDTree(places), np.linalg.inv(self.spread), start.copy()
        if compass := self.walls.off(normals @ _yaw_matrix(start[3]).T, math.sqrt(self.spread[3, 3])):
            # One more measurement of the heading, folded into what is known before looking at the surfaces.
            pull = np.diag([0.0, 0.0, 0.0, 1 / compass[1] ** 2])
            aim = aim - np.linalg.solve(trust + pull, pull @ np.array([0.0, 0.0, 0.0, compass[0]]))
            trust = trust + pull
        state, total = aim.copy(), trust
        for round_ in range(c.rounds):
            reach = max(c.reach_end_m, c.reach_m * 0.75**round_)
            turn = _yaw_matrix(state[3])
            arm, looks = (points - at) @ turn.T, normals @ turn.T
            moved = arm + state[:3]
            _, near = tree.query(moved, k=3, distance_upper_bound=0.35)
            known = near < len(places)
            near = np.where(known, near, 0)
            off = np.einsum("nkj,nkj->nk", facing[near], moved[:, None] - places[near])
            alike = known & (np.einsum("nkj,nj->nk", facing[near], looks) > c.same_way)
            fits = alike & (np.abs(off) < reach)
            some = np.flatnonzero(fits.any(axis=1))
            walls = alike.any(axis=1) & (np.abs(looks[:, 2]) < 0.3)
            close = np.count_nonzero(walls)
            self.agreed = np.count_nonzero(walls & fits.any(axis=1)) / close if close >= c.least_matches else 1.0
            if len(some) < c.least_matches:
                return self.correction
            best = fits[some].argmax(axis=1)  # the nearest one that fits
            normal, miss = facing[near[some, best]], off[some, best]
            weight = 1 / (1 + (miss / c.point_sigma_m) ** 2) / c.point_sigma_m**2 / c.points_per_fact
            slope = np.column_stack([normal, normal[:, 1] * arm[some, 0] - normal[:, 0] * arm[some, 1]])
            total = trust + (slope * weight[:, None]).T @ slope
            state = state - np.linalg.solve(total, slope.T @ (weight * miss) + trust @ (state - aim))
        self.matched = len(some) / len(points)
        self.spread = np.linalg.inv(total)
        shift = state[:3] - _yaw_matrix(state[3]) @ at
        return Correction(float(state[3]), (float(shift[0]), float(shift[1]), float(shift[2])))
