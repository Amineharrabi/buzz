"""Lays a depth picture from the operator's chest over the surfaces that the drone has mapped.

The same idea as in station/mapping/aligner.py: the points should lie on known surfaces, and where the surroundings say
nothing, as along a bare corridor, what was known before stays. But the operator can be metres off after a while without
ranges, and can walk where the drone has never been. So this looks around for other places that fit, and says nothing
unless most of the walls in the picture are on the map, at one place clearly better than at any other. A room that nobody has
mapped fits no picture, but does not contradict one either: if the operator is thought to be in one, the mapped room next door
proves nothing, however well it fits.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import median_filter
from scipy.spatial import cKDTree

from station.mapping.aligner import Surfaces
from station.mapping.aligner import _yaw_matrix as yaw_matrix
from station.mapping.mapper import FREE, SOLID
from station.mapping.scan import CLEAR, SILENT
from station.person.frame import KNOWN, TURN
from station.person.space import SeenSpace

SIGHT_M = 5.1  # as far as the picture reaches
AROUND = 5     # pixels on a side. A false echo is alone among these
APART_STEPS, APART_SHARE = 4, 0.12  # a pixel this far from the middle one around it is a false echo: at least so many steps of the depth, and this share of it


@dataclass(frozen=True)
class PictureConfig:
    reach_m: float = 0.35            # how far a point may be from its surface at first
    reach_end_m: float = 0.12        # and in the last rounds
    rounds: int = 7
    same_way: float = 0.8            # cosine between normals. Keeps the two faces of a wall apart
    point_sigma_m: float = 0.03
    points_per_fact: float = 20.0    # neighbouring points err together, so this many count as one
    points_most: int = 900           # more than this only cost time
    least_walls: int = 200           # points on walls. The floor looks the same everywhere
    least_facing: int = 60           # walls that face one way count only if so many points say so. A door frame is not enough
    fits_from: float = 0.7           # of the wall points in the picture must lie on known walls
    clear_by: float = 0.15           # any other place has to fit worse by this share of the points
    same_share: float = 0.05         # and so much less is as good
    air_reach_m: float = 0.2         # a wall in the picture cannot be here if there is only air on the map, so far in front of it and behind it
    denied_most: float = 0.03        # the right place has hardly any such wall. Of 1100 pictures on recorded flights 5% had more, and both wrong ones
    denied_from: float = 0.3         # any other place is out of the question if so many of the walls cannot be there, or not be seen from there (guess)
    sight_step_m: float = 0.15       # a known wall in front of the one in the picture would hide it. Look for one this often along the line of sight,
    sight_clear_m: float = 0.3       # but not this close to either end
    says_nothing: float = 9.0        # squared sigmas. Two places that differ by less, as far as the picture can tell, are the same answer
    nearer_sigmas: float = 1.0       # any place that is so much more likely than the best fit has to be out of the question
    other_m: float = 0.4             # what counts as another place
    other_turn: float = math.radians(10)
    sigmas: float = 3.0              # look around as far as the uncertainty reaches,
    search_m: float = 2.5            # but no further than this
    search_step_m: float = 0.4
    search_points: int = 80
    search_tries: int = 4            # so many of the best places are looked at closely
    floor_reach_m: float = 0.8       # storeys are metres apart, so a known floor this close in height is the same floor
    floor_far_m: float = 8.0         # a storey has one floor: what the drone has seen of it so far around says how high the operator stands, in any room
    least_floor: int = 60            # points in the picture. And so many known pieces of 20 cm
    map_sigma_m: float = 0.05        # the drone's map is off by about this much from place to place (walls are within 15 cm, see D41)
    map_sigma_turn: float = math.radians(0.5)
    map_same_m: float = 2.0          # and by the same amount for so far around


@dataclass(frozen=True)
class Fit:
    state: np.ndarray    # place of the anchor on the map, and turn
    facts: np.ndarray    # information from the picture alone, as an inverse covariance. Zero where it says nothing
    pull: np.ndarray     # information times the way still to go from that state
    share: float         # of the wall points that lie on known walls


def without_echoes(depth: np.ndarray) -> np.ndarray:
    """A depth picture without the false echoes from dust in the air. The drone leaves them out before it sends a picture, but the camera on the
    chest sends all it gets. In thick dust hardly any piece of wall is without one, so not one of these pictures was of any use before."""
    middle = median_filter(np.where(depth == SILENT, CLEAR, depth), size=AROUND).astype(float)
    alone = np.abs(depth - middle) > np.maximum(APART_STEPS, APART_SHARE * middle)
    return np.where(alone & (depth != CLEAR), SILENT, depth).astype(depth.dtype)


class _Overlay:
    """One picture and the part of the map around it."""

    def __init__(self, points: np.ndarray, normals: np.ndarray, anchor: np.ndarray, places: np.ndarray, facing: np.ndarray, config: PictureConfig) -> None:
        self.config = config
        chosen = np.unique(np.linspace(0, len(points) - 1, min(config.points_most, len(points))).astype(int))
        self.anchor, self.arm, self.looks = anchor, points[chosen] - anchor, normals[chosen]
        self.per_fact = max(config.points_per_fact * len(chosen) / len(points), 1.0)
        self.scale = len(chosen) / len(points)
        self.upright = np.abs(self.looks[:, 2]) < 0.3
        self.places, self.facing, self.tree = places, facing, cKDTree(places)

    def match(self, arm: np.ndarray, looks: np.ndarray, reach: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """For points on the map: which lie on a surface that faces the same way, its normal, and how far they are off."""
        _, near = self.tree.query(arm, k=3, distance_upper_bound=self.config.reach_m)
        known = near < len(self.places)
        near = np.where(known, near, 0)
        off = np.einsum("nkj,nkj->nk", self.facing[near], arm[:, None] - self.places[near])
        fits = known & (np.einsum("nkj,nj->nk", self.facing[near], looks) > self.config.same_way) & (np.abs(off) < reach)
        best, rows = fits.argmax(axis=1), np.arange(len(arm))  # the nearest one that fits
        return fits.any(axis=1), self.facing[near[rows, best]], off[rows, best]

    def rough_shares(self, states: np.ndarray) -> np.ndarray:
        """Share of the wall points on known walls, for many states at once, from a few points."""
        arm, looks = self._few_walls(states)
        fits, _, _ = self.match(arm.reshape(-1, 3), looks.reshape(-1, 3), 0.7 * self.config.search_step_m)
        return fits.reshape(len(states), -1).mean(axis=1)

    def _few_walls(self, states: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """A few wall points on the map and their normals, for every one of these states."""
        walls = np.flatnonzero(self.upright)
        few = walls[np.linspace(0, len(walls) - 1, min(self.config.search_points, len(walls))).astype(int)]
        cos, sin = np.cos(states[:, TURN, None]), np.sin(states[:, TURN, None])
        (x, y, z), (u, v, w) = self.arm[few].T, self.looks[few].T
        arm = np.stack([cos * x - sin * y, sin * x + cos * y, np.broadcast_to(z, (len(states), len(few)))], axis=-1) + states[:, None, :3]
        looks = np.stack([cos * u - sin * v, sin * u + cos * v, np.broadcast_to(w, (len(states), len(few)))], axis=-1)
        return arm, looks

    def denied(self, states: np.ndarray, space: SeenSpace) -> np.ndarray:
        """Share of the walls in the picture that stand where the drone has seen nothing but air, for many states at once."""
        return np.asarray(self._in_the_air(*self._few_walls(states), space).mean(axis=1))

    def out_of_the_question(self, states: np.ndarray, space: SeenSpace, eye: np.ndarray) -> np.ndarray:
        """For many states at once, whether the map speaks against them. eye: of the camera, in the operator's own frame."""
        c, (arm, looks) = self.config, self._few_walls(states)
        cos, sin = np.cos(states[:, TURN]), np.sin(states[:, TURN])
        x, y, z = eye - self.anchor
        start = (states[:, :3] + np.column_stack([cos * x - sin * y, sin * x + cos * y, np.full_like(cos, z)]))[:, None]
        way = arm - start
        far = np.linalg.norm(way, axis=2)
        along = np.arange(c.sight_clear_m, SIGHT_M, c.sight_step_m)
        on_line = space.at(start[..., None, :] + way[..., None, :] * (along / np.maximum(far, 1e-6)[..., None])[..., None])
        hidden = np.any((on_line == SOLID) & (along < far[..., None] - c.sight_clear_m), axis=2)
        return np.asarray((self._in_the_air(arm, looks, space) | hidden).mean(axis=1) >= c.denied_from)

    def _in_the_air(self, arm: np.ndarray, looks: np.ndarray, space: SeenSpace) -> np.ndarray:
        """Look at every wall from a little in front of it to a little behind."""
        reach = self.config.air_reach_m
        off = np.arange(-reach, reach + 1e-6, space.cell_m)
        return np.asarray(np.all(space.at(arm[..., None, :] + off[:, None] * looks[..., None, :]) == FREE, axis=-1))

    def floor_above(self, state: np.ndarray) -> float:
        """How far the floor in the picture lies above the known floor there. 0 if there is no clear answer."""
        flat, known = self.looks[:, 2] > 0.95, self.places[self.facing[:, 2] > 0.95]
        if np.count_nonzero(flat) < 30:
            return 0.0
        height = float(np.median(self.arm[flat, 2])) + state[2]
        close = known[(np.hypot(known[:, 0] - state[0], known[:, 1] - state[1]) < 3.0) & (np.abs(known[:, 2] - height) < self.config.floor_reach_m), 2]
        return height - float(np.median(close)) if len(close) >= 20 else 0.0

    def fit(self, start: np.ndarray, before: np.ndarray, trust: np.ndarray) -> Fit:
        """Least squares between what was known before (state and inverse covariance) and the known surfaces, with a shrinking reach."""
        c, state = self.config, start.copy()
        facts, pull, share = np.zeros((KNOWN, KNOWN)), np.zeros(KNOWN), 0.0
        for round_ in range(c.rounds):
            turn = yaw_matrix(state[TURN])
            arm, looks = self.arm @ turn.T, self.looks @ turn.T
            some, normal, miss = self.match(arm + state[:3], looks, max(c.reach_end_m, c.reach_m * 0.8**round_))
            share = float(np.count_nonzero(some & self.upright) / np.count_nonzero(self.upright))
            normal, miss, arm = normal[some], miss[some], arm[some]
            weight = 1 / (1 + (miss / c.point_sigma_m) ** 2) / c.point_sigma_m**2 / self.per_fact
            keep, normal = self._enough_say_so(normal)
            weight = weight * keep
            slope = np.column_stack([normal, normal[:, 1] * arm[:, 0] - normal[:, 0] * arm[:, 1]])
            facts, down = (slope * weight[:, None]).T @ slope, slope.T @ (weight * miss)
            state = state - np.linalg.solve(trust + facts, down + trust @ (state - before))
        # The last step was from the state before it. Seen from the new one, what is left to go is only what the earlier knowledge holds back.
        return Fit(state, facts, trust @ (state - before), share)

    def _enough_say_so(self, normal: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """0 for walls that face a way that hardly any other point confirms, and the normals without that way. Otherwise the noise of all the
        others adds up: a bare corridor would seem to tell how far along it the operator is."""
        level, out = normal[:, :2], normal.copy()
        counts, ways = np.linalg.eigh(level.T @ level)
        keep = np.ones(len(normal))
        for count, way in zip(counts, ways.T):
            if count < self.config.least_facing * self.scale:
                keep[np.abs(level @ way) > 0.3] = 0.0
                out[:, :2] -= np.outer(level @ way, way)
        return keep, out


def lay_over(points: np.ndarray, normals: np.ndarray, eye: np.ndarray, anchor: np.ndarray, state: np.ndarray, spread: np.ndarray, surfaces: Surfaces,
             config: PictureConfig | None = None, space: SeenSpace | None = None) -> Fit | None:
    """Points and normals in the operator's own frame, seen from eye, against the map. state and spread are what is known so far: where the anchor,
    a place in that frame, lies on the map, and the turn. space: where the drone has looked at all. None if the picture fits nowhere, or in
    several places, or if it may well show the place where the operator is thought to be, which is not mapped."""
    c = config or PictureConfig()
    if len(points) == 0 or np.count_nonzero(np.abs(normals[:, 2]) < 0.3) < c.least_walls:
        return None
    far, starts = _around(state, spread, c)
    places, facing = surfaces.near(state[:3], SIGHT_M + 1.0 + far)
    if np.count_nonzero(np.abs(facing[:, 2]) < 0.3) < 10:
        return None
    overlay = _Overlay(points, normals, anchor, places, facing, c)
    starts[:, 2] -= overlay.floor_above(state)
    trust = np.linalg.inv(spread)
    found = [overlay.fit(start, state, trust) for start in _best_apart(starts, overlay, c)]
    best = max(found, key=lambda f: f.share)
    others = _other_places(np.array([f.state for f in found]), best, c)
    if best.share < c.fits_from or any(f.share > best.share - c.clear_by for f, other in zip(found, others) if other):
        return None
    # Along a bare corridor every place fits as well. Then the most likely one of them stands for all.
    best = min((f for f, other in zip(found, others) if not other and f.share > best.share - c.same_share), key=lambda f: float((f.state - state) @ trust @ (f.state - state)))
    if space and (overlay.denied(best.state[None], space)[0] > c.denied_most or _nearer_place(best, state, spread, starts, overlay, space, eye)):
        return None
    return best


def height_off(points: np.ndarray, normals: np.ndarray, anchor: np.ndarray, state: np.ndarray, surfaces: Surfaces, config: PictureConfig | None = None) -> float | None:
    """How much too high the operator is thought to be, going by the floor in the picture and the one that the drone knows on this storey. That works
    in rooms that nobody has mapped, too. None if there is no clear answer."""
    c, flat = config or PictureConfig(), normals[:, 2] > 0.95
    if np.count_nonzero(flat) < c.least_floor:
        return None
    height = float(np.median(points[flat, 2])) - anchor[2] + state[2]
    places, facing = surfaces.near(state[:3], c.floor_far_m)
    known = places[(facing[:, 2] > 0.95) & (np.abs(places[:, 2] - height) < c.floor_reach_m), 2]
    return height - float(np.median(known)) if len(known) >= c.least_floor else None


def _other_places(states: np.ndarray, best: Fit, c: PictureConfig) -> np.ndarray:
    """Which of these states are somewhere else than the best fit, in a way that the picture can tell."""
    off = states - best.state
    apart = (np.hypot(off[:, 0], off[:, 1]) >= c.other_m) | (np.abs(off[:, TURN]) >= c.other_turn)
    return np.asarray(apart & (np.einsum("ni,ij,nj->n", off, best.facts, off) > c.says_nothing))


def _nearer_place(best: Fit, state: np.ndarray, spread: np.ndarray, starts: np.ndarray, overlay: _Overlay, space: SeenSpace, eye: np.ndarray) -> bool:
    """Whether the operator may just as well be closer to where they were thought to be, at a place that nobody has mapped yet. In a building with
    many equal rooms, one that fits further away proves nothing then."""
    c, facts = overlay.config, np.linalg.inv(spread[:2, :2])
    far, away = (np.sqrt(np.einsum("...i,ij,...j->...", d, facts, d)) for d in ((best.state - state)[:2], (starts - state)[:, :2]))
    nearer = starts[(away < far - c.nearer_sigmas) & _other_places(starts, best, c)]
    return len(nearer) > 0 and not bool(np.all(overlay.out_of_the_question(nearer, space, eye)))


def _around(state: np.ndarray, spread: np.ndarray, c: PictureConfig) -> tuple[float, np.ndarray]:
    """States to try, the known one first: a grid over the places where the operator may be."""
    sizes, ways = np.linalg.eigh(spread[:2, :2])
    reach = np.minimum(c.sigmas * np.sqrt(np.maximum(sizes, 0.0)), c.search_m)
    counts = np.floor(reach / c.search_step_m).astype(int)
    a, b = (np.arange(-n, n + 1) * c.search_step_m for n in counts)
    a, b = (v.ravel() for v in np.meshgrid(a, b, indexing="ij"))
    inside = (a / np.maximum(reach[0], c.search_step_m)) ** 2 + (b / np.maximum(reach[1], c.search_step_m)) ** 2 <= 1.0 + 1e-9
    level = np.outer(a[inside], ways[:, 0]) + np.outer(b[inside], ways[:, 1])
    turn = 2 * math.sqrt(spread[TURN, TURN])
    turns = (0.0, -turn, turn) if turn > math.radians(6) else (0.0,)
    tries = np.tile(state, (len(level) * len(turns), 1))
    tries[:, :2] += np.tile(level, (len(turns), 1))
    tries[:, TURN] += np.repeat(turns, len(level))
    order = np.argsort(np.abs(tries - state) @ np.array([1.0, 1.0, 0.0, 1.0]), kind="stable")
    return float(reach.max()), tries[order]


def _best_apart(starts: np.ndarray, overlay: _Overlay, c: PictureConfig) -> list[np.ndarray]:
    """The known state, and those of the others that fit best and are not close to each other."""
    chosen = [starts[0]]
    if len(starts) == 1:
        return chosen
    for k in np.argsort(-overlay.rough_shares(starts), kind="stable"):
        if len(chosen) > c.search_tries:
            break
        if all(_elsewhere(starts[k], other, c) for other in chosen):
            chosen.append(starts[k])
    return chosen


def _elsewhere(a: np.ndarray, b: np.ndarray, c: PictureConfig) -> bool:
    return math.hypot(a[0] - b[0], a[1] - b[1]) >= c.other_m or abs(a[TURN] - b[TURN]) >= c.other_turn
