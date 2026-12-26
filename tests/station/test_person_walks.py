"""How exact and how honest the operator's place is, over many simulated walks through a building with a drone in it.

For a table of errors: python tests/station/test_person_walks.py --walks 60
"""

from __future__ import annotations

import argparse
import math
import time
from collections.abc import Iterator
from dataclasses import dataclass, replace

import numpy as np
import pytest

from station.mapping.mapper import FREE, SOLID
from station.person.space import SeenSpace
from station.person.tracker import OperatorTracker, PersonConfig

RATE = 20            # messages of the operator's own tracker per second
RANGE_EVERY = 0.6    # of these come with a range, so 12 per second
ROOMS, ROOM, DOOR = (4, 3), (4.5, 4.0), 1.0


@dataclass(frozen=True)
class World:
    """What goes wrong. Measured values and estimates as in station/person/frame.py, but the errors here are not Gaussian."""

    seconds: float = 300.0
    drift: float = 0.01              # of the way walked
    drift_keeps_m: float = 30.0
    turn_deg_per_min: float = 0.75
    drone_sigma_m: float = 0.12      # per direction
    drone_same_m: float = 5.0
    drone: str = "flies"             # or hovers, or none: no ranges at all
    gaps: bool = True                # in the contact, on average every 40 s and for 10 s
    walls: bool = True               # make ranges longer
    body: bool = True                # does too, if the drone is behind the operator
    mapped: bool = False             # the station has a map that shows the walls, as in every flight


class Building:
    """Rooms in a grid. Walls are lines seen from above, with doors in them."""

    def __init__(self, rng: np.random.Generator) -> None:
        nx, ny = ROOMS
        lines, self.doors = [], {}
        for i in range(nx + 1):
            for j in range(ny):
                self._wall(rng, lines, (i - 1, j), (i, j), (i * ROOM[0], j * ROOM[1]), (0.0, ROOM[1]))
        for i in range(nx):
            for j in range(ny + 1):
                self._wall(rng, lines, (i, j - 1), (i, j), (i * ROOM[0], j * ROOM[1]), (ROOM[0], 0.0))
        self.start, self.along = np.array(lines)[:, 0], np.array(lines)[:, 1]

    def _wall(self, rng: np.random.Generator, lines: list, a: tuple[int, int], b: tuple[int, int], corner: tuple[float, float], along: tuple[float, float]) -> None:
        inside = all(0 <= r[k] < ROOMS[k] for r in (a, b) for k in (0, 1))
        corner_, along_ = np.array(corner), np.array(along)
        length = float(np.linalg.norm(along_))
        if not inside:
            lines.append((corner_, along_))
            return
        first = rng.uniform(0.5, length - DOOR - 0.5) / length
        last = first + DOOR / length
        lines += [(corner_, first * along_), (corner_ + last * along_, (1 - last) * along_)]
        self.doors[a, b] = self.doors[b, a] = corner_ + (first + last) / 2 * along_

    def on_the_map(self, origin: np.ndarray, cell_m: float = 0.1) -> SeenSpace:
        """All of it, as the drone would map it from there. Outside nobody has looked."""
        width, depth = (round(n * m / cell_m) + 1 for n, m in zip(ROOMS, ROOM))
        level = np.full((width, depth), FREE, dtype=np.uint8)
        for start, along in zip(self.start, self.along):
            steps = np.linspace(0, 1, round(float(np.linalg.norm(along)) / cell_m * 2) + 1)[:, None]
            x, y = np.round((start + steps * along) / cell_m).astype(int).T
            level[x, y] = SOLID
        first = np.append(np.round(-origin / cell_m).astype(int), -20)
        return SeenSpace(np.repeat(level[:, :, None], 40, axis=2), first, cell_m)

    def walls_between(self, a: np.ndarray, b: np.ndarray) -> int:
        way, off = b[:2] - a[:2], self.start - a[:2]
        cross = way[0] * self.along[:, 1] - way[1] * self.along[:, 0]
        cross = np.where(np.abs(cross) < 1e-9, 1e-9, cross)
        t = (off[:, 0] * self.along[:, 1] - off[:, 1] * self.along[:, 0]) / cross
        s = (off[:, 0] * way[1] - off[:, 1] * way[0]) / cross
        return int(np.count_nonzero((t > 0) & (t < 1) & (s >= 0) & (s <= 1)))


def way_through(building: Building, rng: np.random.Generator, count: int, speeds: tuple[float, float], pauses: tuple[float, float], first_wait_s: float) -> np.ndarray:
    """Places of somebody who goes from room to room and stops now and then, (count, 2). Starts in the middle of the first room."""
    room, at, out = (0, 0), np.array(ROOM) / 2, []
    out += [at] * int(first_wait_s * RATE)
    while len(out) < count:
        near = [b for a, b in building.doors if a == room]
        following = near[rng.integers(len(near))]
        door = building.doors[room, following]
        inside = (np.array(following) + rng.uniform(0.2, 0.8, 2)) * ROOM
        for target in (door, inside):
            steps = max(1, int(np.linalg.norm(target - at) / rng.uniform(*speeds) * RATE))
            out += list(at + (target - at) * np.arange(1, steps + 1)[:, None] / steps)
            at = target
        if rng.random() < 0.4:
            out += [at] * int(rng.uniform(*pauses) * RATE)
        room = following
    return np.array(out[:count])


def slowly(rng: np.random.Generator, keep: np.ndarray) -> np.ndarray:
    """A random number that forgets its past at the given rate per step, with a spread of 1."""
    out, fresh = np.empty(len(keep)), rng.normal(size=len(keep))
    value = fresh[0]
    for i, k in enumerate(keep.tolist()):
        value = k * value + math.sqrt(1 - k * k) * fresh[i]
        out[i] = value
    return out


def sway(rng: np.random.Generator, count: int) -> np.ndarray:
    """10 mm forwards, 6 mm sideways and 3 mm of breathing, RMS."""
    t = np.arange(count) / RATE
    slow = [sum(math.sqrt(2 / 3) * np.sin(2 * math.pi * f * t + rng.uniform(0, 6.3)) for f in rng.uniform(0.15, 0.6, 3)) for _ in range(2)]
    return np.stack([0.010 * slow[0], 0.006 * slow[1], 0.003 * math.sqrt(2) * np.sin(2 * math.pi * 0.25 * t)], axis=-1)


class Trial:
    """One walk: the truth, and what the station hears of it."""

    def __init__(self, world: World, seed: int) -> None:
        self.world, rng = world, np.random.default_rng(seed)
        building, count = Building(rng), int(world.seconds * RATE)
        self.time = np.arange(count) / RATE
        level = way_through(building, rng, count, (0.3, 1.0), (3.0, 15.0), 5.0)
        self.yaw = self._heading(level)
        self.stands = np.linalg.norm(np.gradient(level, axis=0), axis=1) == 0
        c, s, body = np.cos(self.yaw), np.sin(self.yaw), sway(rng, count)
        self.place = np.column_stack([level[:, 0] + c * body[:, 0] - s * body[:, 1], level[:, 1] + s * body[:, 0] + c * body[:, 1], body[:, 2]])
        self.place -= [*level[0], 0.0]
        self.own, self.own_yaw = self._drifting(rng)
        self._fly(building, rng, count, level[0])
        self._measure(building, rng, level[0])
        self.space = building.on_the_map(level[0]) if world.mapped else None

    @staticmethod
    def _heading(level: np.ndarray) -> np.ndarray:
        """Where they walk is where they look, turning at up to 2 radians per second. Starts at 0."""
        step, yaw, out = np.diff(level, axis=0, prepend=level[:1]), 0.0, np.empty(len(level))
        for i, (x, y) in enumerate(step.tolist()):
            if x or y:
                yaw += min(max(math.remainder(math.atan2(y, x) - yaw, 2 * math.pi), -2.0 / RATE), 2.0 / RATE)
            out[i] = yaw
        return out

    def _drifting(self, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
        w, steps = self.world, np.diff(self.place, axis=0, prepend=self.place[:1])
        walked = np.where(self.stands, 0.0, np.linalg.norm(steps, axis=1))
        keep = np.exp(-walked / w.drift_keeps_m)
        error = np.stack([slowly(rng, keep) * walked * w.drift * part for part in (math.sqrt(0.5), math.sqrt(0.5), 0.33)], axis=-1)
        rate = math.radians(w.turn_deg_per_min) / 60 * slowly(rng, np.full(len(steps), math.exp(-1 / RATE / 120)))
        turned = np.cumsum(rate) / RATE
        c, s = np.cos(turned), np.sin(turned)
        told = steps + error
        own = np.cumsum(np.column_stack([c * told[:, 0] - s * told[:, 1], s * told[:, 0] + c * told[:, 1], told[:, 2]]), axis=0) + rng.normal(0, 0.001, steps.shape)
        return own, self.yaw + turned

    def _fly(self, building: Building, rng: np.random.Generator, count: int, home: np.ndarray) -> None:
        """The true place of the drone, and where it is on the map, which is a little off."""
        w = self.world
        level = way_through(building, rng, count, (0.5, 1.0), (1.0, 5.0), 3.0) - home
        if w.drone == "hovers":
            level[15 * RATE:] = level[15 * RATE]
        far = np.linalg.norm(np.diff(level, axis=0, prepend=level[:1]), axis=1)
        self.drone = np.column_stack([level, 0.3 * np.sin(np.cumsum(far) / 5.0)])
        keep = np.exp(-far / w.drone_same_m)
        self.drone_told = self.drone + w.drone_sigma_m * np.stack([slowly(rng, keep) for _ in range(3)], axis=-1) * np.minimum(np.cumsum(far) / 3.0, 1.0)[:, None]

    def _measure(self, building: Building, rng: np.random.Generator, home: np.ndarray) -> None:
        """Ranges as they were measured with a tag on the chest. NaN: no answer."""
        w, count = self.world, len(self.time)
        away = self.drone - self.place
        side = np.abs((np.arctan2(away[:, 1], away[:, 0]) - self.yaw + math.pi) % (2 * math.pi) - math.pi)
        moved = np.linalg.norm(np.diff(self.place, axis=0, prepend=self.place[:1]), axis=1) + np.linalg.norm(np.diff(self.drone, axis=0, prepend=self.drone[:1]), axis=1)
        turned = np.abs(np.diff(self.yaw, prepend=self.yaw[:1]))
        keep = np.exp(-moved / 1.0 - turned / math.radians(40) - 1 / RATE / 20)
        in_clear, in_wall, in_walls, in_body = (slowly(rng, keep) for _ in range(4))
        out, self.walls = np.full(count, math.nan), np.zeros(count, dtype=int)
        # self.walls: how many are in between, for studies of what knowing them would be worth
        silent_until, home3 = 0.0, np.append(home, 0.0)
        for i in np.flatnonzero(rng.random(count) < RANGE_EVERY) if w.drone != "none" else []:
            if w.gaps and rng.random() < 1 / 40 / RATE / RANGE_EVERY:
                silent_until = max(silent_until, self.time[i] + rng.exponential(10.0))
            walls = building.walls_between(self.place[i] + home3, self.drone[i] + home3) if w.walls else 0
            self.walls[i] = walls
            if self.time[i] < silent_until or rng.random() < (0.02, 0.1, 0.5)[min(walls, 2)]:
                continue
            longer = 0.083 * in_clear[i]
            if walls:
                longer += 0.44 + 0.07 * in_wall[i]
            if walls > 1:
                longer += (walls - 1) * math.exp(0.5 * in_walls[i])  # metres
            if w.body and side[i] > math.radians(75):
                longer += 0.60 + 0.26 * in_body[i] + max(0.0, in_body[i] - 1.3) * 2.0  # a heavy tail, up to several metres
            if rng.random() < 0.01:
                longer += rng.uniform(1.0, 10.0)
            out[i] = max(0.0, float(np.linalg.norm(away[i])) + longer + rng.normal(0, 0.05))
        self.range = out


@dataclass(frozen=True)
class Outcome:
    off_m: np.ndarray       # level error, once a second
    sigma_m: np.ndarray
    turned_off: np.ndarray  # error of the heading, radians


def walk(trial: Trial, config: PersonConfig | None = None) -> tuple[OperatorTracker, Outcome]:
    tracker, off, sigma, turned = OperatorTracker(config), [], [], []
    for i, now in enumerate(trial.time.tolist()):
        tracker.moved(now, tuple(trial.own[i]), float(trial.own_yaw[i]))
        if not math.isnan(trial.range[i]):
            tracker.ranged(now, tuple(trial.drone_told[i]), trial.world.drone_sigma_m, float(trial.range[i]), trial.space)
        if i % RATE == RATE - 1:
            here = tracker.whereabouts()
            assert here
            off.append(math.hypot(here.position[0] - trial.place[i, 0], here.position[1] - trial.place[i, 1]))
            sigma.append(here.sigma_m)
            turned.append(math.remainder(here.yaw - trial.yaw[i], 2 * math.pi))
    return tracker, Outcome(np.array(off), np.array(sigma), np.array(turned))


CASES = {"with ranges": World(), "with ranges and a map": World(mapped=True), "without ranges": World(drone="none"), "the drone hovers": World(drone="hovers")}


def outcomes(world: World, seeds: range, config: PersonConfig | None = None) -> Iterator[Outcome]:
    for seed in seeds:
        yield walk(Trial(world, seed), config)[1]


def summary(results: list[Outcome]) -> dict[str, float]:
    off, sigma = np.concatenate([r.off_m for r in results]), np.concatenate([r.sigma_m for r in results])
    turned = np.degrees(np.abs(np.concatenate([r.turned_off for r in results])))
    return {"median_m": float(np.median(off)), "90%_m": float(np.quantile(off, 0.9)), "worst_m": float(off.max()),
            "within_2_sigma_%": 100 * float(np.mean(off < 2 * sigma)), "median_sigma_m": float(np.median(sigma)), "90%_sigma_m": float(np.quantile(sigma, 0.9)),
            "90%_turned_deg": float(np.quantile(turned, 0.9))}


@pytest.mark.parametrize("drift", [0.01, 0.05])
@pytest.mark.parametrize("name, walks, limit_m", [("with ranges", 5, 0.4), ("with ranges and a map", 5, 0.3), ("without ranges", 8, 0.7), ("the drone hovers", 4, 0.6)])
def test_the_error_is_small_and_about_as_large_as_it_says(name: str, walks: int, limit_m: float, drift: float) -> None:
    """Few and short walks, so the limits are wide. The real check is the table with many walks, see above. The tracker does not know whether it
    is a good day of the operator's own tracker, so on a good one it is too careful."""
    s = summary(list(outcomes(replace(CASES[name], seconds=120.0, drift=drift), range(1, 1 + walks))))
    assert s["median_m"] < limit_m * (1 if drift == 0.01 else 1.6)
    assert s["within_2_sigma_%"] >= (84 if name == "without ranges" else 90) and s["90%_sigma_m"] < 1.6


def test_ranges_help_most_when_the_operators_tracker_is_bad() -> None:
    alone, helped = (summary(list(outcomes(replace(CASES[name], seconds=120.0, drift=0.05), range(20, 24)))) for name in ("without ranges", "with ranges"))
    assert helped["median_m"] < 0.6 * alone["median_m"]


def test_the_same_walk_gives_the_same_answer() -> None:
    first, second = (walk(Trial(World(seconds=20.0), 3)) for _ in range(2))
    assert first[0].whereabouts() == second[0].whereabouts() and first[0].trail() == second[0].trail()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--walks", type=int, default=30)
    parser.add_argument("--seconds", type=float, default=300.0)
    args = parser.parse_args()
    for drift in (0.01, 0.05):
        for name, world in CASES.items():
            started = time.process_time()
            s = summary(list(outcomes(replace(world, drift=drift, seconds=args.seconds), range(1000, 1000 + args.walks))))
            print(f"{100 * drift:.0f}% drift, {name:21}", *(f"{k} {v:6.2f}" for k, v in s.items()), f"  cpu {time.process_time() - started:.0f} s", flush=True)


if __name__ == "__main__":
    main()
