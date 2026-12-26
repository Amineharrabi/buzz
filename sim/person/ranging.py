"""Measuring the distance between two places by radio. Walls and the operator's own body make it too long, or silence it."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim.link.radio import Walls
from sim.person.walk import DockPose
from sim.worldgen.scene import Scene

CLEAR, WALL, WALLS = 0, 1, 2


@dataclass(frozen=True)
class RangerConfig:
    """Measured with chest-worn ultra-wideband tags unless marked otherwise (research for M6)."""

    # Clear view: 90% of the errors are below 0.16 m. That is 0.097 m in all, of which 0.05 m is new in every answer.
    noise_m: float = 0.05
    slow_m: float = 0.083               # the rest changes slowly, so averaging does not remove it
    # Whatever makes a range wrong depends on where both ends are. So an error stays about the same until one of them has moved this far or
    # the wearer has turned this far, and fades slowly while both stand still, because people and doors around them move (all assumed).
    same_m: float = 1.0
    same_turn_rad: float = math.radians(40.0)
    same_s: float = 20.0
    sway_m: float = 0.05                # less than this is swaying on the spot (assumed)
    sway_rad: float = math.radians(3.0)
    # One concrete wall makes the way 0.44 m longer, give or take 0.07 m. Behind more, the answers are metres off (sizes assumed).
    wall_m: float = 0.44
    wall_spread_m: float = 0.07
    more_walls_m: float = 1.5           # for each wall after the first, on average. Always longer, never shorter
    more_walls_spread_m: float = 1.0
    one_wall_db: float = 9.8            # what counts as one wall: 12 cm of concrete, as Walls sees it, crossed at a right angle
    # The wearer's body.
    body_from_rad: float = math.radians(75.0)   # off the way the chest faces, the body is in between
    body_m: float = 0.60
    body_spread_m: float = 0.26
    body_tail: float = 0.05             # share of answers that are off by much more (assumed)
    body_tail_m: float = 1.5            # by this much on average (assumed)
    outliers: float = 0.01              # anywhere
    outlier_m: float = 3.0              # too long by this much on average (assumed)
    longest_error_m: float = 8.0        # no tail reaches further (assumed)
    missing: tuple[float, float, float] = (0.02, 0.10, 0.50)   # share of missing answers: clear, one wall, two or more (all estimated)
    per_second: float = 12.0


class Ranger:
    """Ranges between the operator's radio and the drone's."""

    def __init__(self, scene: Scene, config: RangerConfig, rng: np.random.Generator) -> None:
        self.walls, self.config, self.rng = Walls([*scene.solids, scene.ground()]), config, rng
        self.slow = rng.normal(size=4)       # what the errors of a clear way, the first wall, more walls and the body are like now. Around 1 in size
        self.before: tuple[np.ndarray, np.ndarray, float] | None = None   # both ends and the wearer's heading, as of the last step or turn
        self.asked_s = -math.inf

    def measure(self, a: np.ndarray, b: np.ndarray, now_s: float, wearer: DockPose | None = None) -> float | None:
        """The distance from a to b, or None if there is no answer. With the wearer's pose, the end closer to it is worn on that chest."""
        c, a, b = self.config, np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        if now_s - self.asked_s < 1 / c.per_second - 1e-6:
            return None
        seconds, self.asked_s = now_s - self.asked_s, now_s
        walls, behind = self.walls_between(a, b), wearer is not None and self.body_between(a, b, wearer)
        self._wander(a, b, wearer.yaw if wearer else 0.0, seconds)
        if self.rng.random() < float(np.interp(walls, (CLEAR, WALL, WALLS), c.missing)):
            return None
        error = self._longer(min(walls, 1.0), max(0.0, walls - 1.0), behind) + float(self.rng.normal(0.0, c.noise_m)) + self._tail(behind)
        return max(0.0, float(np.linalg.norm(b - a)) + min(error, c.longest_error_m))

    def _longer(self, first: float, more: float, behind: bool) -> float:
        """The slow part of the error. Only that of a clear way can be negative: the way around or through something is never shorter."""
        c, (clear, wall, walls, body) = self.config, self.slow.tolist()
        wide = math.sqrt(math.log(1 + (c.more_walls_spread_m / c.more_walls_m) ** 2))  # lognormal, with the mean and the spread asked for
        return (c.slow_m * clear + first * max(0.0, c.wall_m + c.wall_spread_m * wall) + more * c.more_walls_m * math.exp(wide * walls - wide**2 / 2)
                + behind * max(0.0, c.body_m + c.body_spread_m * body))

    def walls_between(self, a: np.ndarray, b: np.ndarray) -> float:
        """How many concrete walls' worth of material lies in between. A door counts for little, a slanting way through a wall for more."""
        return self.walls.loss_db(a, b) / self.config.one_wall_db

    def body_between(self, a: np.ndarray, b: np.ndarray, wearer: DockPose) -> bool:
        """The other end is so far to the side or behind that the wearer's body is in the way."""
        chest = np.array(wearer.position)
        here, there = (a, b) if np.linalg.norm(a - chest) <= np.linalg.norm(b - chest) else (b, a)
        way = there - here
        far = float(np.linalg.norm(way))
        return far > 0 and float(way[0] * math.cos(wearer.yaw) + way[1] * math.sin(wearer.yaw)) / far < math.cos(self.config.body_from_rad)

    def _wander(self, a: np.ndarray, b: np.ndarray, yaw: float, seconds: float) -> None:
        """The slow parts forget what they were as both ends move on."""
        c, (then_a, then_b, then_yaw) = self.config, self.before or (a, b, yaw)
        moved, turned = float(np.linalg.norm(a - then_a) + np.linalg.norm(b - then_b)), abs(math.remainder(yaw - then_yaw, 2 * math.pi))
        if self.before is None or moved > c.sway_m or turned > c.sway_rad:
            self.before = (a, b, yaw)
        else:
            moved = turned = 0.0
        keep = math.exp(-moved / c.same_m - turned / c.same_turn_rad - max(0.0, seconds) / c.same_s)
        self.slow = keep * self.slow + math.sqrt(1 - keep**2) * self.rng.normal(size=4)

    def _tail(self, behind: bool) -> float:
        """Now and then the radio catches an echo instead of the first arrival. That is always too long."""
        c = self.config
        if self.rng.random() < c.outliers:
            return float(self.rng.exponential(c.outlier_m))
        return float(self.rng.exponential(c.body_tail_m)) if behind and self.rng.random() < c.body_tail else 0.0
