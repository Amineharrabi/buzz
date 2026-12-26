"""The operator's own tracker: a camera and a motion sensor on the chest that add up movement, and slowly get it wrong."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim.person.walk import DockPose
from sim.worldgen.scene import Vec3


@dataclass(frozen=True)
class TrackerConfig:
    """How fast it goes wrong. All of it is estimated (research for M6): nobody has measured this tracker."""

    per_metre: float = 0.01                              # position, of the way walked
    heading_per_minute: float = math.radians(0.75)       # 0.5 to 1 degree
    per_turn: float = 0.01                               # heading, of the angle turned (assumed)
    upwards: float = 0.3                                 # height drifts this much less than the level position (assumed)
    wander_s: float = 60.0                               # after about this time the drift goes another way (assumed)
    counted_m: float = 0.05                              # shorter moves are sway, not way walked (assumed)
    noise_m: float = 0.002                               # from one reading to the next (assumed)
    noise_rad: float = math.radians(0.05)                # (assumed)


BAD = TrackerConfig(per_metre=0.05, heading_per_minute=math.radians(1.0))  # dust, darkness, plain walls


class OwnTracker:
    """Its frame is the dock frame at the first step. Call it with poses in the order of their times."""

    def __init__(self, config: TrackerConfig, rng: np.random.Generator) -> None:
        self.config, self.rng = config, rng
        self.drift = rng.normal(size=5)     # which way it goes wrong now: x, y, z, heading with time, heading with turning. Around 1 in size
        self.origin: DockPose | None = None
        self.before: DockPose
        self.counted = np.zeros(3)
        self.place, self.heading = np.zeros(3), 0.0

    def step(self, pose: DockPose) -> tuple[Vec3, float]:
        """Position and yaw as it believes them."""
        c, true = self.config, np.array(pose.position)
        if self.origin is None:
            self.origin = self.before = pose
            self.counted = true
        dt, turned = pose.time_s - self.before.time_s, math.remainder(pose.yaw - self.before.yaw, 2 * math.pi)
        if dt < 0:
            raise ValueError(f"time ran backwards, from {self.before.time_s} to {pose.time_s}")
        keep = math.exp(-dt / c.wander_s)
        self.drift = keep * self.drift + math.sqrt(1 - keep**2) * self.rng.normal(size=5)
        # Movement is measured in the body's own frame, so a wrong heading bends everything that follows.
        error = self.heading - math.remainder(self.before.yaw - self.origin.yaw, 2 * math.pi)
        self.place += _turn(true - np.array(self.before.position), error - self.origin.yaw)
        way = float(np.linalg.norm(true - self.counted))
        if way > c.counted_m:
            self.place += c.per_metre * way * self.drift[:3] * [math.sqrt(0.5), math.sqrt(0.5), c.upwards]
            self.counted = true
        self.heading += turned * (1 + c.per_turn * self.drift[4]) + c.heading_per_minute * dt / 60 * self.drift[3]
        self.before = pose
        shown = self.place + self.rng.normal(0.0, c.noise_m, 3)
        return (float(shown[0]), float(shown[1]), float(shown[2])), math.remainder(self.heading + float(self.rng.normal(0.0, c.noise_rad)), 2 * math.pi)


def _turn(way: np.ndarray, yaw: float) -> np.ndarray:
    cos, sin = math.cos(yaw), math.sin(yaw)
    return np.array([cos * way[0] - sin * way[1], sin * way[0] + cos * way[1], way[2]])
