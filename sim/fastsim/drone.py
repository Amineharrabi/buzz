"""A simplified drone: it follows its pilot with a short lag, and its idea of where it is goes wrong like the real one's.

How often vision gets weak or is lost, and how far the position then drifts, was measured in flights of the full
simulator (docs/decisions.md, D50). What a flight controller does within a tenth of a second is left out.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

GOOD, SHAKY, LOST = 0, 1, 2  # as buzz::Trust
Reference = tuple[tuple[float, float, float], tuple[float, float, float], float]

# Changes per second between good, shaky and lost vision, by what the building is like: (dusty, dark).
VISION_RATES: dict[tuple[bool, bool], dict[tuple[int, int], float]] = {
    (False, False): {(GOOD, SHAKY): 0.09, (SHAKY, GOOD): 0.30},
    (False, True): {(GOOD, SHAKY): 0.17, (SHAKY, GOOD): 0.48},
    (True, False): {(GOOD, SHAKY): 0.09, (SHAKY, GOOD): 0.18, (SHAKY, LOST): 0.015, (LOST, SHAKY): 0.15},
    (True, True): {(GOOD, SHAKY): 0.28, (SHAKY, GOOD): 0.30, (SHAKY, LOST): 0.10, (LOST, SHAKY): 0.19, (LOST, GOOD): 0.02},
}


@dataclass(frozen=True)
class DroneModel:
    follow_gain: float = 1.5         # speed per metre away from the reference, 1/s
    lag_s: float = 0.25              # of the speed
    most_speed: float = 1.5
    most_climb: float = 0.7
    most_acceleration: float = 4.0
    turn_lag_s: float = 0.2
    sink_speed: float = 0.4          # while landing
    hull_m: float = 0.055            # from the centre to the guards
    rest_m: float = 0.03             # height of the centre when it stands on the floor
    wobble: float = 0.03             # random speed changes, m/s per square root of a second
    # Position error in metres per square root of a metre flown, by trust.
    drift: tuple[float, float, float] = (0.026, 0.06, 0.25)
    drift_blind: float = 1.0         # nothing measures the movement
    height_drift: tuple[float, float, float] = (0.015, 0.025, 0.05)
    turn_drift: float = 0.0025       # radians per square root of a metre
    # When vision comes back, it sometimes puts the drone somewhere else within a second. Seen in 2 of 38 cases.
    jump_share: float = 0.05
    jump_m: float = 0.4
    jump_s: float = 1.0


@dataclass
class FastDrone:
    """True state, and what the drone believes. The believed frame starts at the takeoff point, x along the nose."""

    position: np.ndarray                     # true, in the building's frame
    yaw: float
    dusty: bool
    dark: bool
    rng: np.random.Generator
    model: DroneModel = field(default_factory=DroneModel)
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    believed: np.ndarray = field(default_factory=lambda: np.zeros(3))
    believed_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))
    believed_yaw: float = 0.0
    trust: int = GOOD
    vision_dead: bool = False                # cameras broken for good
    flown_m: float = 0.0
    jumps: int = 0
    _jumping: np.ndarray = field(default_factory=lambda: np.zeros(3))  # what is left of it

    def change_trust(self, dt: float) -> None:
        if self.vision_dead:
            self.trust = LOST
            return
        for (now, then), rate in VISION_RATES[(self.dusty, self.dark)].items():
            if now == self.trust and self.rng.random() < rate * dt:
                self.trust = then
                if now == LOST and self.rng.random() < self.model.jump_share:
                    way = self.rng.uniform(0, 2 * math.pi)
                    self._jumping = self.model.jump_m * np.array([math.cos(way), math.sin(way), 0.0])
                    self.jumps += 1
                return

    def steer(self, dt: float, reference: Reference, landing: bool, velocity_only: bool) -> np.ndarray:
        """The step the drone would take now if nothing were in the way. Changes its speed and heading."""
        m = self.model
        want, along, yaw = np.array(reference[0]), np.array(reference[1]), reference[2]
        aim = np.zeros(3) if velocity_only else along + m.follow_gain * (want - self.believed)
        if landing:
            aim = np.array([0.0, 0.0, -m.sink_speed])
        level = float(np.hypot(aim[0], aim[1]))
        if level > m.most_speed:
            aim[:2] *= m.most_speed / level
        aim[2] = float(np.clip(aim[2], -m.most_climb, m.most_climb))
        change = np.clip((self._turned(aim, self.yaw - self.believed_yaw) - self.velocity) / m.lag_s, -m.most_acceleration, m.most_acceleration)
        self.velocity = self.velocity + change * dt + self.rng.normal(0, m.wobble * math.sqrt(dt), 3)
        turn = math.remainder(yaw - self.believed_yaw, 2 * math.pi) * min(1.0, dt / m.turn_lag_s)
        self.yaw += turn
        self.believed_yaw = math.remainder(self.believed_yaw + turn, 2 * math.pi)
        return self.velocity * dt

    def drift(self, flow_works: bool) -> np.ndarray:
        """Typical error in each direction, per square root of a metre flown."""
        m = self.model
        size = m.drift_blind if self.trust == LOST and not flow_works else m.drift[self.trust]
        return np.array([size * math.sqrt(0.5), size * math.sqrt(0.5), m.height_drift[self.trust]])

    def move(self, dt: float, step: np.ndarray, flow_works: bool, slide: np.ndarray | None = None) -> None:
        """Take a step, and update the belief with an error that depends on how well the drone sees. slide: that error, if it is not to be drawn here."""
        m = self.model
        far = float(np.linalg.norm(step))
        self.position = self.position + step
        self.flown_m += far
        error = self.rng.normal(0, 1, 3) * math.sqrt(far) * self.drift(flow_works) if slide is None else slide
        moved = self._turned(step, self.believed_yaw - self.yaw) + error
        jump = self._jumping * min(1.0, dt / m.jump_s) if np.linalg.norm(self._jumping) > 0.02 else self._jumping
        self._jumping = self._jumping - jump
        self.believed = self.believed + moved + jump
        self.believed_velocity = self._turned(step, self.believed_yaw - self.yaw) / dt
        self.believed_yaw += float(self.rng.normal()) * m.turn_drift * math.sqrt(far)

    @staticmethod
    def _turned(v: np.ndarray, angle: float) -> np.ndarray:
        c, s = math.cos(angle), math.sin(angle)
        return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])
