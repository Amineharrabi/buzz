"""Whether the operator stands still. The drone docks only then, so it has to notice quickly when they walk on."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class StandingConfig:
    still_s: float = 1.5                     # so long without moving is standing,
    still_m: float = 0.05                    # where swaying (10 mm RMS forwards, 6 mm sideways, 3 mm of breathing, measured) is not moving
    still_turn: float = math.radians(10)
    middle_s: float = 3.0                    # the middle of the swaying is followed this slowly, so creeping away counts as moving
    silent_s: float = 0.5                    # after a longer silence of the tracker nobody knows what happened in between


class Standing:
    def __init__(self, config: StandingConfig | None = None) -> None:
        self.config = config or StandingConfig()
        self.recent: deque[tuple[float, np.ndarray, float]] = deque()  # time, place and heading. Empty while standing
        self.middle: tuple[np.ndarray, float] | None = None            # place and heading, while standing
        self.last_s = -math.inf

    @property
    def still(self) -> bool:
        return self.middle is not None

    def moved(self, time_s: float, own: np.ndarray, yaw: float) -> None:
        """The newest place and heading, in any frame that does not jump."""
        c, seconds = self.config, time_s - self.last_s
        self.last_s = time_s
        if seconds > c.silent_s:
            self.start_again()
        if self.middle:
            self._stay(own, yaw, min(seconds / c.middle_s, 1.0))
        else:
            self._settle(time_s, own, yaw)

    def start_again(self) -> None:
        self.middle = None
        self.recent.clear()

    def _stay(self, own: np.ndarray, yaw: float, part: float) -> None:
        assert self.middle
        place, heading = self.middle
        off, turned = own - place, math.remainder(yaw - heading, 2 * math.pi)
        if math.hypot(*off) > self.config.still_m or abs(turned) > self.config.still_turn:
            self.start_again()
        else:
            self.middle = place + part * off, heading + part * turned

    def _settle(self, time_s: float, own: np.ndarray, yaw: float) -> None:
        c = self.config
        while self.recent and self._apart(self.recent[0], own, yaw):  # nothing before a movement can be part of standing
            self.recent.popleft()
        self.recent.append((time_s, own, yaw))
        if time_s - self.recent[0][0] < c.still_s - 1e-6:
            return
        places = np.array([p for _, p, _ in self.recent])
        turns = np.array([math.remainder(h - yaw, 2 * math.pi) for _, _, h in self.recent])
        widest = np.linalg.norm(places[:, None] - places[None], axis=2).max()
        if widest < c.still_m and turns.max() - turns.min() < c.still_turn:
            self.middle = places.mean(axis=0), yaw + float(turns.mean())
            self.recent.clear()
        else:
            self.recent.popleft()

    def _apart(self, before: tuple[float, np.ndarray, float], own: np.ndarray, yaw: float) -> bool:
        _, place, heading = before
        return math.hypot(*(own - place)) >= self.config.still_m or abs(math.remainder(yaw - heading, 2 * math.pi)) >= self.config.still_turn
