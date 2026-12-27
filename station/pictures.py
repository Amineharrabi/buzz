"""Puts the parts of a picture for the operator's screen back together. Nothing is ever sent twice, so one with a missing part is forgotten."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

MOST_PARTS = 64  # about 75 kB. More than that is no picture of ours


@dataclass(frozen=True)
class Shot:
    """A complete picture."""

    number: int
    time_s: float  # when it was taken, by the drone's clock
    kind: int      # as link_pb2.Picture.Kind
    jpeg: bytes


class Pictures:
    def __init__(self) -> None:
        self.newest: Shot | None = None
        self.number = 0                     # of the picture that is arriving
        self.parts: dict[int, bytes] = {}

    def start_over(self) -> None:
        """The drone counts from 1 again."""
        self.newest, self.number, self.parts = None, 0, {}

    def take(self, message: Any) -> bool:
        """A link_pb2.Picture. Returns whether that completes one. Parts may overtake each other, also those of the next picture."""
        if not 0 < message.parts <= MOST_PARTS or message.part >= message.parts or message.number < self.number:
            return False
        if self.newest and message.number <= self.newest.number:
            return False
        if message.number > self.number:
            self.number, self.parts = message.number, {}
        self.parts[message.part] = message.data
        if len(self.parts) < message.parts:
            return False
        self.newest = Shot(self.number, message.time_s, message.kind, b"".join(self.parts[i] for i in sorted(self.parts)))
        self.parts = {}
        return True


class DroneClock:
    """How old something from the drone is, although its clock and the station's have nothing to do with each other. The quickest packet lately
    counts as if it had taken no time at all, so everything seems a few milliseconds younger than it is."""

    def __init__(self, lately_s: float = 15.0) -> None:
        self.lately_s, self.since_s = lately_s, -math.inf
        self.ahead = self.ahead_before = math.inf  # the station's clock minus the drone's, at least, in this stretch of time and in the one before

    def heard(self, time_s: float, now_s: float) -> None:
        if now_s - self.since_s > self.lately_s:
            self.since_s, self.ahead_before, self.ahead = now_s, self.ahead, math.inf
        self.ahead = min(self.ahead, now_s - time_s)

    def age(self, time_s: float, now_s: float) -> float:
        ahead = min(self.ahead, self.ahead_before)
        return max(0.0, now_s - time_s - ahead) if math.isfinite(ahead) else 0.0
