"""Which of the places the operator walked through go to the drone in the next packet.

The drone takes new steps only in order, and its status says which one it needs next. But the tracker also corrects older places when it
learns more (see trail.py), and the way home would go through the old ones for good. So those are sent a second time. The drone does not
confirm that, so each is on the air for a while. New steps and corrected ones take turns, because a packet holds steps without gaps.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from station.person.trail import Vec3


@dataclass(frozen=True)
class StepsConfig:
    most: int = 8            # places in one packet, about 140 bytes
    again_s: float = 1.5     # a correction is on the air for so long: three packets at the slowest rate (heartbeat_s in station/radio.py)


class StepsToSend:
    def __init__(self, config: StepsConfig | None = None) -> None:
        self.config = config or StepsConfig()
        self.told: dict[int, Vec3] = {}                  # the places as the drone has them, as far as we know
        self.again: list[tuple[int, Vec3]] = []          # the corrected ones that are on the air now
        self.since_s = -math.inf

    def choose(self, heard_s: float, steps: list[tuple[int, Vec3]], wanted: int) -> list[tuple[int, Vec3]]:
        """Steps without gaps. heard_s: when the drone was last heard, because nothing arrives in a silent radio. wanted: the step it needs next."""
        new = [step for step in steps if wanted <= step[0] < wanted + self.config.most]
        if heard_s - self.since_s >= self.config.again_s or heard_s < self.since_s:
            waited = bool(self.again)
            self.told.update(self.again)
            self.again, self.since_s = [] if waited and new else self._corrected(steps, wanted), heard_s
        if self.again:
            return self.again
        for number, place in new:
            self.told.setdefault(number, place)  # the first one may have arrived already. If a later one differs, it counts as a correction
        return new

    def _corrected(self, steps: list[tuple[int, Vec3]], wanted: int) -> list[tuple[int, Vec3]]:
        """The oldest place the drone has wrong, and what follows it."""
        old = [step for step in steps if step[0] < wanted and step[0] in self.told]
        first = next((number for number, place in old if self.told[number] != place), None)
        return [] if first is None else [step for step in old if first <= step[0] < first + self.config.most]
