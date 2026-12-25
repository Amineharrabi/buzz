"""One direction of the radio: packets wait for their turn, take their time, and some never arrive."""

from __future__ import annotations

import heapq
from collections import deque
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class ChannelConfig:
    bits_per_s: float = 1_000_000.0  # what is left for data after the radio's own overhead
    delay_s: float = 0.02            # at least
    jitter_s: float = 0.01           # and on average so much more. Enough to overtake each other now and then
    queue_bytes: int = 16_000        # waiting in the radio. More than that is thrown away
    overhead_bytes: int = 28         # of IP and UDP, per packet
    loss: float = 0.0                # interference: so many transmissions fail wherever the drone is
    tries: int = 3                   # radios repeat a packet that was not confirmed


@dataclass
class Counts:
    offered: int = 0
    arrived: int = 0
    lost: int = 0        # on the air
    overflowed: int = 0  # because too much was waiting
    bytes_on_air: int = 0


@dataclass(order=True)
class _Late:
    due_s: float
    number: int
    packet: bytes = field(compare=False)


class Channel:
    """Feed it with send, then ask for what has arrived. Time only has to go forwards."""

    def __init__(self, config: ChannelConfig, rng: np.random.Generator) -> None:
        self.config, self.rng, self.counts = config, rng, Counts()
        self.waiting: deque[bytes] = deque()
        self.waiting_bytes = 0
        self.free_s = 0.0  # when the radio has finished the packet it is sending
        self.flying: list[_Late] = []
        self.number = 0

    def send(self, packet: bytes, now_s: float) -> None:
        self.counts.offered += 1
        size = len(packet) + self.config.overhead_bytes
        if self.waiting_bytes + size > self.config.queue_bytes:
            self.counts.overflowed += 1
            return
        if not self.waiting:
            self.free_s = max(self.free_s, now_s)
        self.waiting.append(packet)
        self.waiting_bytes += size

    def arrived(self, now_s: float, loss: float) -> list[bytes]:
        """What has come out at the other end by now. loss is the share of single transmissions that fail because of the way between the two."""
        c = self.config
        loss = 1 - (1 - loss) * (1 - c.loss)
        while self.waiting and self.free_s <= now_s:
            packet = self.waiting.popleft()
            size = len(packet) + c.overhead_bytes
            self.waiting_bytes -= size
            tries = 1
            while (failed := self.rng.random() < loss) and tries < c.tries:
                tries += 1
            self.free_s += tries * 8 * size / c.bits_per_s
            self.counts.bytes_on_air += tries * size
            if failed:
                self.counts.lost += 1
                continue
            self.number += 1
            heapq.heappush(self.flying, _Late(self.free_s + c.delay_s + float(self.rng.exponential(c.jitter_s)), self.number, packet))
        out = []
        while self.flying and self.flying[0].due_s <= now_s:
            out.append(heapq.heappop(self.flying).packet)
        self.counts.arrived += len(out)
        return out
