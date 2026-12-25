"""The radio between the drone and the station in the fast tier: the real code of both ends, and the same simulated radio as in the full tier."""

from __future__ import annotations

import zlib
from collections.abc import Callable
from typing import Any

import link_pb2
import numpy as np
from buzz_fast import Outbox

from sim.link.channel import ChannelConfig
from sim.link.radio import Radio, RadioConfig
from sim.link.relay import Relay, chest
from sim.worldgen.scene import Scene
from station.commander import Kind, Request
from station.radio import RadioEnd

DRONE, STATION = 1, 2  # the numbers of their starts, see interfaces/link.proto. Nobody starts twice here
SILENCE_S = 1.0  # the drone's status comes every half second, so this long a gap means something was lost


def pack(depth: np.ndarray) -> bytes:
    """A depth picture as the drone sends it, see link_node.cpp."""
    return zlib.compress(np.diff(depth.astype(np.int16), axis=1, prepend=0).astype(np.uint8).tobytes(), 9)


class Airwaves:
    """Without a scene the radio reaches everywhere. It still takes its time."""

    def __init__(self, scene: Scene | None, station_at: np.ndarray, rng: np.random.Generator, channel: ChannelConfig | None = None) -> None:
        self.relay = Relay(Radio(scene, RadioConfig(), rng) if scene else None, station_at, channel or ChannelConfig(), rng)
        self.outbox, self.end = Outbox(DRONE), RadioEnd(STATION)
        self.cut = False          # nothing gets through any more
        self.taken: list[link_pb2.Scan] = []  # by the drone
        self.silent_s = 0.0       # without a word from the drone, all gaps together
        self.longest_s = 0.0      # and the longest of them
        self.heard_s: float | None = None

    @classmethod
    def around(cls, scene: Scene, rng: np.random.Generator, channel: ChannelConfig, everywhere: bool = False) -> Airwaves:
        return cls(None if everywhere else scene, chest(scene), rng, channel)

    @property
    def missing(self) -> int:
        """Scans that are not on the map yet."""
        return len(self.taken) - self.end.next

    def take(self, scan: link_pb2.Scan) -> None:
        self.taken.append(scan)
        self.outbox.add_scan(link_pb2.ToStation(scan=scan, drone=DRONE).SerializeToString())

    def tell(self, status: link_pb2.Status) -> None:
        self.outbox.set_status(link_pb2.ToStation(status=status, drone=DRONE).SerializeToString())

    def exchange(self, now: float, drone_at: np.ndarray, hear: Callable[[Request | None], None]) -> list[Any]:
        """One step of the radio. hear is called with everything that reaches the drone. Returns the scans that are ready for the map."""
        relay = self.relay
        relay.look(drone_at, self.cut, now)
        while (packet := self.outbox.next_packet(now)) is not None:
            relay.down.send(packet, now)
        ready = []
        for packet in relay.down.arrived(now, relay.loss):
            self.note(now)
            ready += self.end.receive(packet, now)
        if (packet := self.end.packet(now)) is not None:
            relay.up.send(packet, now)
        for packet in relay.up.arrived(now, relay.loss):
            message = link_pb2.ToDrone.FromString(packet)
            have = message.have
            self.outbox.on_have(now, have.next, have.beyond, have.station, have.drone)
            hear(_request(message.request) if message.HasField("request") else None)
        return ready

    def note(self, now: float) -> None:
        """The drone was heard, or the flight is over."""
        if self.heard_s is not None and now - self.heard_s > SILENCE_S:
            self.silent_s += now - self.heard_s
            self.longest_s = max(self.longest_s, now - self.heard_s)
        self.heard_s = now


def _request(r: Any) -> Request:
    return Request(r.id, Kind(r.kind), (r.goal.x, r.goal.y, r.goal.z) if r.HasField("goal") else None, r.yaw if r.HasField("yaw") else None)
