"""The station's end of the radio link: puts the drone's packets back in order, confirms them, and repeats a request until it is answered.

No sockets and no clock in here. Feed it packets and the time, and ask it what to send. Every packet stands on its own, so after
a gap everything goes on where it stopped (see onboard/buzz_core/include/buzz/outbox.hpp for the drone's end).

Both ends choose a random number when they start. So neither mistakes what the other says about an earlier start for this one.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import link_pb2
from google.protobuf.message import DecodeError

from station.commander import Kind, Request
from station.link import fill
from station.pictures import DroneClock, Pictures

URGENT = (Kind.GO_HOME, Kind.LAND)  # these are worth repeating even while the drone cannot be heard


@dataclass(frozen=True)
class RadioConfig:
    repeat_s: float = 0.15     # an unanswered request goes out this often
    confirm_s: float = 0.1     # confirm new scans at most this often
    heartbeat_s: float = 0.5   # and say something at least this often
    operator_s: float = 0.2    # where the operator is, while the drone is on its way to them. Otherwise with every heartbeat
    silent_s: float = 2.0      # after hearing nothing for so long, the drone's last status may no longer be true
    most_early: int = 5000     # scans kept while an older one is missing. More than a whole flight


class RadioEnd:
    def __init__(self, own_start: int, config: RadioConfig | None = None) -> None:
        self.own_start, self.config = own_start, config or RadioConfig()
        self.drone = 0                   # the number of the drone's start, 0 until it is heard
        self.earlier: set[int] = set()   # numbers of its starts before that
        self.newest: Any = None          # status
        self.newest_s = -math.inf        # when it came
        self.next = 0                    # every scan before this one has been handed out
        self.early: dict[int, Any] = {}  # scans that have overtaken an older one
        self.pictures = Pictures()       # for the operator's screen
        self.clock = DroneClock()
        self.show = 0                    # which kind somebody is looking at, a link_pb2.Picture.Kind
        self.request: Request | None = None
        self.operator: Any = None        # a link_pb2.Operator, or nothing while nobody knows where they are
        self.urgent_operator = False     # the drone is on its way to them
        self.heard_s = self.sent_s = self.asked_s = -math.inf
        self.unconfirmed = False
        self.spoiled = 0                 # packets that made no sense
        self.longest_silence_s = 0.0

    def connected(self, now_s: float) -> bool:
        return now_s - self.heard_s < self.config.silent_s

    def status(self, now_s: float) -> Any:
        """The drone's newest status, or nothing if that is no longer true. After a gap scans may arrive before it does."""
        return self.newest if now_s - self.newest_s < self.config.silent_s else None

    def receive(self, packet: bytes, now_s: float) -> list[Any]:
        """Returns the scans that are ready to go on the map, in the order they were taken."""
        try:
            message = link_pb2.ToStation.FromString(packet)
        except DecodeError:
            self.spoiled += 1
            return []
        kind = message.WhichOneof("what")
        if kind is None:
            self.spoiled += 1
            return []
        if message.drone in self.earlier:
            return []  # it was on its way for a long time
        if message.drone != self.drone:
            self._start_over(message.drone)
        if math.isfinite(self.heard_s):
            self.longest_silence_s = max(self.longest_silence_s, now_s - self.heard_s)
        self.heard_s = now_s
        if kind in ("status", "picture"):
            self.clock.heard(getattr(message, kind).time_s, now_s)
        if kind == "status":
            if self.newest is None or message.status.time_s >= self.newest.time_s:  # packets overtake each other
                self.newest, self.newest_s = message.status, now_s
            return []
        if kind == "picture":
            self.unconfirmed |= self.pictures.take(message.picture)
            return []
        return self._in_order(message.scan)

    def _start_over(self, drone: int) -> None:
        """The drone's software has started again. Its scans count from 0, and its clock may have as well."""
        if self.drone:
            self.earlier.add(self.drone)
        self.drone, self.newest, self.newest_s = drone, None, -math.inf
        self.next, self.early = 0, {}
        self.pictures.start_over()
        self.clock = DroneClock()

    def _in_order(self, scan: Any) -> list[Any]:
        self.unconfirmed = True  # also if it is an old one: then the confirmation got lost
        if scan.seq < self.next or len(self.early) >= self.config.most_early:
            return []
        self.early[scan.seq] = scan
        ready = []
        while self.next in self.early:
            ready.append(self.early.pop(self.next))
            self.next += 1
        return ready

    def ask(self, request: Request) -> None:
        """From now on this is the request. An older one that has not arrived yet is forgotten, so RECALL never waits behind a goal."""
        if self.request is None or request.id > self.request.id:
            self.request, self.asked_s = request, -math.inf

    def _pending(self, now_s: float) -> Request | None:
        request = self.request
        if request and self.newest and self.newest.request_id >= request.id:
            self.request = request = None
        if request and request.kind not in URGENT and self.status(now_s) is None:
            self.request = request = None  # by the time the drone can be heard again, another goal may be better
        return request

    def packet(self, now_s: float) -> bytes | None:
        """What to send now, if anything."""
        c, request = self.config, self._pending(now_s)
        ask = request is not None and now_s - self.asked_s >= c.repeat_s
        confirm = self.unconfirmed and now_s - self.sent_s >= c.confirm_s
        wait = c.operator_s if self.operator is not None and self.urgent_operator else c.heartbeat_s
        if not (ask or confirm or now_s - self.sent_s >= wait):
            return None
        out = link_pb2.ToDrone()
        if request:
            fill(out.request, request)
            self.asked_s = now_s
        if self.operator is not None:
            out.operator.CopyFrom(self.operator)
        out.have.station, out.have.drone, out.have.next = self.own_start, self.drone, self.next
        out.have.beyond = sum(1 << (seq - self.next - 1) for seq in self.early if seq - self.next - 1 < 64)
        out.have.picture = self.pictures.newest.number if self.pictures.newest else 0
        out.show = self.show
        self.sent_s, self.unconfirmed = now_s, False
        return bytes(out.SerializeToString())
