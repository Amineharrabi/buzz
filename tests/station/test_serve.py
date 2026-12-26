"""The station server: what comes in from the operator's chest, and what goes out to the drone about it."""

from __future__ import annotations

import json
import math
import socket
import time
from pathlib import Path

import chest_pb2
import link_pb2
import numpy as np
import pytest
from scenes import scan_box

from station.mapping.aligner import Correction
from station.serve import ChestPort, Link, Station


def status(time_s: float, phase: str, x: float = 0.0, next_step: int = 0) -> link_pb2.Status:
    out = link_pb2.Status(time_s=time_s, phase=phase, next_step=next_step)
    out.position.x = x
    return out


def seen(seq: int, x: float) -> link_pb2.Scan:
    """What the drone sees in the middle of an empty room."""
    scan = scan_box(seq, (x, 0.0, 0.0), seq * math.pi / 6, ((-2.0, -2.0, -1.3), (3.0, 2.0, 1.3)))
    out = link_pb2.Scan(seq=seq, time_s=0.3 * seq, depth=scan.depth.astype(np.uint8).tobytes())
    out.position.x, out.position.y, out.position.z = scan.position
    out.attitude.w, out.attitude.x, out.attitude.y, out.attitude.z = scan.attitude
    return out


def felt(time_s: float, x: float) -> bytes:
    message = chest_pb2.Chest(time_s=time_s)
    message.position.x = x
    return bytes(message.SerializeToString())


def test_the_operator_is_known_as_soon_as_the_chest_reports(tmp_path: Path) -> None:
    station = Station(tmp_path)
    assert station.operator() == (None, False)
    station.feel(b"\xff\xff nonsense")
    for i in range(20):
        station.feel(felt(0.05 * i, 0.0))
    station.hear(status(0.95, "wait_estimate"), 0)
    told, urgent = station.operator()
    assert told.position.x == pytest.approx(0.0, abs=1e-3) and not urgent
    assert station.unreadable == 1 and station.commander.home == pytest.approx((0.0, 0.0, 0.0), abs=1e-3)
    station.status = link_pb2.Status(time_s=1.0, phase="returning")
    assert station.operator()[1]
    written = json.loads((tmp_path / "operator.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert written["on_map"] == pytest.approx([0.0, 0.0, 0.0], abs=1e-3)


def test_messages_wait_while_the_station_is_busy() -> None:
    port, sender = ChestPort(0), socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    address = ("127.0.0.1", port.socket.getsockname()[1])
    for i in range(30):
        sender.sendto(felt(float(i), 0.0), address)
    time.sleep(0.05)
    assert [chest_pb2.Chest.FromString(m).time_s for m in port.messages()] == [float(i) for i in range(30)]
    assert not list(port.messages())


def test_a_second_flight_starts_together_on_its_own_map() -> None:
    """The drone's software starts again while the station goes on, with an old map that has been corrected by half a metre."""
    station = Station()
    station.take_scan(None, 7)
    for seq in range(24):
        station.take_scan(seen(seq, 0.0), 7)
    aligner = station.mapper.aligner
    assert aligner
    aligner.__class__ = type("Drifted", (type(aligner),), {"correction": Correction(math.radians(2), (0.5, 0.0, 0.0))})
    station.hear(status(1.0, "wait_estimate"), 9)  # the new drone, in the dock
    station.feel(felt(1.0, 0.0))
    assert station.status is None and station.operator()[0] is None  # what it says means nothing on the old map
    station.take_scan(None, 9)
    station.hear(status(1.0, "wait_estimate"), 9)
    told, _ = station.operator()
    assert (told.position.x, told.yaw) == pytest.approx((0.0, 0.0), abs=1e-6)
    station.take_scan(seen(0, 0.0), 9)             # in the air
    station.feel(felt(1.05, 0.0))
    told, _ = station.operator()
    assert (told.position.x, told.yaw) == pytest.approx((0.0, 0.0), abs=1e-6) and station.mapper.scans == 1


def test_the_link_says_when_the_drone_has_started_again_behind_the_last_scans_of_before() -> None:
    link = Link("127.0.0.1", 9)
    link.stop.set()
    link.thread.join()

    class Packets:
        """A socket that has these packets waiting."""

        def __init__(self, *packets: bytes) -> None:
            self.packets = list(packets)

        def recv(self, _: int) -> bytes:
            return self.packets.pop(0)

    def packet(drone: int, seq: int | None = None) -> bytes:
        message = link_pb2.ToStation(drone=drone)
        if seq is None:
            message.status.phase = "wait_estimate"
        else:
            message.scan.seq = seq
        return bytes(message.SerializeToString())

    link.socket.close()
    link.socket = Packets(packet(7, 0), packet(7, 1), packet(9), packet(7, 2), packet(9, 0))  # type: ignore[assignment]
    for _ in range(5):
        link._take_in(1.0)
    got = [link.scans.get_nowait() for _ in range(link.scans.qsize())]
    assert [(scan.seq if scan else None, drone) for scan, drone in got] == [(None, 7), (0, 7), (1, 7), (None, 9), (0, 9)]


def test_a_station_that_starts_again_in_flight_finds_the_operator(tmp_path: Path) -> None:
    first = Station(tmp_path)
    first.take_scan(None, 7)
    first.feel(felt(0.0, 3.0))  # the frame of the operator's own tracker did not begin in the dock
    first.hear(status(0.0, "arming"), 7)
    first.operator()
    for i in range(1, 60):
        first.feel(felt(0.05 * i, 3.0 + 0.05 * i))
    first.hear(status(2.95, "going", next_step=6), 7)
    first.operator()

    for number, found in ((7, True), (8, False)):  # another drone's number: that was another flight
        second = Station(tmp_path)
        assert second.known and second.known.drone == 7
        second.take_scan(None, number)
        for i in range(100, 120):
            second.feel(felt(0.05 * i, 3.0 + 0.05 * i))
        second.hear(status(5.95, "going", next_step=6), number)
        second.operator()
        second.feel(felt(6.0, 9.0))
        told, _ = second.operator()
        assert (told is not None) == found
        if found:
            assert told.position.x == pytest.approx(6.0, abs=0.05) and told.sigma_m > 0.9 and told.first_step == 6
    (tmp_path / "operator_place.json").write_text("{ broken", encoding="utf-8")
    assert Station(tmp_path).known is None
