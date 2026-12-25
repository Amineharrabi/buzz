"""The station's end of the radio link on a real socket, and what its messages look like."""

from __future__ import annotations

import io
import json
import socket
import struct
import threading
import time
import zlib
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import link_pb2
import numpy as np
import pytest
from scenes import CAMERA, scan_box

from station.commander import Kind, Request
from station.link import BrokenStream, fill, from_file, messages, to_scan
from station.mapping.layout import load_layout
from station.serve import Link, Station, work

ROOM = ((-2.0, -2.0, 0.0), (2.0, 2.0, 2.6))


def scan_message(seq: int, drone: int = 0) -> bytes:
    scan = scan_box(seq, (0.0, 0.0, 1.0), 0.6 * seq, ROOM)
    out = link_pb2.ToStation(drone=drone)
    out.scan.seq, out.scan.time_s, out.scan.depth = seq, scan.time_s, scan.depth.tobytes()
    out.scan.position.x, out.scan.position.y, out.scan.position.z = scan.position
    out.scan.attitude.w, out.scan.attitude.x, out.scan.attitude.y, out.scan.attitude.z = scan.attitude
    body = out.SerializeToString()
    return struct.pack("<I", len(body)) + body


def status_message(phase: str, request_id: int = 0, home_cause: str = "none") -> bytes:
    out = link_pb2.ToStation()
    out.status.phase, out.status.request_id, out.status.accepted, out.status.home_cause = phase, request_id, True, home_cause
    body = out.SerializeToString()
    return struct.pack("<I", len(body)) + body


def test_messages_survive_being_cut_into_pieces(tmp_path: Path) -> None:
    data = scan_message(0) + status_message("going") + scan_message(1)
    stream = io.BytesIO(data)
    got = list(messages(lambda n: stream.read(min(n, 7))))
    assert [m.WhichOneof("what") for m in got] == ["scan", "status", "scan"]
    scan = to_scan(got[2].scan, CAMERA)
    assert scan.seq == 1 and np.array_equal(scan.depth, scan_box(1, (0.0, 0.0, 1.0), 0.6, ROOM).depth)
    (tmp_path / "link.bin").write_bytes(data[:-5])  # the drone was switched off while writing
    assert len(list(from_file(tmp_path / "link.bin"))) == 2


def test_nonsense_is_refused() -> None:
    with pytest.raises(BrokenStream):
        list(messages(io.BytesIO(b"\xff" * 64).read))
    small = link_pb2.Scan(depth=b"123")
    with pytest.raises(BrokenStream):
        to_scan(small, CAMERA)


def test_a_packed_picture_is_the_same_picture() -> None:
    scan = scan_box(1, (0.0, 0.0, 1.0), 0.6, ROOM)
    steps = np.diff(scan.depth.astype(np.int16), axis=1, prepend=0).astype(np.uint8)
    message = link_pb2.Scan(seq=1, packed=zlib.compress(steps.tobytes(), 9))
    assert np.array_equal(to_scan(message, CAMERA).depth, scan.depth)
    assert len(message.SerializeToString()) < 1400  # one packet


@pytest.mark.parametrize("packed", [b"nonsense", zlib.compress(b"too short"), zlib.compress(bytes(10_000_000))])
def test_a_broken_picture_is_skipped(packed: bytes) -> None:
    with pytest.raises(BrokenStream):
        to_scan(link_pb2.Scan(packed=packed), CAMERA)
    station = Station()
    station.take_scan(link_pb2.Scan(packed=packed))
    assert station.unreadable == 1 and station.mapper.scans == 0


def test_a_request_keeps_its_meaning_on_the_way() -> None:
    def sent(request: Request) -> link_pb2.Request:
        out = link_pb2.Request()
        fill(out, request)
        return link_pb2.Request.FromString(out.SerializeToString())

    request = sent(Request(7, Kind.GO_TO, (1.0, -2.0, 0.5), 0.0))
    assert (request.id, request.kind, request.goal.y, request.HasField("yaw")) == (7, link_pb2.Request.GO_TO, -2.0, True)
    assert not sent(Request(8, Kind.GO_HOME)).HasField("yaw")
    for kind in Kind:  # the names on both sides must match, or a RECALL becomes something else
        assert sent(Request(1, kind)).kind == link_pb2.Request.Kind.Value(kind.name)


class Drone:
    """The drone's end on a real socket. Loses every third packet, in both directions."""

    def __init__(self) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", 0))
        self.socket.settimeout(5.0)
        self.station: tuple[str, int] | None = None
        self.count = 0

    def _lost(self) -> bool:
        self.count += 1
        return self.count % 3 == 0

    def hear(self) -> link_pb2.ToDrone:
        while True:
            packet, self.station = self.socket.recvfrom(65535)
            if not self._lost():
                return link_pb2.ToDrone.FromString(packet)

    def say(self, message: bytes) -> None:
        if not self._lost():
            self.socket.sendto(message[4:], self.station)


@contextmanager
def flying(folder: Path) -> Iterator[tuple[Station, Drone]]:
    drone, stop, station = Drone(), threading.Event(), Station(folder)
    link = Link("127.0.0.1", drone.socket.getsockname()[1])
    worker = threading.Thread(target=work, args=(station, link, stop))
    worker.start()
    try:
        yield station, drone
    finally:
        stop.set()
        worker.join()
        link.close()
        station.finish()
        drone.socket.close()


def test_every_scan_arrives_once_although_packets_get_lost(tmp_path: Path) -> None:
    with flying(tmp_path) as (_, drone):
        have = drone.hear().have
        while have.next < 8:
            for seq in range(have.next, 8):
                drone.say(scan_message(seq))
            have = drone.hear().have
    assert [json.loads(line)["seq"] for line in (tmp_path / "station.jsonl").read_text().splitlines()] == list(range(8))
    assert len(load_layout(tmp_path / "map.npz").storeys) == 1
    assert json.loads((tmp_path / "station_usage.json").read_text())["scans"] == 8


def test_recall_does_not_wait_for_the_map(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    taken: list[int] = []

    def slowly(self: Station, message: link_pb2.Scan, _drone: int = 0) -> None:
        time.sleep(0.1)  # as long as a map update takes on a smaller computer
        taken.append(message.seq)

    monkeypatch.setattr(Station, "take_scan", slowly)
    with flying(tmp_path) as (station, drone):
        have = drone.hear().have
        while have.next < 40:  # everything from a gap arrives at once
            for seq in range(have.next, 40):
                drone.say(scan_message(seq))
            have = drone.hear().have
        station.commander.recall()
        started = time.monotonic()
        while not drone.hear().HasField("request"):
            pass
        assert time.monotonic() - started < 1.0 and len(taken) < 30
        for _ in range(2):
            drone.say(status_message("returning", station.commander._last_id, "asked"))


def test_a_new_flight_gets_a_new_map(tmp_path: Path) -> None:
    station = Station(tmp_path)
    for drone, scans in ((7, 3), (8, 2)):
        for seq in range(scans):
            station.take_scan(link_pb2.ToStation.FromString(scan_message(seq, drone)[4:]).scan, drone)
    station.finish()
    assert station.mapper.scans == 2
    assert sorted(p.name for p in tmp_path.glob("map*.npz")) == ["map-00000007.npz", "map.npz"]


def test_recall_is_repeated_until_the_drone_answers(tmp_path: Path) -> None:
    with flying(tmp_path) as (station, drone):
        assert not drone.hear().HasField("request")
        station.commander.recall()  # before the drone has ever been heard
        while not (heard := drone.hear()).HasField("request"):
            pass
        assert heard.request.kind == link_pb2.Request.GO_HOME
        assert drone.hear().request.id == heard.request.id
        for _ in range(2):  # one of them gets lost
            drone.say(status_message("returning", heard.request.id, "asked"))
        until = time.monotonic() + 0.4
        while time.monotonic() < until:
            drone.hear()  # may still be on its way
        assert not any(drone.hear().HasField("request") for _ in range(3))
