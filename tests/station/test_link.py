"""The station's end of the radio link: cutting the stream into messages, and coping with reconnects."""

from __future__ import annotations

import io
import json
import socket
import struct
import threading
from pathlib import Path

import link_pb2
import numpy as np
import pytest
from scenes import CAMERA, scan_box

from station.commander import Kind, Request
from station.link import HEARTBEAT, BrokenStream, from_file, messages, pack, to_scan
from station.mapping.layout import load_layout
from station.serve import Station, listen

ROOM = ((-2.0, -2.0, 0.0), (2.0, 2.0, 2.6))


def scan_message(seq: int) -> bytes:
    scan = scan_box(seq, (0.0, 0.0, 1.0), 0.6 * seq, ROOM)
    out = link_pb2.ToStation()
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


def test_a_reconnect_neither_loses_nor_repeats_a_scan(tmp_path: Path) -> None:
    """The drone offers all scans again to every new connection, as its LinkServer does."""
    frames = [scan_message(i) for i in range(8)]
    server = socket.create_server(("127.0.0.1", 0))
    stop, station = threading.Event(), Station(tmp_path)
    listener = threading.Thread(target=listen, args=(station, "127.0.0.1", server.getsockname()[1], stop))
    listener.start()
    first, _ = server.accept()
    first.sendall(b"".join(frames[:5]) + frames[5][:100])  # the link breaks in the middle of a message
    first.close()
    second, _ = server.accept()
    second.sendall(b"".join(frames))
    second.close()
    server.settimeout(10)
    server.accept()[0].close()  # it asks for a third connection once it has read the second to its end
    stop.set()
    listener.join()
    server.close()
    station.finish()
    assert [json.loads(line)["seq"] for line in (tmp_path / "station.jsonl").read_text().splitlines()] == list(range(8))
    assert len(load_layout(tmp_path / "map.npz").storeys) == 1
    assert json.loads((tmp_path / "station_usage.json").read_text())["scans"] == 8


def test_a_request_keeps_its_meaning_on_the_way() -> None:
    body = pack(Request(7, Kind.GO_TO, (1.0, -2.0, 0.5), 0.0))
    assert struct.unpack("<I", body[:4])[0] == len(body) - 4
    request = link_pb2.ToDrone.FromString(body[4:]).request
    assert (request.id, request.kind, request.goal.y, request.HasField("yaw")) == (7, link_pb2.Request.GO_TO, -2.0, True)
    assert not link_pb2.ToDrone.FromString(pack(Request(8, Kind.GO_HOME))[4:]).request.HasField("yaw")
    assert len(HEARTBEAT) < 10
    for kind in Kind:  # the names on both sides must match, or a RECALL becomes something else
        assert link_pb2.ToDrone.FromString(pack(Request(1, kind))[4:]).request.kind == link_pb2.Request.Kind.Value(kind.name)


def test_the_station_is_heard_all_the_time_and_recalls_the_drone(tmp_path: Path) -> None:
    server = socket.create_server(("127.0.0.1", 0))
    stop, station = threading.Event(), Station(tmp_path)
    listener = threading.Thread(target=listen, args=(station, "127.0.0.1", server.getsockname()[1], stop))
    listener.start()
    drone, _ = server.accept()
    drone.settimeout(5.0)
    drone.sendall(status_message("going"))

    def heard() -> link_pb2.Request:
        size = struct.unpack("<I", drone.recv(4, socket.MSG_WAITALL))[0]
        return link_pb2.ToDrone.FromString(drone.recv(size, socket.MSG_WAITALL)).request

    assert [heard().kind for _ in range(3)] == [link_pb2.Request.HEARTBEAT] * 3
    station.commander.recall()
    while (request := heard()).kind == link_pb2.Request.HEARTBEAT:
        pass
    assert request.kind == link_pb2.Request.GO_HOME and request.id == 1
    drone.sendall(status_message("returning", request.id, "asked"))
    assert [heard().kind for _ in range(4)] == [link_pb2.Request.HEARTBEAT] * 4  # it does not repeat itself
    stop.set()
    listener.join()
    drone.close()
    server.close()
    assert json.loads((tmp_path / "requests.jsonl").read_text().splitlines()[0])["kind"] == "go_home"
