"""Speaks interfaces/link.proto: reads what the drone sends, from the network or a file, and writes requests to it."""

from __future__ import annotations

import socket
import struct
from collections.abc import Callable, Iterator
from pathlib import Path

import link_pb2
import numpy as np

from station.commander import Kind, Request
from station.mapping.scan import Camera, Scan

LARGEST = 1_000_000  # bytes. A longer message means the stream is broken


class BrokenStream(Exception):
    """The bytes cannot be messages."""


def messages(read: Callable[[int], bytes]) -> Iterator[link_pb2.ToStation]:
    """Cut a stream into messages, until it ends. read(n) returns up to n bytes, and nothing at the end."""

    def exactly(n: int) -> bytes | None:
        parts = []
        while n:
            part = read(n)
            if not part:
                return None
            parts.append(part)
            n -= len(part)
        return b"".join(parts)

    while (head := exactly(4)) is not None:
        size = struct.unpack("<I", head)[0]
        if size > LARGEST:
            raise BrokenStream(f"a message of {size} bytes")
        body = exactly(size)
        if body is None:
            return
        yield link_pb2.ToStation.FromString(body)


def from_file(path: Path) -> Iterator[link_pb2.ToStation]:
    with path.open("rb") as file:
        yield from messages(file.read)


def from_socket(connection: socket.socket) -> Iterator[link_pb2.ToStation]:
    yield from messages(connection.recv)


def to_scan(message: link_pb2.Scan, camera: Camera) -> Scan:
    if len(message.depth) != camera.width * camera.height:
        raise BrokenStream(f"a picture of {len(message.depth)} pixels")
    p, q, own = message.position, message.attitude, message.own_map
    return Scan(message.seq, message.time_s, (p.x, p.y, p.z), (q.w, q.x, q.y, q.z),
                np.frombuffer(message.depth, dtype=np.uint8).reshape(camera.height, camera.width), message.drift_m,
                (own.x, own.y, own.z) if message.HasField("own_map") else None)


def pack(request: Request) -> bytes:
    """A request as it goes over the link, with its length in front."""
    message = link_pb2.ToDrone()
    out = message.request
    out.id, out.kind = request.id, link_pb2.Request.Kind.Value(request.kind.name)
    if request.goal is not None:
        out.goal.x, out.goal.y, out.goal.z = request.goal
    if request.yaw is not None:
        out.yaw = request.yaw
    body = message.SerializeToString()
    return struct.pack("<I", len(body)) + body


HEARTBEAT = pack(Request(0, Kind.HEARTBEAT))
