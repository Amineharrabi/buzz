"""Speaks interfaces/link.proto: reads the drone's messages, from a packet or a recorded file, and writes requests."""

from __future__ import annotations

import struct
import zlib
from collections.abc import Callable, Iterator
from pathlib import Path

import link_pb2
import numpy as np

from station.commander import Request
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


def unpacked(message: link_pb2.Scan, camera: Camera) -> np.ndarray:
    """The pixels of a picture, however it was sent."""
    if not message.packed:
        return np.frombuffer(message.depth, dtype=np.uint8)
    unzip = zlib.decompressobj()
    try:
        raw = unzip.decompress(message.packed, camera.width * camera.height + 1)
    except zlib.error as error:
        raise BrokenStream("a picture that cannot be unpacked") from error
    steps = np.frombuffer(raw, dtype=np.uint8)
    if steps.size != camera.width * camera.height:
        return steps
    return np.cumsum(steps.reshape(camera.height, camera.width), axis=1, dtype=np.uint8).ravel()


def to_scan(message: link_pb2.Scan, camera: Camera) -> Scan:
    depth = unpacked(message, camera)
    if depth.size != camera.width * camera.height:
        raise BrokenStream(f"a picture of {depth.size} pixels")
    p, q, own = message.position, message.attitude, message.own_map
    return Scan(message.seq, message.time_s, (p.x, p.y, p.z), (q.w, q.x, q.y, q.z),
                depth.reshape(camera.height, camera.width), message.drift_m,
                (own.x, own.y, own.z) if message.HasField("own_map") else None, message.warm)


def fill(out: link_pb2.Request, request: Request) -> None:
    """Write a request into a message for the drone."""
    out.id, out.kind = request.id, link_pb2.Request.Kind.Value(request.kind.name)
    if request.goal is not None:
        out.goal.x, out.goal.y, out.goal.z = request.goal
    if request.yaw is not None:
        out.yaw = request.yaw
