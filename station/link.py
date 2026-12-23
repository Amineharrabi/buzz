"""Reads what the drone sends (interfaces/link.proto), from the network or from the file a flight leaves behind."""

from __future__ import annotations

import socket
import struct
from collections.abc import Callable, Iterator
from pathlib import Path

import link_pb2
import numpy as np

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
    p, q = message.position, message.attitude
    return Scan(message.seq, message.time_s, (p.x, p.y, p.z), (q.w, q.x, q.y, q.z),
                np.frombuffer(message.depth, dtype=np.uint8).reshape(camera.height, camera.width))
