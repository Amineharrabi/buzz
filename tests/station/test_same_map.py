"""The check that a dropout on the radio leaves no trace on the map."""

from __future__ import annotations

import json
import struct
from pathlib import Path

import link_pb2
from scenes import scan_box

from eval.same_map import compare, draw
from station.mapping.layout import save_layout

ROOM = ((-2.0, -2.0, 0.0), (2.0, 2.0, 2.6))


def messages(count: int) -> list[link_pb2.Scan]:
    out = []
    for seq in range(count):
        scan = scan_box(seq, (0.0, 0.0, 1.0), 0.6 * seq, ROOM)
        message = link_pb2.Scan(seq=seq, time_s=scan.time_s, depth=scan.depth.tobytes())
        message.position.x, message.position.y, message.position.z = scan.position
        message.attitude.w, message.attitude.x, message.attitude.y, message.attitude.z = scan.attitude
        out.append(message)
    return out


def write_run(folder: Path, taken: int, arrived: int) -> None:
    frames = [link_pb2.ToStation(scan=m).SerializeToString() for m in messages(taken)]
    (folder / "link.bin").write_bytes(b"".join(struct.pack("<I", len(f)) + f for f in frames))
    save_layout(draw(messages(arrived)).layout, folder / "map.npz")
    (folder / "station_usage.json").write_text(json.dumps({"scans": arrived}), encoding="utf-8")


def test_the_same_scans_give_the_same_map(tmp_path: Path) -> None:
    write_run(tmp_path, taken=8, arrived=8)
    assert compare(tmp_path) == {"scans": 8, "arrived": 8, "cells_different": 0}


def test_missing_scans_are_noticed(tmp_path: Path) -> None:
    write_run(tmp_path, taken=8, arrived=3)
    result = compare(tmp_path)
    assert result["arrived"] == 3 and result["cells_different"] > 50
