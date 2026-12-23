"""Worlds must be reproducible, and the PNG writer must produce valid images."""

from __future__ import annotations

import hashlib
import struct
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

import pytest

from sim.worldgen.empty_room import generate, world_sdf
from sim.worldgen.png import encode_rgb
from sim.worldgen.textures import speckled


def _digest(folder: Path) -> str:
    h = hashlib.sha256()
    for path in sorted(p for p in folder.rglob("*") if p.is_file()):
        h.update(path.relative_to(folder).as_posix().encode() + path.read_bytes())
    return h.hexdigest()


def test_same_seed_gives_identical_files(tmp_path: Path) -> None:
    for name in ("a", "b"):
        generate(tmp_path / name, seed=3)
    assert _digest(tmp_path / "a") == _digest(tmp_path / "b")


def test_different_seeds_give_different_textures() -> None:
    assert speckled(32, (100, 100, 100), 50, 20, seed=1) != speckled(32, (100, 100, 100), 50, 20, seed=2)


def test_zero_contrast_is_a_plain_wall() -> None:
    assert set(speckled(16, (90, 80, 70), 0, 50, seed=1)) == {90, 80, 70}


def test_png_round_trip() -> None:
    pixels = bytes(range(2 * 3 * 3))
    data = encode_rgb(2, 3, pixels)
    assert data.startswith(b"\x89PNG\r\n\x1a\n")
    assert struct.unpack(">II", data[16:24]) == (2, 3)
    start = data.index(b"IDAT")
    size = struct.unpack(">I", data[start - 4 : start])[0]
    raw = zlib.decompress(data[start + 4 : start + 4 + size])
    assert b"".join(raw[r * 7 + 1 : r * 7 + 7] for r in range(3)) == pixels


def test_png_rejects_wrong_size() -> None:
    with pytest.raises(ValueError):
        encode_rgb(2, 2, b"\x00")


def test_floor_is_at_zero_and_room_is_closed() -> None:
    world = ET.fromstring(world_sdf(6, 5, 2.6, 0.004)).find("world")
    assert world is not None
    models = {m.get("name"): m for m in world.findall("model")}
    assert set(models) == {"floor", "ceiling", "wall_n", "wall_s", "wall_e", "wall_w"}
    pose = [float(v) for v in models["floor"].findtext("pose", "").split()]
    thickness = float(models["floor"].findtext(".//size", "").split()[2])
    assert pose[2] + thickness / 2 == pytest.approx(0.0)


def test_step_sets_update_rate() -> None:
    assert "<real_time_update_rate>500<" in world_sdf(6, 5, 2.6, 0.002)
