"""Mapping: scans become points, points become storeys and walls, and only changes are sent on. Runs in the station image."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest
from scenes import CAMERA, scan_box

from station.mapping.layout import Cell, Layout, apply_changes, load_layout, save_layout
from station.mapping.mapper import Mapper, MapperConfig
from station.mapping.scan import CLEAR, SILENT, Scan, quantise, to_points



def look_around(mapper: Mapper, z: float, floor: float = 0.0) -> None:
    """Turn around in a room of 4 x 4 m."""
    room = ((-2.0, -2.0, floor), (2.0, 2.0, floor + 2.6))
    first = mapper.scans
    for i in range(12):
        mapper.add(scan_box(first + i, (0.1 * (i % 3), 0.0, z), i * math.pi / 4, room))


def test_pixels_survive_the_trip_through_one_byte() -> None:
    depth = np.array([[0.5, 3.21, np.nan, np.inf]])
    small = quantise(depth, 5.0)
    assert small[0, 2] == SILENT and small[0, 3] == CLEAR
    assert small[0, :2] * 0.02 == pytest.approx(depth[0, :2], abs=0.011)


def test_the_middle_of_the_picture_points_along_the_nose() -> None:
    depth = np.full((CAMERA.height, CAMERA.width), SILENT, dtype=np.uint8)
    depth[CAMERA.height // 2, CAMERA.width // 2] = 100  # 2 m
    yaw = math.pi / 2
    origin, hits, clear = to_points(Scan(0, 0.0, (1.0, 2.0, 1.0), (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)), depth), CAMERA)
    assert hits.shape == (1, 3) and len(clear) == depth.size - 1
    assert origin == pytest.approx([1.0, 2.05, 1.01])
    assert hits[0] == pytest.approx([1.0, 4.05, 1.01], abs=0.05)
    assert np.linalg.norm(clear - origin, axis=1) == pytest.approx(1.5)


def test_a_room_becomes_four_walls_around_free_space() -> None:
    mapper = Mapper()
    look_around(mapper, 1.0)
    assert mapper.refresh()
    assert [s.floor_z for s in mapper.layout.storeys] == pytest.approx([0.0], abs=0.06)
    cells, r, (x0, y0) = mapper.layout.storeys[0].cells, 0.1, mapper.layout.origin

    def at(x: float, y: float) -> int:
        return int(cells[math.floor((x - x0) / r + 1e-6), math.floor((y - y0) / r + 1e-6)])

    assert at(0.0, 1.0) == at(-1.0, -1.0) == Cell.FREE
    assert at(3.0, 0.0) == Cell.UNKNOWN
    walls = np.argwhere(cells == Cell.WALL) * r + r / 2 + [x0, y0]
    assert len(walls) > 120  # of about 160 around the room
    assert np.all(np.abs(np.abs(walls).max(axis=1) - 2.0) < 0.11)


def test_a_second_storey_is_found_once_enough_floor_was_seen() -> None:
    mapper = Mapper()
    look_around(mapper, 1.0)
    look_around(mapper, 3.8, floor=2.8)
    mapper.refresh()
    assert [s.floor_z for s in mapper.layout.storeys] == pytest.approx([0.0, 2.8], abs=0.11)


def test_a_missing_floor_is_drawn_as_a_hole() -> None:
    mapper = Mapper()
    look_around(mapper, 3.8, floor=2.8)
    x, y = (np.arange(4) + 5 - mapper.first[:2, None]).astype(int)
    before = mapper.state[x[0], y[0]].copy()
    assert before.any()
    floor = round(2.8 / 0.1) - int(mapper.first[2])
    mapper.state[np.ix_(x, y, range(floor - 8, floor + 3))] = 1  # free all the way down
    mapper.refresh()
    assert np.all(mapper.layout.storeys[-1].cells[np.ix_(x, y)] == Cell.HOLE)


def test_only_changes_are_sent_and_they_add_up() -> None:
    layout = Layout(0.1, (0.0, 0.0), (20, 30))
    rng = np.random.default_rng(1)
    first = rng.integers(0, 5, (20, 30)).astype(np.uint8)
    second = first.copy()
    second[3, 4:9] = (second[3, 4:9] + 1) % 5
    assert layout.update([(0.0, first)])
    received = apply_changes({}, json.loads(json.dumps(layout.changes_since(0))))
    assert np.array_equal(received[0], first)
    assert not layout.update([(0.0, first.copy())]) and layout.version == 1
    assert layout.update([(0.04, second), (2.8, first)])
    message = json.loads(json.dumps(layout.changes_since(1)))
    assert sum(count for _, count, _ in message["storeys"][0]["runs"]) == 5
    received = apply_changes(received, message)
    assert np.array_equal(received[0], second) and np.array_equal(received[1], first)


def test_a_storey_found_below_the_others_is_sent_whole() -> None:
    layout = Layout(0.1, (0.0, 0.0), (4, 4))
    ground, cellar = np.full((4, 4), Cell.FREE, dtype=np.uint8), np.full((4, 4), Cell.WALL, dtype=np.uint8)
    layout.update([(0.0, ground)])
    received = apply_changes({}, layout.changes_since(0))
    layout.update([(-2.8, cellar), (0.0, ground)])
    received = apply_changes(received, layout.changes_since(1))
    assert np.array_equal(received[1], cellar) and np.array_equal(received[0], ground)
    layout.update([(0.0, ground)])
    assert set(apply_changes(received, layout.changes_since(2))) == {0}


def test_a_saved_map_loads_as_it_was(tmp_path: Path) -> None:
    mapper = Mapper()
    look_around(mapper, 1.0)
    mapper.refresh()
    save_layout(mapper.layout, tmp_path / "map.npz")
    again = load_layout(tmp_path / "map.npz")
    assert again.version == mapper.layout.version and again.origin == mapper.layout.origin
    assert [(s.number, s.floor_z) for s in again.storeys] == [(s.number, s.floor_z) for s in mapper.layout.storeys]
    assert np.array_equal(again.storeys[0].cells, mapper.layout.storeys[0].cells)


def test_the_floor_is_found_below_a_dock_on_somebodys_chest() -> None:
    """The first maps of flights that started from the chest had their floor plan cut 1.4 m too high. Every room was drawn as one obstacle."""
    room = ((-3.0, -2.5, -1.42), (3.0, 2.5, 1.2))  # the operator is a little taller than the station was told
    mapper = Mapper(MapperConfig.from_dock(1.35))
    for i in range(24):
        mapper.add(scan_box(i, (0.0, 0.0, 0.0), i * math.pi / 6, room))
    mapper.refresh()
    (storey,) = mapper.layout.storeys
    assert storey.floor_z == pytest.approx(0.0, abs=0.12)
    x, y = np.round((np.array([1.0, 0.5]) - mapper.layout.origin) / mapper.layout.resolution).astype(int)
    assert Cell(storey.cells[x, y]) is Cell.FREE
