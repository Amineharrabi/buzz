"""The damaged-building generator: valid, varied, repeatable and flyable."""

from __future__ import annotations

import json
import math
import random
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from sim.worldgen.floorplan import DOOR_WIDTH, GRID, Cut, Wall, make_plan, solid_pieces
from sim.worldgen.generate import MIN_LEVEL_REACH, MIN_REACH, World, folder_hash, make_world, write_world
from sim.worldgen.mesh import Mesh, add_box, add_rod
from sim.worldgen.metadata import load_scene
from sim.worldgen.params import WorldParams, sample
from sim.worldgen.scene import Rect, Scene, Solid
from sim.worldgen.textures import weathered
from sim.worldgen.voxels import distance_to, reach

HAZARDS = ("broken_wall", "collapsed_floor", "dark_room", "dust", "glass", "mirror", "missing_door", "open_door",
           "plain_room", "rebar", "rubble_pile", "smoke", "stairs", "wire")


@pytest.fixture(scope="module")
def worlds() -> list[World]:
    return [make_world(sample(seed)) for seed in range(24)]


def test_drone_can_reach_enough_of_every_world(worlds: list[World]) -> None:
    for world in worlds:
        assert world.reach.share >= MIN_REACH, world.params.seed
        assert min(world.reach.per_level) >= MIN_LEVEL_REACH, world.params.seed


@pytest.mark.parametrize("hazard", HAZARDS)
def test_every_hazard_appears_in_at_least_five_worlds(worlds: list[World], hazard: str) -> None:
    assert sum(world.scene.counts.get(hazard, 0) > 0 for world in worlds) >= 5


def test_worlds_cover_one_to_three_levels(worlds: list[World]) -> None:
    assert {world.scene.levels for world in worlds} == {1, 2, 3}


def test_no_wall_crosses_a_stair_opening(worlds: list[World]) -> None:
    """Walls may run along the edge of an opening, but not through it, on the floor below or above."""
    checked = 0
    for world in worlds:
        for level in range(world.scene.levels - 1):
            treads = [x for x in world.scene.solids if x.kind == "stair" and x.level == level]
            x0, x1 = min(t.centre[0] - t.size[0] / 2 for t in treads), max(t.centre[0] + t.size[0] / 2 for t in treads)
            y0, y1 = min(t.centre[1] - t.size[1] / 2 for t in treads), max(t.centre[1] + t.size[1] / 2 for t in treads)
            for wall in (x for x in world.scene.solids if x.kind == "wall" and x.level in (level, level + 1)):
                overlap_x = min(x1, wall.centre[0] + wall.size[0] / 2) - max(x0, wall.centre[0] - wall.size[0] / 2)
                overlap_y = min(y1, wall.centre[1] + wall.size[1] / 2) - max(y0, wall.centre[1] - wall.size[1] / 2)
                assert min(overlap_x, overlap_y) < 0.03, (world.params.seed, wall)
                checked += 1
    assert checked > 100


def test_rubble_never_floats_over_an_opening(worlds: list[World]) -> None:
    for world in worlds:
        for item in (x for x in world.scene.solids if x.kind == "rubble" and x.level > 0):
            slabs = (x for x in world.scene.solids if x.kind == "slab" and x.level == item.level - 1)
            assert any(abs(item.centre[0] - b.centre[0]) <= b.size[0] / 2 and abs(item.centre[1] - b.centre[1]) <= b.size[1] / 2
                       for b in slabs), (world.params.seed, item)


def test_same_seed_gives_identical_files(tmp_path: Path) -> None:
    hashes = [folder_hash(write_world(make_world(sample(7)), tmp_path / name)[0]) for name in ("a", "b")]
    other = folder_hash(write_world(make_world(sample(8)), tmp_path / "a")[0])
    assert hashes[0] == hashes[1] != other


def test_metadata_round_trip(tmp_path: Path, worlds: list[World]) -> None:
    folder, _ = write_world(worlds[4], tmp_path)
    assert load_scene(folder / "meta.json") == worlds[4].scene
    data = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    (folder / "meta.json").write_text(json.dumps(data | {"schema_version": 99}), encoding="utf-8")
    with pytest.raises(ValueError, match="schema version 99"):
        load_scene(folder / "meta.json")


@pytest.mark.parametrize("change", [{"width": 3.0}, {"depth": 8.2}, {"levels": 0}, {"level_height": 9.0}, {"window_chance": 1.5}, {"mirrors": -1}])
def test_impossible_settings_are_refused(change: dict[str, float]) -> None:
    with pytest.raises(ValueError):
        replace(WorldParams(seed=1), **change).validate()


def test_rooms_fill_the_footprint_and_are_connected() -> None:
    footprint = Rect(0, 0, 12, 9)
    for seed in range(30):
        plan = make_plan(random.Random(seed), footprint, 12.0, 0.0)
        assert sum(r.width * r.depth for r in plan.rooms) == pytest.approx(12 * 9)
        doors = sum(c.kind == "doorway" for w in plan.walls for c in w.cuts)
        assert doors >= len(plan.rooms) - 1


def test_wall_pieces_leave_exactly_the_cuts_open() -> None:
    wall = Wall("x", 0.0, 0.0, 5.0, False, [Cut(1.0, 1.9, 0.0, 2.05, "doorway"), Cut(3.0, 3.5, 0.9, 1.5, "hole"), Cut(3.5, 4.0, 0.7, 1.6, "hole")])
    pieces = solid_pieces(wall, 2.6)
    area = sum((a1 - a0) * (z1 - z0) for a0, a1, z0, z1 in pieces)
    assert area == pytest.approx(5 * 2.6 - 0.9 * 2.05 - 0.5 * 0.6 - 0.5 * 0.9)
    assert min(a1 - a0 for a0, a1, _, _ in pieces) > 0.01


def _box_room(door: float) -> Scene:
    """A 4 x 4 m room whose front wall has a gap of the given width."""
    side = (4 - door) / 2
    walls = [((0, 2, 1.3), (0.1, 4, 2.6)), ((4, 2, 1.3), (0.1, 4, 2.6)), ((2, 4, 1.3), (4, 0.1, 2.6))]
    walls += [((side / 2, 0, 1.3), (side, 0.1, 2.6)), ((4 - side / 2, 0, 1.3), (side, 0.1, 2.6))]
    return Scene(0, 4, 4, 1, 2.6, (2.0, -1.5, 1.35), math.pi / 2, 0.3, 0.0, solids=[Solid("wall", "box", c, s, "wall") for c, s in walls])


@pytest.mark.parametrize(("gap", "share"), [(DOOR_WIDTH, 1.0), (0.4, 1.0), (0.1, 0.0)])
def test_flood_fill_only_enters_gaps_the_drone_fits_through(gap: float, share: float) -> None:
    assert reach(_box_room(gap)).share == pytest.approx(share, abs=0.02)


def test_a_wire_blocks_only_the_space_around_it() -> None:
    wire = Solid("wire", "cylinder", (0, 0, 1), (0.004, 0.004, 2.0), "metal")
    assert distance_to(wire, np.array([[0.102, 0, 1.0], [0, 0, 2.5], [0, 0, 1.0]])) == pytest.approx([0.1, 0.5, 0.0])


def test_solids_must_have_volume() -> None:
    with pytest.raises(ValueError, match="at least 1 mm"):
        Solid("wall", "box", (0, 0, 0), (1.0, 1e-5, 1.0), "wall")


def test_mesh_faces_point_outward() -> None:
    mesh = Mesh()
    add_box(mesh, Solid("rubble", "box", (1, 2, 3), (0.4, 0.6, 0.8), "concrete", (0.3, -0.4, 1.1)), 0)
    add_rod(mesh, Solid("wire", "cylinder", (1, 2, 3), (0.2, 0.2, 1.0), "metal", (0.3, -0.4, 1.1)))
    points = np.array([[float(v) for v in line.split()[1:]] for line in mesh.vertices])
    normals = np.array([[float(v) for v in line.split()[1:]] for line in mesh.normals])
    for face in mesh.faces:
        corners = [part.split("/") for part in face.split()[1:]]
        a, b, c = (points[int(k[0]) - 1] for k in corners)
        normal = normals[int(corners[0][2]) - 1]
        assert np.dot(np.cross(b - a, c - a), normal) > 0
        assert np.dot((a + b + c) / 3 - np.array([1, 2, 3]), normal) > 0


def test_texture_contrast_is_what_was_asked_for() -> None:
    grey = np.frombuffer(weathered(128, (128, 128, 128), 14, 0, 1), dtype=np.uint8).reshape(-1, 3)[:, 0]
    assert 10 < grey.std() < 18
    assert np.frombuffer(weathered(128, (128, 128, 128), 1, 0, 1), dtype=np.uint8).std() < 2


def test_rooms_sit_on_the_grid() -> None:
    plan = make_plan(random.Random(3), Rect(0, 0, 10.5, 8), 12.0, 0.3)
    assert all((v / GRID) % 1 == 0 for r in plan.rooms for v in (r.x0, r.y0, r.x1, r.y1))
