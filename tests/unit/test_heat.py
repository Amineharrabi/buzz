"""Warm things must be there in every building, must be possible to see and to fly past, and must change nothing else."""

from __future__ import annotations

import json
import math
from collections import Counter
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from sim.sensors.raycast import SceneRays
from sim.worldgen.building import Builder
from sim.worldgen.floorplan import Cut, FloorPlan, Wall
from sim.worldgen.generate import MIN_LEVEL_REACH, MIN_REACH, World, make_world, write_world
from sim.worldgen.heat import HeatRules, place_heat
from sim.worldgen.metadata import load_scene
from sim.worldgen.params import sample
from sim.worldgen.scene import Heat, Rect, Room, Scene, Solid
from sim.worldgen.voxels import Reach, reach

SUN = "sun_patch"


@pytest.fixture(scope="module")
def worlds() -> list[World]:
    return [make_world(sample(seed)) for seed in range(24)]


@pytest.fixture(scope="module")
def before(worlds: list[World]) -> list[Builder]:
    """The same buildings, straight from the builder that knows nothing about heat."""
    builders = [Builder(world.params, world.attempt) for world in worlds]
    for builder in builders:
        builder.build()
    return builders


def _standing(scene: Scene) -> list[Heat]:
    return [h for h in scene.heat if h.kind != SUN]


def _gap(heat: Heat, low: tuple[float, float], high: tuple[float, float]) -> float:
    """Distance on the floor plan between a warm box and a rectangle."""
    apart = [max(low[k] - heat.centre[k] - heat.size[k] / 2, heat.centre[k] - heat.size[k] / 2 - high[k], 0.0) for k in (0, 1)]
    return math.hypot(*apart)


def _backs(scene: Scene, heat: Heat) -> list[tuple[np.ndarray, np.ndarray]]:
    """The four ways away from a warm box: a point in the middle of that side, and the direction."""
    out = []
    for axis, sign in ((0, -1), (0, 1), (1, -1), (1, 1)):
        way = np.zeros(3)
        way[axis] = sign
        out.append((np.array(heat.centre) + way * heat.size[axis] / 2, way))
    return out


def test_the_same_seed_gives_the_same_heat(worlds: list[World]) -> None:
    assert make_world(sample(7)).scene.heat == worlds[7].scene.heat
    assert len({tuple(world.scene.heat) for world in worlds}) == len(worlds)


def test_the_rest_of_every_building_stays_as_it_was(worlds: list[World], before: list[Builder]) -> None:
    for world, builder in zip(worlds, before, strict=True):
        old, new = builder.scene, world.scene
        added = new.solids[len(old.solids):]
        assert replace(new, solids=new.solids[:len(old.solids)], heat=[]) == old, world.params.seed
        assert [(s.kind, s.centre, s.size, s.level) for s in added] == [(h.kind, h.centre, h.size, h.level) for h in _standing(new)]


def test_the_drone_reaches_as_much_as_before(worlds: list[World], before: list[Builder]) -> None:
    for world, builder in zip(worlds, before, strict=True):
        without, now = reach(builder.scene), reach(world.scene)
        assert now.share >= MIN_REACH and min(now.per_level) >= MIN_LEVEL_REACH, world.params.seed
        assert now.per_level == without.per_level == world.reach.per_level, world.params.seed
        assert all(np.array_equal(a, b) for a, b in zip(now.columns, without.columns, strict=True)), world.params.seed


def test_every_building_has_a_few_and_all_kinds_are_common(worlds: list[World]) -> None:
    for world in worlds:
        assert 2 <= len(world.scene.heat) <= 5, world.params.seed
        assert _standing(world.scene), world.params.seed  # something that has to be found
    common = Counter(kind for world in worlds for kind in {h.kind for h in world.scene.heat})
    assert set(common) == {"ember", "warm_body", "machine", SUN} and min(common.values()) >= 5


def test_it_stands_on_the_floor_with_its_back_to_a_wall(worlds: list[World]) -> None:
    for world in worlds:
        rays = SceneRays(world.scene)
        for heat in _standing(world.scene):
            assert heat.centre[2] - heat.size[2] / 2 == pytest.approx(heat.level * world.scene.level_height, abs=1e-3)
            for dx in (-0.45, 0.45):
                for dy in (-0.45, 0.45):  # just below its corners there is a floor
                    corner = np.array([heat.centre[0] + dx * heat.size[0], heat.centre[1] + dy * heat.size[1], heat.level * world.scene.level_height + 0.05])
                    skip = (*{s.material for s in world.scene.solids if s.kind == heat.kind},)
                    assert rays.cast(corner, np.array([[0.0, 0.0, -1.0]]), 0.3, skip).distance[0] == pytest.approx(0.05, abs=1e-3), (world.params.seed, heat)
            gaps = [rays.cast(start - 0.01 * way, way[None, :], 5.0).distance[0] for start, way in _backs(world.scene, heat)]
            assert min(gaps) < 0.02, (world.params.seed, heat)


def test_there_is_always_a_wide_way_past(worlds: list[World]) -> None:
    """Looking away from the wall behind it, nothing comes within a metre: neither at its feet nor at the height of the drone."""
    checked = 0
    for world in worlds:
        rays = SceneRays(world.scene)
        for heat in _standing(world.scene):
            floor = heat.level * world.scene.level_height
            behind, away = min(_backs(world.scene, heat), key=lambda back: rays.cast(back[0] - 0.01 * back[1], back[1][None, :], 5.0).distance[0])
            along = np.array([-away[1], away[0], 0.0])
            for sideways in (-0.45, 0.0, 0.45):
                for height in (0.05, 0.3, 1.2, 1.8):
                    start = behind - 0.03 * away + sideways * along * float(np.abs(along[:2]) @ np.array(heat.size[:2]))
                    start[2] = floor + height
                    inside = height < heat.size[2]
                    front = start - away * (float(np.abs(away[:2]) @ np.array(heat.size[:2])) if inside else 0.0)
                    assert rays.cast(front, -away[None, :], 5.0).distance[0] > 0.95, (world.params.seed, heat, height)
                    checked += 1
    assert checked > 500


def test_doorways_stairs_and_the_start_stay_free(worlds: list[World], before: list[Builder]) -> None:
    ways = 0
    for world, builder in zip(worlds, before, strict=True):
        for heat in _standing(world.scene):
            room = next(r.rect for r in world.scene.rooms if r.level == heat.level and r.rect.contains(Rect(*heat.centre[:2], *heat.centre[:2])))
            for wall in builder.plans[heat.level].walls:
                for cut in (c for c in wall.cuts if c.kind in ("doorway", "entrance", "broken_wall")):
                    low, high = ((cut.a0, wall.offset), (cut.a1, wall.offset)) if wall.axis == "x" else ((wall.offset, cut.a0), (wall.offset, cut.a1))
                    if room.x0 <= high[0] and low[0] <= room.x1 and room.y0 <= high[1] and low[1] <= room.y1:  # it opens into this room
                        assert _gap(heat, low, high) > 0.9, (world.params.seed, heat, cut)
                        ways += 1
            for tread in (s for s in world.scene.solids if s.kind == "stair" and s.level in (heat.level, heat.level - 1)):
                half = np.array(tread.size[:2]) / 2
                low, high = np.array(tread.centre[:2]) - half, np.array(tread.centre[:2]) + half
                same_room = room.x0 <= tread.centre[0] <= room.x1 and room.y0 <= tread.centre[1] <= room.y1
                assert not same_room or _gap(heat, tuple(low), tuple(high)) > 0.9, (world.params.seed, heat)
            assert math.dist(heat.centre[:2], world.scene.start[:2]) > 1.5
    assert ways > 50


def test_a_wall_in_the_sun_is_a_whole_wall_and_nothing_solid(worlds: list[World]) -> None:
    for world in worlds:
        patches = [h for h in world.scene.heat if h.kind == SUN]
        assert len(patches) <= 1 and not any(s.kind == SUN for s in world.scene.solids)
        for patch in patches:
            thin = 0 if patch.size[0] < patch.size[1] else 1
            wall = [s for s in world.scene.solids if s.kind == "wall" and s.level == patch.level]
            for a in (-0.49, 0.0, 0.49):
                for b in (-0.49, 0.0, 0.49):
                    point = np.array(patch.centre)
                    point[1 - thin] += a * patch.size[1 - thin]
                    point[2] += b * patch.size[2]
                    faces = [abs(abs(point[thin] - s.centre[thin]) - s.size[thin] / 2) for s in wall
                             if all(abs(point[k] - s.centre[k]) <= s.size[k] / 2 + 1e-6 for k in (1 - thin, 2))]
                    assert faces and min(faces) < 1e-3, (world.params.seed, patch)


def _empty_floor(depth: float, *doors: Cut) -> tuple[Scene, list[FloorPlan], Reach]:
    """One room, 8 m long, all of which can be reached."""
    scene = Scene(5, 8.0, depth, 1, 2.8, (1.0, -1.5, 1.35), math.pi / 2, 0.3, 0.0, rooms=[Room(0, Rect(0, 0, 8.0, depth), 1.0, True)])
    walls = [Wall("x", 0.0, 0.0, 8.0, True, list(doors)), Wall("x", depth, 0.0, 8.0, True, list(doors)), Wall("y", 0.0, 0.0, depth, True), Wall("y", 8.0, 0.0, depth, True)]
    return scene, [FloorPlan([scene.rooms[0].rect], walls)], Reach(1.0, (1.0,), [np.ones((80, round(depth * 10)), dtype=bool)])


def test_nothing_stands_where_less_than_a_metre_would_be_left() -> None:
    corridor, plans, reached = _empty_floor(1.4)
    closed = Cut(0.0, 1.4, 0.0, 2.0, "doorway")  # both ends of the corridor are ways through
    for end in plans[0].walls[2:]:
        end.cuts.append(closed)
    place_heat(corridor, plans, reached, HeatRules(sunny=0.0))
    assert corridor.heat == [] and corridor.solids == []
    hall, plans, reached = _empty_floor(3.0)
    place_heat(hall, plans, reached, HeatRules(sunny=0.0))
    assert len(hall.heat) == len(hall.solids) >= 2


def test_nothing_stands_where_the_drone_cannot_get_to() -> None:
    hall, plans, reached = _empty_floor(3.0)
    reached.columns[0][:40] = False
    place_heat(hall, plans, reached, HeatRules(fewest=5))
    assert hall.heat and all(h.centre[0] > 4.0 for h in hall.heat)


def test_heat_is_in_the_metadata_and_files_without_it_can_still_be_read(tmp_path: Path, worlds: list[World]) -> None:
    folder, _ = write_world(worlds[4], tmp_path)
    assert load_scene(folder / "meta.json").heat == worlds[4].scene.heat != []
    data = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
    del data["heat"]
    (folder / "meta.json").write_text(json.dumps(data), encoding="utf-8")
    assert load_scene(folder / "meta.json") == replace(worlds[4].scene, heat=[])


def test_gazebo_gets_a_solid_for_everything_that_stands(tmp_path: Path, worlds: list[World]) -> None:
    text = (write_world(worlds[4], tmp_path)[0] / "world.sdf").read_text(encoding="utf-8")
    solids = worlds[4].scene.solids
    for index in range(len(solids) - len(_standing(worlds[4].scene)), len(solids)):
        assert f'<collision name="{solids[index].kind}_{index}">' in text
    assert SUN not in text


def test_warm_solids_look_like_heat_boxes() -> None:
    assert Heat("ember", (1.00004, 0, 0), (0.4, 0.4, 0.4), 60.0).centre == Solid("ember", "box", (1.00004, 0, 0), (0.4, 0.4, 0.4), "concrete").centre
