"""The simulated operator walks like a person, fits through what it walks through, and does the same thing every time."""

from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
import pytest

from sim.person.route import NoWay, Obstacles, outline
from sim.person.walk import DockPose, Rooms, Walk, WalkConfig, possible_scripts
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample
from sim.worldgen.scene import Scene, Solid
from sim.worldgen.voxels import distance_to, half_extent

STILL = WalkConfig(sway_scale=0.0, sway_yaw_rms_rad=0.0, breath_m=0.0)


@lru_cache
def scene(seed: int) -> Scene:
    return make_world(sample(seed)).scene


@lru_cache
def walk(script: str, seed: int = 4, config: WalkConfig = WalkConfig()) -> Walk:
    return Walk(scene(seed), script, 0, config)


def poses(walked: Walk, step: float = 0.05, until: float | None = None) -> list[DockPose]:
    return [walked.at(t) for t in np.arange(0.0, until or walked.ends_s, step)]


def axis(pose: DockPose) -> np.ndarray:
    """The middle of the body, on the ground."""
    return np.array(pose.position[:2]) - 0.24 * np.array([math.cos(pose.yaw), math.sin(pose.yaw)])


def test_the_same_seed_gives_the_same_walk() -> None:
    again, other = Walk(scene(4), "follow", 0), Walk(scene(4), "follow", 1)
    times = np.linspace(0, 60, 50)
    assert [walk("follow").at(t) for t in times] == [again.at(t) for t in reversed(times)][::-1]
    assert [walk("follow").at(t) for t in times] != [other.at(t) for t in times]


def test_standing_is_never_quite_still() -> None:
    walked, start = walk("stand"), np.array(scene(4).start)
    yaw = scene(4).start_yaw
    moved = np.array([walked.place(t)[0] for t in np.arange(0, 2000, 0.25)]) - start
    ahead, left = moved[:, 0] * math.cos(yaw) + moved[:, 1] * math.sin(yaw), moved[:, 1] * math.cos(yaw) - moved[:, 0] * math.sin(yaw)
    assert ahead.std() == pytest.approx(0.010, rel=0.1) and left.std() == pytest.approx(0.006, rel=0.1)
    power = np.abs(np.fft.rfft(left - left.mean())) ** 2
    assert power[np.fft.rfftfreq(len(left), 0.25) < 0.33].sum() / power.sum() == pytest.approx(0.5, abs=0.05)
    assert walked.at(100.0).standing
    assert np.linalg.norm(moved, axis=1).max() < 0.06


def test_sway_can_be_scaled() -> None:
    def size(scale: float) -> float:
        walked = Walk(scene(4), "stand", 0, WalkConfig(sway_scale=scale, breath_m=0.0))
        return float(np.array([walked.place(t)[0][1] for t in np.arange(0, 500, 0.5)]).std())
    assert size(1.6) == pytest.approx(3.2 * size(0.5), rel=0.01)


def test_follow_waits_and_then_goes_in_through_the_front_door() -> None:
    walked, (door, _, height) = walk("follow", config=STILL), scene(4).start
    assert walked.at(19.0).position == pytest.approx(scene(4).start, abs=1e-6)
    path = np.array([p.position for p in poses(walked)])
    crossing = path[np.flatnonzero(path[:, 1] > 0)[0]]
    assert abs(crossing[0] - door) < 0.2
    last = walked.at(walked.ends_s + 100)
    assert last.standing and any(r.level == 0 and r.rect.x0 < axis(last)[0] < r.rect.x1 and r.rect.y0 < axis(last)[1] < r.rect.y1 for r in scene(4).rooms)
    assert last.position[2] == pytest.approx(height)


@pytest.mark.parametrize(("script", "seed"), [("follow", 0), ("tour", 4), ("tour", 19), ("leave", 1), ("leave", 23)])
def test_nothing_stands_in_the_way(script: str, seed: int) -> None:
    """Checked with other code than the one that finds the way: no part of a solid is ever inside the person."""
    places = np.unique(np.array([axis(p) for p in poses(walk(script, seed, STILL), 0.2)]).round(2), axis=0)
    around = np.array([(r * math.cos(a), r * math.sin(a)) for r in (0.0, 0.13, 0.25) for a in np.arange(0, 2 * math.pi, 0.4)])
    for solid in scene(seed).solids:  # 0.25 is the radius of 0.30 less the sideways sway of a walking body
        reach = half_extent(solid)
        near = places[np.all(np.abs(places - solid.centre[:2]) < reach[:2] + 0.26, axis=1)]
        heights = np.arange(max(0.26, solid.centre[2] - reach[2]), min(1.8, solid.centre[2] + reach[2]), 0.04)
        if len(near) and len(heights):
            level = (near[:, None] + around[None]).reshape(-1, 2)
            points = np.concatenate([np.column_stack([level, np.full(len(level), z)]) for z in heights])
            assert distance_to(solid, points).min() > 0, solid


def test_a_person_moves_like_one() -> None:
    walked = walk("tour", config=STILL)
    rows, rate = np.array(walked.track), np.array(walked.rate)
    assert np.hypot(rate[:, 0], rate[:, 1]).max() <= 1.001 and np.abs(rate[:, 2]).max() < 1.6
    assert np.abs(np.diff(rate[:, :2], axis=0)).max() / 0.01 < 4.0   # m/s2
    assert np.linalg.norm(np.diff(rows[:, :2], axis=0), axis=1).sum() > 40


def test_the_dock_moves_without_jumps() -> None:
    """At the speed Gazebo asks for it."""
    path = np.array([walk("follow").place(t)[0] for t in np.arange(15, 50, 0.004)])
    speed = np.diff(path, axis=0) / 0.004
    assert np.abs(np.diff(speed, axis=0)).max() / 0.004 < 9.8   # or the drone would lose its footing


def test_the_velocity_is_that_of_the_position() -> None:
    walked = walk("follow")
    for t in (0.0, 21.0, 25.3, 33.0):
        change = (np.array(walked.at(t + 0.01).position) - walked.at(max(0.0, t - 0.01)).position) / (0.02 if t else 0.01)
        assert walked.at(t).velocity == pytest.approx(change, abs=0.02)


def test_a_walking_body_sways_as_measured() -> None:
    """Orendurff 2004, between his 0.7 and 1.6 m/s: 6.0 cm sideways and 3.4 cm up and down at 1 m/s."""
    walked = Walk(scene(4), "leave", 0, STILL)
    fast = np.flatnonzero(np.hypot(*np.array(walked.rate)[:, :2].T) > 0.999)
    middle = fast[(fast > np.median(fast) - 150) & (fast < np.median(fast) + 150)]
    height = np.array([walked.place(0.01 * i)[0][2] for i in middle])
    assert np.ptp(height) == pytest.approx(0.034, abs=0.002)
    beats = np.fft.rfftfreq(len(height), 0.01)[1 + np.argmax(np.abs(np.fft.rfft(height - height.mean()))[1:])]
    assert 1.5 < beats < 2.1
    across = np.array([axis(walked.at(0.01 * i)) - np.array(walked.track[i][:2]) for i in middle])
    assert 2 * np.linalg.norm(across, axis=1).max() == pytest.approx(0.060, abs=0.003)


def test_the_tour_stops_in_several_rooms_with_room_for_the_drone() -> None:
    walked = walk("tour", 21, STILL)
    assert len({tuple(np.round(s, 1)) for s in walked.stops}) >= 3
    rooms = Rooms(scene(21), STILL)
    stopped = [a for a, b in zip(poses(walked, 0.5), poses(walked, 0.5)[1:]) if a.standing and not b.standing]
    assert len(stopped) >= len(walked.stops) - 1
    for pose in stopped[1:]:
        assert rooms.free_ahead(tuple(axis(pose)), np.array([pose.yaw]), 1.4)[0] >= 1.4


def test_leave_ends_ten_metres_down_the_street() -> None:
    for seed in (0, 1, 2):
        last = walk("leave", seed, STILL).at(1e4)
        assert abs(last.position[0] - scene(seed).start[0]) == pytest.approx(10.0, abs=0.8) and last.position[1] < 0


def test_a_blocked_building_is_refused_with_a_reason() -> None:
    """In building 3, rubble lies right behind the front door."""
    with pytest.raises(NoWay, match="building 3: the operator cannot follow"):
        walk("follow", 3)
    assert possible_scripts(scene(3)) == ["stand", "leave"]
    assert possible_scripts(scene(4)) == ["stand", "follow", "tour", "leave"]
    with pytest.raises(ValueError, match="unknown script"):
        walk("dance")


def test_what_a_person_steps_over() -> None:
    def box(height: float, tilt: float = 0.0) -> Solid:
        return Solid("rubble", "box", (1.0, 2.0, height / 2), (0.4, 0.2, height), "concrete", (0.0, tilt, 0.0))
    assert outline(box(0.24), 0.25, 1.8) is None
    assert Obstacles([box(0.5)], 0.25, 1.8).room(np.array([[1.0, 2.0], [1.5, 2.0], [1.0, 2.4], [9.0, 9.0]])) == pytest.approx([0.0, 0.3, 0.3, 0.6])
    # Tilted by 45 degrees, only the corner that sticks up counts.
    shape = outline(box(0.24, math.pi / 4), 0.25, 1.8)
    assert shape is not None and np.ptp(shape[:, 0]) < 0.2 and np.ptp(shape[:, 1]) == pytest.approx(0.2)
    lintel = Solid("wall", "box", (0.0, 0.0, 2.3), (1.0, 0.1, 0.6), "wall")
    assert outline(lintel, 0.25, 1.8) is None
