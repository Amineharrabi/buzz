"""Where the operator is on the station's map: ranges, pictures, standing still and the trail, one thing at a time."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest
from scenes import CAMERA
from test_person_walks import RATE, Trial, World, sway

from station.mapping.aligner import AlignerConfig, Surfaces
from station.mapping.mapper import FREE, SOLID, UNKNOWN, Mapper
from station.mapping.scan import Scan, pixel_rays, quantise, surface
from station.person.frame import FrameConfig
from station.person.space import SeenSpace, walls_at_random, walls_between
from station.person.standing import Standing
from station.person.tracker import OperatorTracker, PersonConfig

Vec3 = tuple[float, float, float]
Box = tuple[Vec3, Vec3]


def walk_to(tracker: OperatorTracker, start: Vec3, end: Vec3, from_s: float, speed: float = 0.8, yaw: float = 0.0) -> float:
    """Straight on, without any drift. Returns the time of arrival."""
    way = np.array(end) - start
    steps = max(1, round(float(np.linalg.norm(way)) / speed * RATE))
    for i in range(1, steps + 1):
        tracker.moved(from_s + i / RATE, tuple(np.array(start) + way * i / steps), yaw)
    return from_s + steps / RATE


def off(tracker: OperatorTracker, truth: Vec3) -> float:
    here = tracker.whereabouts()
    assert here
    return math.dist(here.position[:2], truth[:2])


# ---- the start, and the operator's own tracker alone


def test_at_launch_both_frames_are_the_same() -> None:
    tracker = OperatorTracker()
    assert tracker.whereabouts() is None and tracker.trail() == [] and not tracker.ranged(0.0, (1.0, 0.0, 0.0), 0.1, 1.0)
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    walk_to(tracker, (0.0, 0.0, 0.0), (2.0, 1.0, 0.0), 0.0, speed=1.0, yaw=0.4)
    here = tracker.whereabouts()
    assert here and here.position == pytest.approx((2.0, 1.0, 0.0)) and here.yaw == pytest.approx(0.4)
    assert here.velocity == pytest.approx((0.894, 0.447, 0.0), abs=0.02)
    assert here.sigma_m < 0.15 and not here.standing


def test_it_gets_less_sure_with_every_metre_but_not_while_swaying() -> None:
    tracker, sigmas = OperatorTracker(), []
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    for k in range(3):
        walk_to(tracker, (10.0 * k, 0.0, 0.0), (10.0 * (k + 1), 0.0, 0.0), 15.0 * k)
        sigmas.append(tracker.whereabouts().sigma_m)
    assert sigmas[0] < sigmas[1] < sigmas[2]
    for i, at in enumerate(sway(np.random.default_rng(1), 60 * RATE)):
        tracker.moved(45.1 + i / RATE, (30.0 + at[0], at[1], at[2]), 0.0)
    assert tracker.whereabouts().sigma_m == pytest.approx(sigmas[2], abs=0.02)


def test_nonsense_and_late_messages_change_nothing() -> None:
    tracker = OperatorTracker()
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    end = walk_to(tracker, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0), 0.0)
    before = tracker.whereabouts()
    tracker.moved(end + 0.1, (math.nan, 0.0, 0.0), 0.0)
    tracker.moved(end - 1.0, (0.0, 9.0, 0.0), 0.0)
    for time_s, drone, distance_m in ((end, (0.0, 0.0, 0.0), math.nan), (end, (math.inf, 0.0, 0.0), 5.0), (end, (0.0, 0.0, 0.0), -1.0),
                                      (end - 60.0, (0.0, 0.0, 0.0), 5.0), (end + 5.0, (0.0, 0.0, 0.0), 5.0)):
        assert not tracker.ranged(time_s, drone, 0.1, distance_m)
    assert tracker.whereabouts() == before


def test_when_the_tracker_starts_a_new_frame_the_operator_stays_where_they_were() -> None:
    tracker = OperatorTracker()
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    end = walk_to(tracker, (0.0, 0.0, 0.0), (6.0, 0.0, 0.0), 0.0, yaw=0.5)
    before = tracker.whereabouts()
    tracker.moved(end + 0.05, (0.0, 0.0, 0.0), 0.0)
    here = tracker.whereabouts()
    assert math.dist(here.position, before.position) < 0.15 and here.yaw == pytest.approx(0.5)
    assert here.sigma_m > before.sigma_m + 0.2
    walk_to(tracker, (0.0, 0.0, 0.0), (2.0, 0.0, 0.0), end + 0.05)  # ahead is now the way they looked
    assert off(tracker, (6.0 + 2.0 * math.cos(0.5), 2.0 * math.sin(0.5), 0.0)) < 0.15


# ---- ranges


def unsure(seconds: float = 60.0, config: PersonConfig | None = None) -> tuple[OperatorTracker, float]:
    """After walking up and down for a while, now at the start again and looking along x."""
    tracker, now = OperatorTracker(config), 0.0
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    while now < seconds:
        now = walk_to(tracker, (0.0, 0.0, 0.0), (8.0, 0.0, 0.0), now)
        now = walk_to(tracker, (8.0, 0.0, 0.0), (0.0, 0.0, 0.0), now)
    return tracker, now


def test_one_drone_that_hovers_tells_about_one_direction() -> None:
    """With a tracker that is known to be bad. Otherwise a range that fits also says that it is a good one, and so about all directions."""
    tracker, now = unsure(config=PersonConfig(frame=FrameConfig(drift_shares=(0.05,), drift_often=(1.0,))))
    before = tracker.frame.now[1]
    for i in range(120):
        tracker.moved(now + 0.05 * (i + 1), (0.0, 0.0, 0.0), 0.0)
        assert tracker.ranged(now + 0.05 * (i + 1), (4.0, 0.0, 0.0), 0.05, 4.0)
    after = tracker.frame.now[1]
    assert after[0, 0] < 0.3 * before[0, 0] and after[1, 1] > 0.8 * before[1, 1]
    assert math.sqrt(after[0, 0]) > 0.05  # however many ranges there are, the drone may be off its place
    assert after[3, 3] > 0.5 * before[3, 3]


@pytest.mark.parametrize("drone, longer", [((-2.0, 0.0, 0.0), 0.6), ((2.0, 0.0, 0.0), 0.0)])
def test_knows_when_the_operators_body_is_in_between(drone: Vec3, longer: float) -> None:
    tracker, now = unsure(20.0)
    for i in range(60):
        tracker.moved(now + 0.05 * (i + 1), (0.0, 0.0, 0.0), 0.0)
        tracker.ranged(now + 0.05 * (i + 1), drone, 0.05, 2.0 + longer)
    assert off(tracker, (0.0, 0.0, 0.0)) < 0.25


def test_ranges_that_are_too_long_for_seconds_do_not_pull_the_operator_away() -> None:
    """The way through two walls is 1.8 m longer, and jumps by a metre now and then."""
    tracker, now = unsure(20.0)
    for i in range(200):
        tracker.moved(now + 0.05 * (i + 1), (0.0, 0.0, 0.0), 0.0)
        tracker.ranged(now + 0.05 * (i + 1), (8.0, 0.0, 0.0), 0.05, 9.8 + (i // 40) % 2)
    assert off(tracker, (0.0, 0.0, 0.0)) < 0.2


def test_a_stray_range_is_not_believed() -> None:
    tracker = OperatorTracker()
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    for i in range(1, 101):
        tracker.moved(0.05 * i, (0.0, 0.0, 0.0), 0.0)
        tracker.ranged(0.05 * i, (3.0, 0.0, 0.0), 0.05, 3.0)
    before = tracker.whereabouts()
    for time_s, stray_m in ((5.5, 18.0), (6.0, 0.4)):
        tracker.moved(time_s, (0.0, 0.0, 0.0), 0.0)
        assert not tracker.ranged(time_s, (3.0, 0.0, 0.0), 0.05, stray_m)
    assert math.dist(tracker.whereabouts().position, before.position) < 0.05


def test_late_ranges_count_for_where_the_operator_was_then() -> None:
    """The operator walks sideways and always faces the drone, so that nothing is in between."""
    late, prompt = OperatorTracker(), OperatorTracker()
    drone, waiting = (3.0, 6.0, 0.0), []
    for i in range(20 * RATE):
        now, at = i / RATE, (0.05 * i, 0.0, 0.0)
        for tracker in (late, prompt):
            tracker.moved(now, at, math.atan2(drone[1] - at[1], drone[0] - at[0]))
        waiting.append((now, math.dist(at, drone)))
        prompt.ranged(now, drone, 0.05, waiting[-1][1])
        if i >= RATE:
            assert late.ranged(waiting[i - RATE][0], drone, 0.05, waiting[i - RATE][1])
    assert off(late, at) < off(prompt, at) + 0.05 < 0.15


def test_finds_the_operator_again_after_a_gap_even_if_two_metres_off() -> None:
    """The operator's tracker slid by 2 m while there was no contact, and nobody noticed. Ranges alone have to find that out, which they cannot
    while the drone is far away behind several walls. So this looks at the middle of some walks."""
    before, after = [], []
    for seed in range(1, 7):
        trial, tracker = Trial(World(seconds=150.0, gaps=False, mapped=True), seed), OperatorTracker()
        slid = np.array([2.0 * math.cos(seed), 2.0 * math.sin(seed), 0.0])
        missed, quiet = [], (40.0, 80.0)
        for i, now in enumerate(trial.time.tolist()):
            gone = min(max((now - quiet[0]) / 30.0, 0.0), 1.0)
            tracker.moved(now, tuple(trial.own[i] + gone * slid), float(trial.own_yaw[i]))
            if not math.isnan(trial.range[i]) and not quiet[0] < now < quiet[1]:
                tracker.ranged(now, tuple(trial.drone_told[i]), 0.12, float(trial.range[i]), trial.space)
            missed.append(off(tracker, tuple(trial.place[i])))
        before.append(missed[79 * RATE])
        after.append(float(np.median(missed[120 * RATE:])))
    assert min(before) > 1.4 and np.median(after) < 0.6


def test_it_learns_which_way_the_tracker_drifts() -> None:
    """The operator walks sideways and faces the drone, and their own tracker slides away from it by 5% of the way. Later there is no contact."""
    tracker, off_m = OperatorTracker(), []
    for i in range(1, 45 * RATE):
        now, x = i / RATE, 0.8 * i / RATE
        tracker.moved(now, (x, -0.05 * x, 0.0), math.pi / 2)
        if now < 25.0:
            tracker.ranged(now, (x, 3.0, 0.0), 0.05, 3.0)
        off_m.append(off(tracker, (x, 0.0, 0.0)))
    assert 0.05 * 0.8 * 45 > 1.7 and off_m[25 * RATE] < 0.2
    assert off_m[-1] < 0.5  # it would be 0.8 m if the tracker had simply gone on from where it was


def test_turning_costs_heading() -> None:
    """The motion sensor's scale is a little wrong. In a building people turn ten times as often as on a street."""
    sigmas = []
    for turning in (False, True):
        tracker = OperatorTracker()
        for i in range(60 * RATE):
            tracker.moved(i / RATE, (0.0, 0.0, 0.0), 0.5 * i / RATE if turning else 0.02 * math.sin(i))  # swaying is not turning
        sigmas.append(math.degrees(math.sqrt(tracker.frame.now[1][3, 3])))
    assert sigmas[0] == pytest.approx(1.3, abs=0.1) and sigmas[1] > 1.4 * sigmas[0]


# ---- depth pictures


FLOOR: Box = ((-20.0, -20.0, -1.6), (20.0, 20.0, -1.35))
CEILING: Box = ((-20.0, -20.0, 1.25), (20.0, 20.0, 1.4))


def wall(x0: float, y0: float, x1: float, y1: float) -> Box:
    return (x0, y0, -1.35), (x1, y1, 1.25)


# Two rooms side by side with a door between them, and a cupboard in the first one
HOUSE = [FLOOR, CEILING, wall(-2.2, -2.2, 6.4, -2.0), wall(-2.2, 2.0, 6.4, 2.2), wall(-2.2, -2.2, -2.0, 2.2), wall(6.2, -2.2, 6.4, 2.2),
         wall(2.0, -2.2, 2.2, -0.9), wall(2.0, 0.1, 2.2, 2.2), wall(-2.0, 1.4, -0.8, 2.0)]
CORRIDOR = [FLOOR, CEILING, wall(-19.0, -1.2, 19.0, -1.0), wall(-19.0, 1.0, 19.0, 1.2)]


def look(boxes: list[Box], at: Vec3, yaw: float, seed: int, told: tuple[Vec3, float] | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Points and normals of a depth picture."""
    return surface(picture(boxes, at, yaw, seed, told), CAMERA)


def picture(boxes: list[Box], at: Vec3, yaw: float, seed: int, told: tuple[Vec3, float] | None = None) -> Scan:
    """With 1% noise. told is where the camera thinks it is."""
    c, s, rays = math.cos(yaw), math.sin(yaw), pixel_rays(CAMERA)
    rays = np.stack([c * rays[:, 0] - s * rays[:, 1], s * rays[:, 0] + c * rays[:, 1], rays[:, 2]], axis=-1)
    rays = np.where(np.abs(rays) < 1e-9, 1e-9, rays)
    eye = np.array(at) + [c * CAMERA.mount[0], s * CAMERA.mount[0], CAMERA.mount[2]]
    low, high = (np.array([box[k] for box in boxes])[:, None] for k in (0, 1))
    first, last = np.minimum((low - eye) / rays, (high - eye) / rays).max(axis=2), np.maximum((low - eye) / rays, (high - eye) / rays).min(axis=2)
    depth = np.where((first < last) & (first > 0), first, np.inf).min(axis=0)
    depth = depth * (1 + 0.01 * np.random.default_rng(seed).normal(size=len(depth)))
    place, heading = told or (at, yaw)
    turned = (math.cos(heading / 2), 0.0, 0.0, math.sin(heading / 2))
    return Scan(seed, 0.0, place, turned, quantise(depth.reshape(CAMERA.height, CAMERA.width), 5.0))


def mapped(boxes: list[Box], places: list[tuple[float, float]]) -> Surfaces:
    """What the drone has mapped, turning around once at each place."""
    surfaces = Surfaces(AlignerConfig())
    for k, (x, y) in enumerate(places):
        for turn in range(6):
            surfaces.add(*look(boxes, (x, y, 0.0), turn * math.pi / 3, 10 * k + turn))
    return surfaces


@pytest.fixture(scope="module")
def first_room() -> Surfaces:
    return mapped(HOUSE, [(0.0, 0.0), (0.8, -0.8), (-0.8, 0.5)])


@pytest.fixture(scope="module")
def corridor() -> Surfaces:
    return mapped(CORRIDOR, [(x, 0.0) for x in range(-6, 7, 3)])


def shown(tracker: OperatorTracker, boxes: list[Box], surfaces: Surfaces, at: Vec3, yaw: float, wrong: Vec3, turned: float) -> bool:
    """The tracker thinks it is somewhere else, and sees a picture."""
    own = tuple(np.array(at) + wrong)
    tracker.moved(tracker.steps[-1].time_s + 0.05, own, yaw + turned)
    return tracker.saw(*look(boxes, at, yaw, 77, (own, yaw + turned)), surfaces)


@pytest.mark.parametrize("wrong, turned, sigma", [((0.25, -0.2, 0.05), 0.05, 0.3), ((-1.2, 1.0, 0.1), -0.08, 0.8), ((0.0, 0.0, 0.0), 0.0, 0.3)])
@pytest.mark.parametrize("yaw", [0.3, 2.0, -2.2])
def test_a_picture_of_a_known_room_shows_the_place(first_room: Surfaces, wrong: Vec3, turned: float, sigma: float, yaw: float) -> None:
    tracker, at = OperatorTracker(), (-0.4, -0.5, 0.0)
    tracker.moved(0.0, tuple(np.array(at) + wrong), yaw + turned)
    tracker.frame.widen(sigma, 0.08)
    assert shown(tracker, HOUSE, first_room, at, yaw, wrong, turned)
    here = tracker.whereabouts()
    assert math.dist(here.position, at) < 0.08 and abs(here.yaw - yaw) < math.radians(1.5)
    assert 0.03 < here.sigma_m < 0.12
    assert shown(tracker, HOUSE, first_room, at, yaw, wrong, turned) and tracker.whereabouts().sigma_m > 0.8 * here.sigma_m  # the same view again


def test_a_picture_in_a_corridor_says_nothing_about_the_way_along_it(corridor: Surfaces) -> None:
    tracker, at, wrong = OperatorTracker(), (1.0, 0.1, 0.0), (0.9, 0.3, 0.0)
    tracker.moved(0.0, tuple(np.array(at) + wrong), 0.0)
    tracker.frame.widen(0.7, 0.05)
    assert shown(tracker, CORRIDOR, corridor, at, 0.05, wrong, 0.04)
    here, spread = tracker.whereabouts(), tracker.frame.now[1]
    assert here.position[1] == pytest.approx(0.1, abs=0.08) and here.position[0] == pytest.approx(1.9, abs=0.15)
    assert math.sqrt(spread[0, 0]) > 0.6 and math.sqrt(spread[1, 1]) < 0.12


@pytest.mark.parametrize("at, yaw", [((4.2, 0.0, 0.0), 0.0), ((4.2, 0.5, 0.0), 1.5), ((3.4, -0.6, 0.0), -1.2)])
@pytest.mark.parametrize("sigma", [0.2, 1.0])
def test_a_picture_of_an_unmapped_room_is_not_believed(first_room: Surfaces, at: Vec3, yaw: float, sigma: float) -> None:
    tracker = OperatorTracker()
    tracker.moved(0.0, at, yaw)
    tracker.frame.widen(sigma, 0.08)
    assert not shown(tracker, HOUSE, first_room, at, yaw, (0.0, 0.0, 0.0), 0.0)
    assert off(tracker, at) < 1e-6


def test_the_floor_shows_the_height_even_in_a_room_that_nobody_has_mapped(first_room: Surfaces) -> None:
    """The operator's own tracker once was 0.7 m off in height after a long walk. The dock would have been as far too low."""
    tracker, at = OperatorTracker(), (4.2, 0.0, 0.0)
    tracker.moved(0.0, (4.2, 0.0, 0.5), 0.0)
    tracker.frame.widen(1.0, 0.08)
    assert not shown(tracker, HOUSE, first_room, at, 0.0, (0.0, 0.0, 0.5), 0.0)
    assert tracker.whereabouts().position[2] == pytest.approx(0.0, abs=0.08) and off(tracker, at) < 1e-6
    tracker = OperatorTracker()  # but a floor 1.2 m further down is another one
    tracker.moved(0.0, (4.2, 0.0, 1.2), 0.0)
    tracker.frame.widen(1.0, 0.08)
    shown(tracker, HOUSE, first_room, at, 0.0, (0.0, 0.0, 1.2), 0.0)
    assert tracker.whereabouts().position[2] == pytest.approx(1.2)


def test_two_rooms_that_look_the_same_are_not_told_apart() -> None:
    """Cells of a prison, 2 m wide. If the operator may be in either of two, a picture must not decide."""
    cells = [FLOOR, CEILING, wall(-9.2, 1.5, 9.2, 1.7), wall(-9.2, -1.7, 9.2, -1.5), *(wall(x - 0.1, -1.5, x + 0.1, 1.5) for x in range(-9, 10, 2))]
    surfaces = mapped(cells, [(-2.0, 0.0), (0.0, 0.0), (2.0, 0.0)])
    for sigma, believed in ((0.2, True), (1.0, False)):
        tracker = OperatorTracker()
        tracker.moved(0.0, (0.0, 0.0, 0.0), 1.5)
        tracker.frame.widen(sigma, 0.05)
        assert shown(tracker, cells, surfaces, (0.0, 0.0, 0.0), 1.5, (0.1, 0.0, 0.0), 0.0) == believed


# Three rooms in a row, 2.5 m wide and as like as twins, as on the right side of building 0. The doors are in the wall at the front.
TWINS = [FLOOR, CEILING, wall(-3.9, 2.0, 3.9, 2.2), *(wall(x - 0.1, -2.2, x + 0.1, 2.2) for x in (-3.75, -1.25, 1.25, 3.75)),
         *(wall(x - 1.25, -2.2, x + 0.1, -2.0) for x in (-2.5, 0.0, 2.5))]


@pytest.fixture(scope="module")
def middle_room() -> Mapper:
    """The drone has only been in the one in the middle."""
    mapper = Mapper()
    for k in range(18):
        mapper.add(picture(TWINS, (0.3 * (k % 3 - 1), 0.0, 0.0), k * math.pi / 3, k))
    return mapper


@pytest.mark.parametrize("sigma", [0.4, 0.8, 1.0])
@pytest.mark.parametrize("yaw", [1.2, 1.57, 2.0])
@pytest.mark.parametrize("room_x", [2.5, -2.5])
def test_a_mapped_room_proves_nothing_about_its_twin_next_door(middle_room: Mapper, room_x: float, yaw: float, sigma: float) -> None:
    """This once put the operator 2.5 m away into the wrong room, and called that sure to 5 cm."""
    tracker, at = OperatorTracker(), (room_x, 0.1, 0.0)
    tracker.moved(0.0, at, yaw)
    tracker.unsure(sigma, 0.05)
    assert middle_room.aligner
    seen = tracker.saw(*look(TWINS, at, yaw, 77), middle_room.aligner.surfaces, SeenSpace.of(middle_room))
    assert not seen and off(tracker, at) < 1e-6 and tracker.whereabouts().sigma_m > 0.9 * sigma


@pytest.mark.parametrize("wrong", [(0.2, 0.1, 0.0), (0.7, 0.5, 0.0), (-0.9, 0.0, 0.0)])
def test_in_the_mapped_room_the_picture_still_helps(middle_room: Mapper, wrong: Vec3) -> None:
    tracker, at, yaw = OperatorTracker(), (0.0, 0.1, 0.0), 1.2
    own = (at[0] + wrong[0], at[1] + wrong[1], 0.0)
    tracker.moved(0.0, own, yaw)
    tracker.unsure(0.5, 0.05)
    assert middle_room.aligner
    assert tracker.saw(*look(TWINS, at, yaw, 77, (own, yaw)), middle_room.aligner.surfaces, SeenSpace.of(middle_room))
    assert off(tracker, at) < 0.1


# ---- walls on the map


def cells(walls: list[tuple[float, float]], seen_to_m: float = 9.0) -> SeenSpace:
    """A map of free space with walls across the x axis, each from one x to another. Behind seen_to_m nobody has looked."""
    space = np.full((100, 40, 20), FREE, dtype=np.uint8)
    for x0, x1 in walls:
        space[round(x0 / 0.1):round(x1 / 0.1)] = SOLID
    space[round(seen_to_m / 0.1):] = UNKNOWN
    return SeenSpace(space, np.array([0, -20, -10]), 0.1)


@pytest.mark.parametrize("walls, seen_to_m, likely, at_least", [([], 9.0, 0, 0.8), ([(3.0, 3.2)], 9.0, 1, 0.6), ([(3.0, 3.1), (3.3, 3.4)], 9.0, 1, 0.6),
                                                             ([(2.0, 2.2), (5.0, 5.2)], 9.0, 2, 0.85), ([(3.0, 4.0)], 9.0, 2, 0.85)])
def test_the_map_shows_how_many_walls_are_in_between(walls: list[tuple[float, float]], seen_to_m: float, likely: int, at_least: float) -> None:
    """The two faces of a wall are one wall, and a slanting way through one counts as two."""
    kinds = walls_between(cells(walls, seen_to_m), np.array([0.5, 0.0, 0.0]), 0.1, np.array([8.0, 0.0, 0.0]))
    assert kinds.sum() == pytest.approx(1.0) and kinds.argmax() == likely and kinds[likely] > at_least


def test_nothing_is_certain_in_space_that_nobody_has_seen() -> None:
    a, b = np.array([0.5, 0.0, 0.0]), np.array([8.0, 0.0, 0.0])
    assert walls_between(cells([], 0.0), a, 0.1, b) == pytest.approx(walls_at_random(7.5, 4.5), abs=0.1)
    assert walls_between(cells([(1.5, 1.7)], 2.0), a, 0.1, b)[0] < 0.1


@pytest.mark.parametrize("longer", [0.2, 0.5, 0.9])
def test_ranges_through_two_known_walls_do_not_move_an_operator_who_stands(longer: float) -> None:
    """The drone hovers 6 m away behind two walls, and the ranges are only a little too long. That looks like one wall or none, and once pulled
    an operator along by 2.3 m."""
    space, tracker, at = cells([(2.0, 2.2), (4.0, 4.2)]), OperatorTracker(), (0.5, 0.0, 0.0)
    tracker.moved(0.0, at, 0.0)
    tracker.unsure(0.8, 0.05)
    for i in range(1, 300):
        tracker.moved(i / RATE, at, 0.0)
        if i % 5 == 0:
            tracker.ranged(i / RATE, (6.5, 0.0, 0.0), 0.05, 6.0 + longer, space)
    assert off(tracker, at) < 0.3 and tracker.whereabouts().sigma_m > 0.4


# ---- standing still


def stands(places: np.ndarray, yaws: np.ndarray | None = None) -> np.ndarray:
    standing, out = Standing(), []
    for i, at in enumerate(places):
        standing.moved(i / RATE, at, float(yaws[i]) if yaws is not None else 0.0)
        out.append(standing.still)
    return np.array(out)


@pytest.mark.parametrize("seed", range(4))
def test_swaying_is_standing(seed: int) -> None:
    rng = np.random.default_rng(seed)
    out = stands(sway(rng, 120 * RATE) + rng.normal(0, 0.001, (120 * RATE, 3)))
    assert not out[:29].any() and out[3 * RATE:].mean() > 0.98


def test_standing_begins_after_a_second_and_a_half_and_ends_at_once() -> None:
    walks = np.outer(np.arange(3 * RATE) * 0.6 / RATE, [1.0, 0.0, 0.0])
    waits = np.tile(walks[-1], (4 * RATE, 1))
    out = stands(np.concatenate([walks, waits, walks + walks[-1]]))
    assert not out[:3 * RATE + 28].any() and out[3 * RATE + 32:7 * RATE].all()
    assert not out[7 * RATE + 3:].any()  # 10 cm further on


def test_creeping_and_turning_are_not_standing() -> None:
    creeps = np.outer(np.arange(20 * RATE) * 0.05 / RATE, [1.0, 0.0, 0.0])
    assert not stands(creeps).any()
    turns = np.arange(20 * RATE) * math.radians(8) / RATE
    assert not stands(np.zeros((20 * RATE, 3)), turns).any()


def test_nobody_knows_what_happened_while_the_tracker_was_silent() -> None:
    standing = Standing()
    for i in range(40):
        standing.moved(i / RATE, np.zeros(3), 0.0)
    assert standing.still
    standing.moved(5.0, np.zeros(3), 0.0)
    assert not standing.still


# ---- the trail


def test_the_trail_has_a_place_every_half_metre() -> None:
    tracker = OperatorTracker()
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    end = walk_to(tracker, (0.0, 0.0, 0.0), (5.02, 0.0, 0.0), 0.0)
    for i, at in enumerate(sway(np.random.default_rng(2), 20 * RATE)):
        tracker.moved(end + 0.05 * (i + 1), (5.02 + at[0], at[1], at[2]), 0.0)
    trail = tracker.trail()
    assert [number for number, _ in trail] == list(range(len(trail))) and 10 <= len(trail) <= 11
    assert all(0.49 < math.dist(a, b) < 0.56 for (_, a), (_, b) in zip(trail, trail[1:]))


def test_a_correction_moves_the_newest_places_and_leaves_the_first() -> None:
    """The tracker slid sideways by 1 m over the last part of the way. A picture or ranges have put it right."""
    tracker = OperatorTracker()
    tracker.moved(0.0, (0.0, 0.0, 0.0), 0.0)
    walk_to(tracker, (0.0, 0.0, 0.0), (20.0, 0.0, 0.0), 0.0)
    before = dict(tracker.trail())
    state, facts = tracker.frame.now[0] + [0.0, 1.0, 0.0, 0.0], np.diag([1e4, 1e4, 0.0, 0.0])
    tracker.frame.fitted(state, facts, np.zeros(4))
    after = dict(tracker.trail())
    assert before.keys() == after.keys()
    moved = np.array([after[n][1] - before[n][1] for n in before])
    assert moved[0] == 0.0 and moved[-1] == pytest.approx(1.0, abs=0.1) and np.all(np.diff(moved) > -0.02)
    assert 0.1 < moved[len(moved) // 2] < 0.9
    assert dict(tracker.trail()) == after  # and then it stays


def test_the_trail_is_better_than_what_was_known_at_the_time() -> None:
    trial, tracker = Trial(replace(World(), seconds=120.0, walls=False, body=False), 5), OperatorTracker()
    nearest, at_once, seen = [], [], 0
    for i, now in enumerate(trial.time.tolist()):
        tracker.moved(now, tuple(trial.own[i]), float(trial.own_yaw[i]))
        if now > 60.0 and not math.isnan(trial.range[i]):  # half of the walk is without any contact
            tracker.ranged(now, tuple(trial.drone_told[i]), 0.12, float(trial.range[i]), trial.space)
        if len(trail := tracker.trail()) > seen:
            seen = len(trail)
            at_once.append(math.dist(trail[-1][1][:2], trial.place[i, :2]))
            nearest.append(i)
    later = [math.dist(place[:2], trial.place[i, :2]) for (_, place), i in zip(tracker.trail(), nearest)]
    assert np.mean(later) < np.mean(at_once) and max(later) < 0.8
