"""Drift correction: scans are fitted to the surfaces mapped before."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest
from scenes import CAMERA, scan_box

from station.mapping.aligner import Aligner, AlignerConfig, Correction, WallDirections

HALL = ((-4.0, -3.0, 0.0), (4.0, 3.0, 2.6))
CORRIDOR = ((-40.0, -1.0, 0.0), (40.0, 1.0, 2.6))


@pytest.mark.parametrize("right_angles", [True, False])
def test_takes_out_a_slow_drift(right_angles: bool) -> None:
    """Two laps in a hall, a scan every 25 cm, with a drift of 2% of the distance."""
    aligner = Aligner(CAMERA, AlignerConfig(right_angles=right_angles))
    raw, left = 0.0, 0.0
    for i in range(80):
        angle = 0.17 * i
        at = (1.5 * math.cos(angle) - 1.5, 1.5 * math.sin(angle), 1.2)
        wrong, turned = (at[0] + 0.004 * i, at[1] - 0.003 * i, 1.2 + 0.001 * i), angle + 0.0006 * i
        fixed = aligner.align(scan_box(i, at, angle, HALL, (wrong, turned), noise=0.01))
        raw = max(raw, float(np.linalg.norm(np.array(wrong) - at)))
        left = max(left, float(np.linalg.norm(np.array(fixed.position) - at)))
    assert raw > 0.4 and left < 0.06
    assert aligner.correction.yaw == pytest.approx(-0.0006 * 79, abs=math.radians(0.6))
    assert aligner.matched > 0.8


def test_finds_its_place_again_after_the_position_jumped() -> None:
    """Vision came back and put the drone 36 cm from where it is, without a hint that anything is wrong."""
    aligner = Aligner(CAMERA)
    for i in range(40):
        at, yaw = (-1.0 + 0.05 * i, 0.5, 1.2), 0.15 * i
        told = ((at[0] + 0.2, at[1] - 0.3, at[2]), yaw) if i >= 20 else (at, yaw)
        aligner.align(scan_box(i, at, yaw, HALL, told, noise=0.01))
    assert np.linalg.norm(aligner.correction.point(told[0]) - at) < 0.05


@pytest.mark.parametrize("told_by_the_drone", [True, False])
def test_follows_the_drone_over_a_jump_that_is_too_far_to_search(told_by_the_drone: bool) -> None:
    """Flying past the edge of a stair once moved the position by 0.7 m. The drone found itself on its own map at once."""
    aligner = Aligner(CAMERA)
    for i in range(40):
        at, yaw = (-1.0 + 0.05 * i, 0.5, 1.2), 0.15 * i
        told = ((at[0] + 0.5, at[1] - 0.6, at[2]), yaw) if i >= 20 else (at, yaw)
        scan = scan_box(i, at, yaw, HALL, told, noise=0.01)
        aligner.align(replace(scan, own_map=(at[0] + 0.04, at[1] - 0.03, at[2])) if told_by_the_drone else scan)
    off = float(np.linalg.norm(aligner.correction.point(told[0]) - at))
    assert off < 0.05 if told_by_the_drone else off > 0.3


def test_does_not_follow_a_drone_that_is_wrong_about_itself() -> None:
    aligner = Aligner(CAMERA)
    for i in range(40):
        at, yaw = (-1.0 + 0.05 * i, 0.5, 1.2), 0.15 * i
        lost = 0.5 if i >= 20 else 0.0
        aligner.align(replace(scan_box(i, at, yaw, HALL, noise=0.01), own_map=(at[0] + lost, at[1] - lost, at[2])))
    assert np.linalg.norm(aligner.correction.point(at) - at) < 0.03


def test_believes_the_drone_where_the_surroundings_say_nothing() -> None:
    """Along a bare corridor every place looks the same. Inventing a correction there would be worse than none."""
    aligner = Aligner(CAMERA)
    for i in range(60):
        at = (0.2 * i - 6, 0.0, 1.2)
        aligner.align(scan_box(i, at, 0.0, CORRIDOR, noise=0.01))
    assert aligner.correction.shift == pytest.approx((0, 0, 0), abs=0.03)


def test_the_first_scan_sets_the_frame_and_emptiness_changes_nothing() -> None:
    aligner = Aligner(CAMERA)
    first = aligner.align(scan_box(0, (0.5, 0.2, 1.0), 0.3, HALL))
    assert first.position == pytest.approx((0.5, 0.2, 1.0))
    far = ((-90.0, -90.0, -90.0), (90.0, 90.0, 90.0))
    aligner.align(scan_box(1, (0.8, 0.2, 1.0), 0.3, far))
    assert aligner.correction == Correction() and aligner.matched == 0.0


def test_goals_go_back_to_the_drones_frame() -> None:
    correction = Correction(0.3, (1.0, -2.0, 0.1))
    assert correction.back(tuple(correction.point((3.0, 4.0, 1.0)))) == pytest.approx((3.0, 4.0, 1.0))


def walls(*degrees: float, each: int = 400, noise: float = 4.0) -> np.ndarray:
    rng = np.random.default_rng(3)
    angles = np.radians(np.concatenate([rng.normal(d, noise, each) for d in degrees]))
    return np.stack([np.cos(angles), np.sin(angles), np.zeros(len(angles))], axis=-1)


def learnt(*degrees: float) -> WallDirections:
    compass = WallDirections()
    for _ in range(WallDirections.LEARN_SCANS):
        compass.learn(walls(*degrees))
    return compass


def test_walls_at_right_angles_serve_as_a_compass() -> None:
    compass = learnt(10, 100, 100, 190, 18)  # the last one is a door that stands open
    assert compass.direction is not None and math.degrees(compass.direction) == pytest.approx(10, abs=0.7)
    seen = compass.off(walls(12, 102, 192), spread=0.005)
    assert seen is not None and math.degrees(seen[0]) == pytest.approx(2, abs=0.8)


def test_the_compass_is_silent_without_right_angles() -> None:
    assert learnt(0, 60, 120).direction is None
    assert learnt(0, 90).off(walls(30, 35, 90), spread=0.005) is None  # mostly rubble in view


@pytest.mark.parametrize("floor_reach_m, works", [(0.6, True), (0.0, False)])
def test_a_known_floor_corrects_the_height_after_a_climb(floor_reach_m: float, works: bool) -> None:
    """The drone looks at a hall, loses 45 cm of height somewhere else, and comes back. That is too far for least squares."""
    aligner = Aligner(CAMERA, AlignerConfig(floor_reach_m=floor_reach_m))
    for i in range(20):
        aligner.align(scan_box(i, (0.05 * i, 0.0, 1.2), 0.4 * i, HALL, noise=0.01))
    for i in range(20, 40):
        at = (0.05 * (40 - i), 0.2, 1.2)
        fixed = aligner.align(scan_box(i, at, 0.4 * i, HALL, ((at[0], at[1], 0.75), 0.4 * i), noise=0.01))
    assert (abs(fixed.position[2] - at[2]) < 0.04) == works
