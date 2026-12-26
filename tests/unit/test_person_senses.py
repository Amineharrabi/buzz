"""The operator's own tracker and the radio ranges go wrong as much as the numbers they were built from say."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim.person.ranging import Ranger, RangerConfig
from sim.person.tracker import BAD, OwnTracker, TrackerConfig
from sim.person.walk import DockPose, Walk
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample
from sim.worldgen.scene import Scene, Solid

QUIET = TrackerConfig(per_metre=0.0, heading_per_minute=0.0, per_turn=0.0, noise_m=0.0, noise_rad=0.0)
A, B = np.array([0.0, 0.0, 1.4]), np.array([6.0, 0.0, 1.4])


def pose(time_s: float, x: float, y: float, yaw: float = 0.0) -> DockPose:
    return DockPose(time_s, (x, y, 1.35), yaw, (0.0, 0.0, 0.0), False)


def straight(config: TrackerConfig, seed: int, metres: float = 60.0) -> tuple[np.ndarray, float]:
    """Where it believes to be after walking straight ahead at 1 m/s, and which way it believes to face."""
    tracker = OwnTracker(config, np.random.default_rng(seed))
    place, yaw = (0.0, 0.0, 0.0), 0.0
    for t in np.arange(0.0, metres + 0.05, 0.1):
        place, yaw = tracker.step(pose(t, 3.0, 2.0 + t, math.pi / 2))
    return np.array(place), yaw


def test_a_perfect_tracker_tells_the_truth_in_the_dock_frame() -> None:
    walk = Walk(make_world(sample(4)).scene, "follow", 0)
    tracker, start = OwnTracker(QUIET, np.random.default_rng(0)), walk.at(0.0)
    c, s = math.cos(start.yaw), math.sin(start.yaw)
    for t in np.arange(0.0, 50.0, 0.1):
        true = walk.at(t)
        place, yaw = tracker.step(true)
        x, y, z = np.array(true.position) - start.position
        assert place == pytest.approx((c * x + s * y, c * y - s * x, z), abs=1e-9)
        assert math.remainder(yaw - true.yaw + start.yaw, 2 * math.pi) == pytest.approx(0.0, abs=1e-9)


def test_drift_grows_with_the_way_walked() -> None:
    ends = [straight(TrackerConfig(heading_per_minute=0.0), seed)[0] for seed in range(60)]
    off = np.linalg.norm(np.array(ends)[:, :2] - [60.0, 0.0], axis=1)
    assert 0.005 < np.sqrt((off**2).mean()) / 60 < 0.012   # 1% of the way, a little less because it changes direction
    bad = [straight(BAD, seed)[0] for seed in range(60)]
    assert np.linalg.norm(np.array(bad)[:, :2] - [60.0, 0.0], axis=1).mean() > 3 * off.mean()


def test_the_heading_drifts_with_time() -> None:
    turned = np.degrees([straight(TrackerConfig(), seed)[1] for seed in range(100)])
    assert 0.4 < np.sqrt((turned**2).mean()) < 0.9


def test_standing_costs_almost_nothing() -> None:
    walk = Walk(make_world(sample(4)).scene, "stand", 0)
    tracker = OwnTracker(TrackerConfig(heading_per_minute=0.0), np.random.default_rng(1))
    first = np.array(walk.at(0.0).position)
    c, s = math.cos(walk.at(0.0).yaw), math.sin(walk.at(0.0).yaw)
    for t in np.arange(0.0, 120.0, 0.05):
        place, _ = tracker.step(walk.at(t))
        x, y, z = np.array(walk.at(t).position) - first
        assert np.linalg.norm(np.array(place) - (c * x + s * y, c * y - s * x, z)) < 0.02


def test_the_tracker_repeats_itself_and_time_goes_forwards() -> None:
    assert np.array_equal(straight(TrackerConfig(), 3)[0], straight(TrackerConfig(), 3)[0])
    tracker = OwnTracker(TrackerConfig(), np.random.default_rng(0))
    tracker.step(pose(1.0, 0, 0))
    with pytest.raises(ValueError, match="backwards"):
        tracker.step(pose(0.5, 0, 0))


def _scene(*walls: float) -> Scene:
    solids = [Solid("wall", "box", (x, 0.0, 1.4), (0.12, 4.0, 2.8), "wall") for x in walls]
    return Scene(0, 10, 10, 1, 2.8, (0, 0, 1.35), 0.0, 0.3, 0.0, solids=solids)


def errors(scene: Scene, wearer: DockPose | None = None, runs: int = 60, each: int = 40) -> tuple[np.ndarray, float]:
    """Errors of many answers, and the share of missing ones."""
    out: list[float] = []
    for seed in range(runs):
        ranger = Ranger(scene, RangerConfig(), np.random.default_rng(seed))
        out += [r - 6.0 for r in (ranger.measure(A, B, 0.5 * k, wearer) for k in range(each)) if r is not None]
    return np.array(out), 1 - len(out) / (runs * each)


def test_a_clear_view() -> None:
    off, missing = errors(_scene())
    assert np.mean(np.abs(off) < 0.16) == pytest.approx(0.90, abs=0.03)
    assert abs(np.median(off)) < 0.03 and missing == pytest.approx(0.02, abs=0.01)
    assert off.max() > 1.0   # the outliers


def test_one_wall_makes_the_way_longer() -> None:
    off, missing = errors(_scene(3.0))
    assert np.median(off) == pytest.approx(0.44, abs=0.03) and missing == pytest.approx(0.10, abs=0.02)


def test_two_walls_make_it_useless() -> None:
    off, missing = errors(_scene(2.0, 4.0))
    assert np.median(off) > 1.5 and missing == pytest.approx(0.50, abs=0.04)


def test_the_operators_own_body_is_in_the_way_behind_and_beside() -> None:
    ranger = Ranger(_scene(), RangerConfig(), np.random.default_rng(0))
    for degrees, hidden in ((0, False), (70, False), (80, True), (180, True), (-80, True)):
        assert ranger.body_between(A, B, pose(0, 0, 0, math.radians(degrees))) is hidden
        assert ranger.body_between(B, A, pose(0, 0, 0, math.radians(degrees))) is hidden   # whichever end is worn
    off, _ = errors(_scene(), pose(0, 0, 0, math.pi), runs=240)  # 0.60 without the long tail
    assert np.median(off) == pytest.approx(0.63, abs=0.05) and np.quantile(off, 0.99) > 2.0 and off.max() < 8.1


def test_errors_stay_for_a_while_so_averaging_does_not_help() -> None:
    ranger = Ranger(_scene(), RangerConfig(noise_m=0.0, outliers=0.0, missing=(0, 0, 0)), np.random.default_rng(2))
    off = np.array([ranger.measure(A, B, 0.1 * k) for k in range(3000)]) - 6.0
    centred = off - off.mean()
    after = [float((centred[k:] * centred[:len(off) - k]).mean() / centred.var()) for k in (10, 300)]
    assert after[0] > 0.7 and after[1] < 0.3


def test_nothing_makes_the_way_shorter() -> None:
    """What the radio finds behind walls is a detour. An error that could go either way once pulled the operator 2.3 m towards the drone."""
    scene, quiet = _scene(1.5, 3.0, 4.5), RangerConfig(slow_m=0.0, noise_m=0.0, outliers=0.0, missing=(0, 0, 0))
    off = np.array([Ranger(scene, quiet, np.random.default_rng(seed)).measure(A, B, 0.0) for seed in range(2000)]) - 6.0
    assert off.min() > 0.44 - 5 * 0.07 and off.mean() == pytest.approx(0.44 + 2 * 1.5, abs=0.15)


def test_an_error_belongs_to_a_place() -> None:
    """While both ends stand still it stays, however long that takes. A step of one end, or a turn of the wearer, brings another one."""
    scene, quiet = _scene(2.0, 4.0), RangerConfig(noise_m=0.0, outliers=0.0, missing=(0, 0, 0))

    def apart(step_m: float, turn: float, seconds: float) -> float:
        """How different the error typically is afterwards."""
        out = []
        for seed in range(300):
            ranger = Ranger(scene, quiet, np.random.default_rng(seed))
            first = ranger.measure(A, B, 0.0, pose(0.0, 0.0, 0.0))
            second = ranger.measure(A, B + [0.0, step_m, 0.0], seconds, pose(seconds, 0.0, 0.0, turn))
            assert first is not None and second is not None
            out.append(second - float(np.linalg.norm(B + [0.0, step_m, 0.0] - A)) - (first - 6.0))
        return float(np.std(out))

    still = apart(0.0, 0.0, 1.0)
    assert apart(0.02, 0.02, 1.0) == pytest.approx(still, rel=0.01)  # swaying is standing still
    assert apart(2.0, 0.0, 1.0) > 2 * still and apart(0.0, math.radians(70), 1.0) > 1.7 * still and apart(0.0, 0.0, 100.0) > 2 * still


def test_it_does_not_answer_faster_than_it_can() -> None:
    ranger = Ranger(_scene(), RangerConfig(missing=(0, 0, 0)), np.random.default_rng(0))
    answers = [ranger.measure(A, B, 0.001 * k) for k in range(5000)]
    assert sum(a is not None for a in answers) == pytest.approx(5 * 12, abs=2)
    assert ranger.measure(A, A, 10.0) is not None and ranger.measure(A, A, 11.0) >= 0.0   # type: ignore[operator]
