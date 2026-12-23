"""Ray-casting and the sensor faults Gazebo does not model."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim.sensors.corruption import CameraModel, DepthModel, corrupt_image, corrupt_ranges, optical_depth, true_ranges
from sim.sensors.raycast import SceneRays, camera_rays
from sim.sensors.small import FlowModel, floor_light, measure_flow
from sim.worldgen.scene import Scene, Smoke, Solid

EYE = np.array([0.0, 0.0, 1.0])
AHEAD = np.array([[1.0, 0.0, 0.0]])
QUIET = DepthModel(noise_base=0.0, noise_per_metre=0.0, speckle=0.0, backscatter=0.0)


def _scene(*solids: Solid, dust: float = 0.0, smoke: tuple[Smoke, ...] = ()) -> Scene:
    return Scene(0, 10, 10, 1, 2.8, (0, 0, 1), 0.0, 0.3, dust, solids=list(solids), smoke=list(smoke))


def _wall(x: float, material: str = "wall", yaw: float = 0.0) -> Solid:
    return Solid("wall", "box", (x + 0.05, 0, 1), (0.1, 4, 4), material, (0, 0, yaw))  # type: ignore[arg-type]


def test_distance_and_normal_of_the_nearest_surface() -> None:
    hits = SceneRays(_scene(_wall(3.0), _wall(2.0))).cast(EYE, AHEAD, 5.0)
    assert hits.distance[0] == pytest.approx(2.0)
    assert hits.normal[0] == pytest.approx([-1, 0, 0])
    assert hits.solid[0] == 1


def test_rotated_solid_and_the_ground() -> None:
    turned = Solid("rubble", "box", (2, 0, 1), (1, 1, 1), "concrete", (0, 0, math.pi / 4))
    down = np.array([[0.6, 0.0, -0.8]])
    rays = SceneRays(_scene(turned))
    assert rays.cast(EYE, AHEAD, 5.0).distance[0] == pytest.approx(2 - math.sqrt(0.5), abs=1e-4)
    assert SceneRays(_scene()).cast(EYE, down, 5.0).distance[0] == pytest.approx(1.25)


def test_nothing_in_range_is_infinite() -> None:
    hits = SceneRays(_scene(_wall(4.0))).cast(EYE, AHEAD, 3.0)
    assert math.isinf(hits.distance[0]) and hits.solid[0] == -1


def test_camera_rays_cover_the_field_of_view() -> None:
    rays = camera_rays(200, 100, 1.5)
    assert len(rays) == 200 * 100
    left = math.atan2(rays[0, 1], rays[0, 0])
    assert left == pytest.approx(0.75, abs=0.01) and rays[0, 2] > 0


def test_glass_answers_only_when_seen_straight_on() -> None:
    rays = SceneRays(_scene(_wall(1.0, "glass"), _wall(3.0)))
    slanted = np.array([[math.cos(0.4), math.sin(0.4), 0.0]])
    assert true_ranges(rays, EYE, AHEAD, QUIET)[0] == pytest.approx(1.0)
    assert true_ranges(rays, EYE, slanted, QUIET)[0] == pytest.approx(3.0 / math.cos(0.4))


def test_mirror_reports_the_folded_path() -> None:
    """A mirror turned by 45 degrees shows the side wall, 1 m to the mirror plus 1.5 m to the wall."""
    mirror = Solid("mirror", "box", (1.0, 0, 1), (0.001, 2, 2), "mirror", (0, 0, math.pi / 4))
    side = Solid("wall", "box", (1.0, -1.55, 1), (4, 0.1, 4), "wall")
    other_side = Solid("wall", "box", (1.0, 1.55, 1), (4, 0.1, 4), "wall")
    assert true_ranges(SceneRays(_scene(mirror, side, other_side)), EYE, AHEAD, QUIET)[0] == pytest.approx(2.5, abs=0.01)


def test_smoke_counts_only_the_part_of_the_ray_inside() -> None:
    scene = _scene(dust=0.1, smoke=(Smoke((2.0, 0.0, 1.0), 0.5, 2.0),))
    depth = [optical_depth(scene, EYE, AHEAD, np.array([d]))[0] for d in (1.0, 2.0, 4.0)]
    assert depth == pytest.approx([0.1, 0.2 + 1.0, 0.4 + 2.0])


def _lost(dust: float) -> float:
    scene, rng = _scene(_wall(3.0), dust=dust), np.random.default_rng(1)
    many = np.repeat(AHEAD, 4000, axis=0)
    out = corrupt_ranges(scene, EYE, many, np.full(4000, 3.0), DepthModel(), rng)
    return float(np.isnan(out).mean())


def test_dust_loses_returns() -> None:
    clear, light, thick = _lost(0.0), _lost(0.15), _lost(0.35)
    assert clear < 0.05 < light < thick and thick > 0.5


def test_range_noise_matches_the_model() -> None:
    model = DepthModel(speckle=0.0)
    out = corrupt_ranges(_scene(_wall(2.0)), EYE, np.repeat(AHEAD, 5000, axis=0), np.full(5000, 2.0), model, np.random.default_rng(2))
    assert out.mean() == pytest.approx(2.0, abs=0.002)
    assert out.std() == pytest.approx(model.noise_base + 2 * model.noise_per_metre, rel=0.1)


def test_dark_pictures_are_noisier_than_bright_ones() -> None:
    def noise(level: int) -> float:
        out = corrupt_image(np.full((100, 160), level, dtype=np.uint8), None, CameraModel(), np.random.default_rng(3))
        return float(out.std() / out.mean())
    assert noise(120) < 0.03 < noise(6) / 2


def test_haze_leaves_no_edges_that_stand_still_in_the_picture() -> None:
    """A coarse haze grid once gave every dusty picture fixed 40-pixel blocks, and visual odometry followed those."""
    quiet = CameraModel(full_well=1e9, read_noise=0.0)
    ramp = np.outer(np.linspace(0.2, 2.5, 10), np.ones(16))
    checker = np.indices((400, 1280)).sum(axis=0) % 2 * 120.0
    seen = corrupt_image(checker, ramp, quiet, np.random.default_rng(0), views=2).astype(float)
    contrast = np.abs(np.diff(seen, axis=1)).mean(axis=1)
    assert contrast[0] > 2 * contrast[-1]                       # haze thickens down the picture
    assert np.abs(np.diff(contrast)).max() < 0.03 * contrast[0]  # and does so without steps


def test_haze_flattens_contrast() -> None:
    stripes = np.tile(np.array([60, 160], dtype=np.uint8).repeat(4), (80, 20))
    clear = corrupt_image(stripes, None, CameraModel(), np.random.default_rng(4))
    hazy = corrupt_image(stripes, np.full((5, 8), 1.0), CameraModel(), np.random.default_rng(4))
    assert hazy.shape == stripes.shape
    assert hazy.std() < 0.5 * clear.std()


def test_the_flow_sensor_lights_the_floor_itself_but_only_nearby() -> None:
    model, rng, still = FlowModel(), np.random.default_rng(0), np.zeros(3)

    def quality(surroundings: float, height: float) -> int:
        return measure_flow(np.array([0.3, 0.0, 0.0]), still, height, floor_light(surroundings, height, model), 0.02, model, rng).quality

    assert quality(0.0, 1.0) == 255
    assert 0 < quality(0.0, 1.9) < 100
    assert quality(0.0, 2.5) == 0
    assert quality(50.0, 2.5) == 255
    assert measure_flow(still, still, 1.0, 0.0, 0.02, model, rng).quality == 0  # every light has failed


def test_flow_is_speed_over_height() -> None:
    model = FlowModel(noise=0.0, scale_error=0.0)
    flow = measure_flow(np.array([0.5, 0.0, 0.0]), np.zeros(3), 2.0, 100.0, 0.02, model, np.random.default_rng(0))
    assert flow.y == pytest.approx(0.5 / 2.0 * 0.02) and flow.x == pytest.approx(0.0)
