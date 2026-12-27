"""The simulated thermal camera: the right pixels, and nothing through walls, glass or mirrors."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sim.sensors.raycast import SceneRays, camera_rays
from sim.sensors.thermal import ThermalCamera, ThermalModel, blurred, one_surface, to_counts, to_runs
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample
from sim.worldgen.scene import Heat, Scene, Smoke, Solid

LEVEL = np.eye(3)
SHARP = ThermalModel(noise_k=0.0, blur=0.0, mount=(0.0, 0.0, 0.0))
EYE = np.array([0.0, 0.0, 1.0])


def _scene(*solids: Solid, heat: tuple[Heat, ...] = (), dust: float = 0.0, smoke: tuple[Smoke, ...] = ()) -> Scene:
    return Scene(0, 10, 10, 1, 2.8, (0, 0, 1), 0.0, 0.3, dust, solids=list(solids), heat=list(heat), smoke=list(smoke))


def _ember(x: float, y: float = 0.0, z: float = 1.0) -> tuple[Solid, Heat]:
    return Solid("ember", "box", (x, y, z), (0.4, 0.4, 0.4), "concrete"), Heat("ember", (x, y, z), (0.4, 0.4, 0.4), 60.0)


def _pane(x: float, material: str, width: float = 4.0, y: float = 0.0) -> Solid:
    return Solid("pane", "box", (x, y, 1), (0.02, width, 4), material)  # type: ignore[arg-type]


def _turned(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _picture(scene: Scene, model: ThermalModel = SHARP, position: np.ndarray = EYE, turn: np.ndarray = LEVEL) -> np.ndarray:
    return ThermalCamera(scene, model=model).picture(position, turn, np.random.default_rng(0))


def test_an_ember_at_three_metres_has_the_right_pixels() -> None:
    """Its front is 0.4 m wide. With 73.2 pixels per metre at 1 m that makes 9.8 pixels, around the middle between two."""
    solid, heat = _ember(3.2)
    warm = _picture(_scene(solid, heat=(heat,)))
    expected = np.zeros((60, 80))
    expected[25:35, 35:45] = 60.0
    assert np.array_equal(warm, expected)


def test_left_is_left_and_up_is_up() -> None:
    """The outer edges of its front, 1.2 m to the left and 1 m up. Towards the middle its side can be seen too."""
    solid, heat = _ember(3.2, y=1.0, z=1.8)
    rows, cols = np.nonzero(_picture(_scene(solid, heat=(heat,))))
    focal = 40 / math.tan(0.5)
    assert cols.min() == math.ceil(39.5 - focal * 1.2 / 3) and rows.min() == math.ceil(29.5 - focal * 1.0 / 3)
    assert cols.max() < 40 and rows.max() < 30


def test_the_picture_follows_the_drone() -> None:
    solid, heat = _ember(0.0, y=3.2)
    scene = _scene(solid, heat=(heat,))
    assert not _picture(scene).any()
    assert np.count_nonzero(_picture(scene, turn=_turned(math.pi / 2))) == 100
    ahead = np.count_nonzero(_picture(scene, ThermalModel(noise_k=0.0, blur=0.0, mount=(1.0, 0.0, 0.0)), turn=_turned(math.pi / 2)))
    assert ahead == 14 * 14  # the camera sits in front of the drone, so it is only 2 m away


@pytest.mark.parametrize(("material", "between"), [("wall", 1.5), ("glass", 1.5), ("mirror", 1.5), ("wood", 2.9)])
def test_walls_glass_and_mirrors_hide_heat(material: str, between: float) -> None:
    solid, heat = _ember(3.2)
    assert not _picture(_scene(solid, _pane(between, material), heat=(heat,))).any()
    assert np.count_nonzero(_picture(_scene(solid, _pane(between + 2.0, material), heat=(heat,)))) == 100  # not from behind it


def test_rubble_that_comes_down_in_flight_hides_heat() -> None:
    """Otherwise the drone would see an ember through the rubble in the doorway, and the marker would stand on the rubble."""
    solid, heat = _ember(3.2)
    camera, rays = ThermalCamera(_scene(solid, heat=(heat,)), model=SHARP), camera_rays(56, 43, 1.85)
    assert camera.picture(EYE, LEVEL, np.random.default_rng(0)).any() and camera.warm_pixels(EYE, LEVEL, rays).any()
    camera.put_in_the_way(Solid("rubble", "box", (1.5, 0.0, 1.25), (1.1, 1.1, 2.4), "concrete"))
    camera.put_in_the_way(Solid("rubble", "box", (1.5, 5.0, 1.25), (1.1, 1.1, 2.4), "concrete"))  # a second pile does not replace the first
    assert not camera.picture(EYE, LEVEL, np.random.default_rng(0)).any() and not camera.warm_pixels(EYE, LEVEL, rays).any()


def test_half_a_wall_hides_half_of_it() -> None:
    solid, heat = _ember(3.2)
    cols = np.nonzero(_picture(_scene(solid, _pane(1.5, "glass", width=4.0, y=2.0), heat=(heat,))))[1]
    assert set(cols) == set(range(40, 45))  # the pane covers everything to the left


def test_the_nearer_of_two_is_seen() -> None:
    (near, warm), (far, _) = _ember(2.2), _ember(3.2)
    cool = Heat("machine", far.centre, (0.4, 0.4, 0.4), 25.0)
    picture = _picture(_scene(far, near, heat=(cool, warm)))
    assert set(np.unique(picture)) == {0.0, 60.0}


def test_a_wall_in_the_sun_is_warm_on_that_side_only() -> None:
    wall, patch = Solid("wall", "box", (3.06, 0, 1), (0.12, 6, 4), "wall"), Heat("sun_patch", (3.0, 0, 1.0), (0.02, 1.2, 0.8), 4.0)
    front, back = _picture(_scene(wall, heat=(patch,))), _picture(_scene(wall, heat=(patch,)), position=np.array([6.0, 0, 1.0]), turn=_turned(math.pi))
    assert front.max() == 4.0 and np.count_nonzero(front) == pytest.approx(1.2 * 0.8 * (40 / math.tan(0.5) / 3) ** 2, rel=0.1)
    assert not back.any()


def test_dust_and_smoke_dim_it_by_a_third_of_what_they_do_to_light() -> None:
    solid, heat = _ember(3.2)
    assert _picture(_scene(solid, heat=(heat,), dust=0.3))[30, 40] == pytest.approx(60 * math.exp(-0.3 * 3.0 / 3), rel=1e-3)
    cloud = Smoke((1.5, 0.0, 1.0), 0.5, 3.0)
    assert _picture(_scene(solid, heat=(heat,), smoke=(cloud,)))[30, 40] == pytest.approx(60 * math.exp(-3.0 * 1.0 / 3), rel=1e-2)


def test_noise_and_blur() -> None:
    quiet = _picture(_scene(), ThermalModel())
    assert quiet.shape == (60, 80) and quiet.std() == pytest.approx(0.05, rel=0.1) and abs(quiet.mean()) < 0.005
    dot = np.zeros((9, 9))
    dot[4, 4] = 16.0
    soft = blurred(dot, 0.25)
    assert soft[3:6, 3:6].tolist() == [[1, 2, 1], [2, 4, 2], [1, 2, 1]] and soft.sum() == 16.0
    assert np.allclose(blurred(np.full((4, 5), 3.0), 0.25), 3.0)  # the rim does not get colder


def test_the_drone_gets_hundredths_of_a_kelvin_above_zero_celsius() -> None:
    counts = to_counts(np.array([[0.0, 60.0, 0.05, -20.0, 1e4]]))
    assert counts.dtype == np.uint16 and counts.tolist() == [[1500, 7500, 1505, 0, 65535]]


def test_a_scan_gets_the_same_heat_as_the_picture_shows() -> None:
    """The short cut of the fast tier against the picture itself, in a real building, from places all around everything warm."""
    scene = make_world(sample(4)).scene
    camera = ThermalCamera(scene, model=ThermalModel(noise_k=0.0, blur=0.0))
    rays, model, seen = camera_rays(56, 43, 1.85), camera.model, 0
    focal = model.width / 2 / math.tan(model.hfov / 2)
    col, row = np.round(39.5 - focal * rays[:, 1] / rays[:, 0]).astype(int), np.round(29.5 - focal * rays[:, 2] / rays[:, 0]).astype(int)
    inside = (col >= 0) & (col < 80) & (row >= 0) & (row < 60)
    for heat in scene.heat:
        for way in np.arange(0.0, 2 * math.pi, 0.5):
            position, turn = np.array(heat.centre) - 1.5 * np.array([math.cos(way), math.sin(way), -0.1]), _turned(way)
            picture, warm = camera.picture(position, turn, np.random.default_rng(0)), camera.warm_pixels(position, turn, rays)
            shown = np.zeros(len(rays))
            shown[inside] = picture[row[inside], col[inside]]
            assert np.mean((shown > 6.0) != (warm > 0)) < 0.01  # rims may fall on either side
            assert not warm[~inside & (np.abs(col - 39.5) > 41)].any()
            seen += int(np.count_nonzero(warm))
    assert seen > 1000


def test_a_wall_in_the_sun_does_not_stand_out() -> None:
    patch = Heat("sun_patch", (3.0, 0, 1.0), (0.02, 1.2, 0.8), 4.0)
    camera = ThermalCamera(_scene(Solid("wall", "box", (3.06, 0, 1), (0.12, 6, 4), "wall"), heat=(patch,)))
    assert not camera.warm_pixels(EYE, LEVEL, camera_rays(56, 43, 1.85)).any()
    assert camera.warm_pixels(EYE, LEVEL, camera_rays(56, 43, 1.85), least_k=3.0).any()


def test_runs_say_row_first_column_count_and_kelvin() -> None:
    warm = np.zeros((43, 56))
    warm[7, 3:6], warm[7, 50:56], warm[9, 0] = [8.6, 60.2, 7.0], 25.0, 400.0
    assert list(to_runs(warm)) == [7, 3, 3, 60, 7, 50, 6, 25, 9, 0, 1, 255]
    assert to_runs(np.zeros((43, 56))) == b""


def test_of_too_many_runs_the_warmest_stay_in_reading_order() -> None:
    warm = np.zeros((43, 56))
    warm[:, 10] = 10.0 + np.arange(43) % 40
    runs = np.frombuffer(to_runs(warm), dtype=np.uint8).reshape(-1, 4)
    assert len(runs) == 30 and list(runs[:, 0]) == sorted(runs[:, 0])
    assert runs[:, 3].min() >= sorted(warm[:, 10])[-30]


def test_rays_find_the_same_surface_with_and_without_the_solids_beside_them() -> None:
    """The ray-caster leaves out what cannot be hit. A narrow bundle must still see the same as one ray at a time and as all solids together."""
    scene, rng = make_world(sample(3)).scene, np.random.default_rng(5)
    rays, everything = SceneRays(scene), np.arange(len(scene.solids) + 1)
    for _ in range(20):
        origin = np.array([rng.uniform(0, scene.width), rng.uniform(0, scene.depth), rng.uniform(0.2, 5.0)])
        way = rng.normal(size=3) + rng.normal(size=(50, 3)) * 0.2
        way /= np.linalg.norm(way, axis=1, keepdims=True)
        together, (distance, solid, _) = rays.cast(origin, way, 5.0), rays._cast_some(origin, way, everything, 5.0)
        assert np.array_equal(together.distance, distance) and np.array_equal(together.solid, solid)
    assert len(rays.cast(np.zeros(3), np.zeros((0, 3)), 5.0).distance) == 0


def test_a_ray_that_meets_nothing_has_no_solid_even_with_an_endless_range() -> None:
    hits = SceneRays(_scene(_pane(1.5, "wall"))).cast(EYE, np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]), math.inf)
    assert hits.distance.tolist() == pytest.approx([1.49, math.inf]) and hits.solid.tolist() == [0, -1] and not hits.normal[1].any()


def test_it_checks_few_solids_and_not_the_whole_building(monkeypatch: pytest.MonkeyPatch) -> None:
    """This is what makes it fast enough for 9 pictures per second. The work is counted, because a clock would measure what else the computer is doing."""
    scene, work = make_world(sample(4)).scene, []
    cast_some = SceneRays._cast_some

    def counted(self: SceneRays, origin: np.ndarray, directions: np.ndarray, chosen: np.ndarray, max_range: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        work[-1] += len(directions) * len(chosen)
        return cast_some(self, origin, directions, chosen, max_range)

    monkeypatch.setattr(SceneRays, "_cast_some", counted)
    camera, rng = ThermalCamera(scene), np.random.default_rng(0)
    for heat in scene.heat:
        for way in np.linspace(0, 2 * math.pi, 20):
            work.append(0)
            camera.picture(np.array(heat.centre) - 0.8 * np.array([math.cos(way), math.sin(way), 0.0]), _turned(way), rng)
    everything = 80 * 60 * (len(scene.solids) + 1)
    assert 0 < max(work) < 0.02 * everything


def test_a_pixel_with_an_edge_in_it_belongs_to_no_surface() -> None:
    depth = np.full((4, 6), 3.0)
    depth[0, 0], depth[0, 2], depth[2, 0], depth[2, 2] = 1.0, 2.5, np.nan, np.inf
    depth[2:4, 4:6] = np.nan
    assert one_surface(depth).tolist() == [[False, True, True], [True, False, True]]
