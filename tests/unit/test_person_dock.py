"""The operator's body, the dock with its markers, and the model for Gazebo."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from sim.airframes.spec import load
from sim.person.body import BodyConfig, black_mesh, body, parts, specks
from sim.person.gazebo import DROP_M, add_operator, drone_start
from sim.person.gazebo_check import extras, judge
from sim.person.markers import ACROSS, TAG36H11, Marker, picture, white_squares
from sim.person.mover import Mover, command
from sim.person.walk import DockPose, Walk, WalkConfig
from sim.sensors.raycast import SceneRays
from sim.worldgen.generate import make_world, write_world
from sim.worldgen.params import sample
from sim.worldgen.scene import Scene, Solid, rotation

HOME = DockPose(0.0, (0.0, 0.0, 1.35), 0.0, (0.0, 0.0, 0.0), True)
SEAT_Z = -0.0175


def named(solids: list[Solid]) -> dict[str, Solid]:
    return {s.kind: s for s in solids}


def top_below(y: float, x: float = 0.0, config: BodyConfig = BodyConfig()) -> float:
    """Height of whatever a thing dropped onto the dock lands on, from the dock pose."""
    solids = [s for s in body(HOME, config) if s.kind != "operator_board"]
    rays = SceneRays(Scene(0, 1, 1, 1, 2.8, (0, 0, 1), 0.0, 0.3, 0.0, solids=solids))
    return 0.14 - float(rays.cast(np.array([x, y, 1.35 + 0.14]), np.array([[0.0, 0.0, -1.0]]), 5.0).distance[0])


def test_the_body_is_as_tall_as_a_person_and_stands_on_the_ground() -> None:
    heights = [z for s in body(HOME) for z in (s.centre[2] - s.size[2] / 2, s.centre[2] + s.size[2] / 2) if s.rpy == (0.0, 0.0, 0.0)]
    assert min(heights) == pytest.approx(0.0, abs=1e-3) and max(heights) == pytest.approx(1.80, abs=1e-3)
    torso = named(body(HOME))["operator_torso"]
    assert torso.centre[0] + torso.size[0] / 2 == pytest.approx(-0.12)


def test_the_walk_knows_how_far_the_body_and_the_ledge_stick_out() -> None:
    walk = WalkConfig()
    assert named(parts())["operator_torso"].centre[0] == pytest.approx(-walk.behind_m)
    for s in parts():
        reach = np.abs(np.array(rotation(s.rpy))) @ (np.array(s.size) / 2)
        if any(word in s.kind for word in ("ledge", "guide", "board")):
            assert s.centre[0] + reach[0] <= walk.ledge_reach_m[0] and abs(s.centre[1]) + reach[1] <= walk.ledge_reach_m[1]
            assert walk.ledge_band_m[0] < s.centre[2] - reach[2] and s.centre[2] + reach[2] < walk.ledge_band_m[1]
        else:
            assert math.hypot(s.centre[0] + walk.behind_m, abs(s.centre[1]) + reach[1]) <= walk.radius_m


def test_everything_turns_with_the_dock_pose() -> None:
    turned = DockPose(0.0, (3.0, 1.0, 1.4), math.pi / 2, (0.0, 0.0, 0.0), True)
    for a, b in zip(parts(), body(turned), strict=True):
        assert b.centre == pytest.approx((3.0 - a.centre[1], 1.0 + a.centre[0], 1.4 + a.centre[2]), abs=2e-4)
        assert np.array(rotation(b.rpy)) == pytest.approx(np.array(rotation((0, 0, math.pi / 2))) @ np.array(rotation(a.rpy)), abs=1e-3)


def test_the_drone_fits_the_seat() -> None:
    frame, config = load(Path(__file__).parents[2] / "config/airframes/buzz_100.toml"), BodyConfig()
    assert (config.drone_width_m, config.drone_height_m) == (frame.geometry.outer_width_m, frame.geometry.body_height_m)
    for x, y in ((-0.05, -0.05), (0.05, 0.05), (0.0, 0.052), (0.052, 0.0), (-0.1, 0.0)):
        assert top_below(y, x) == pytest.approx(SEAT_Z, abs=2e-4)
    assert config.board_x < -config.drone_width_m / 2 and config.board_x == pytest.approx(-0.11)


def test_the_guides_open_like_a_funnel_on_all_sides() -> None:
    for y, x in ((0.0655, 0.0), (-0.0655, 0.0), (0.0, 0.0655), (0.0, -0.0655)):   # half way up
        assert top_below(y, x) == pytest.approx(SEAT_Z + 0.0125, abs=5e-4)
    assert top_below(0.0775) == pytest.approx(SEAT_Z + 0.0245, abs=1e-3)
    assert top_below(0.0655, -0.10) == pytest.approx(SEAT_Z + 0.0125, abs=5e-4)   # they reach back to the board
    plain = BodyConfig(guides=False)
    assert not [s for s in parts(plain) if "guide" in s.kind] and top_below(0.0655, config=plain) < -1.0


def test_tags_match_another_source() -> None:
    """Printed by OpenCV 4.6 from its own table of the same family, rows from the top, 1 is white. OpenCV turns every tag upside down."""
    known = ("0000000000010000001101000000101000001100010111000101011000000000", "0000000001001000010110100000110000011110011101000011011000000000",
             "0000000000111000000100000100100000000010001001000111011000000000")
    for number, squares in enumerate(known):
        assert "".join(str(int(v)) for v in white_squares(Marker(number, 0.02, 0, 0)).ravel()) == squares[::-1]


def test_no_tag_was_copied_wrongly() -> None:
    """The family promises at least 11 different bits between any two tags, however they are turned."""
    tags = [white_squares(Marker(i, 0.02, 0, 0)) for i in range(len(TAG36H11))]
    for i, one in enumerate(tags):
        assert not one[[0, -1], :].any() and not one[:, [0, -1]].any()   # the black border
        for j, other in enumerate(tags):
            for turn in range(4):
                if i != j or turn:
                    assert (one != np.rot90(other, turn)).sum() >= 11


def test_unknown_markers_are_refused() -> None:
    with pytest.raises(ValueError, match="family"):
        white_squares(Marker(0, 0.02, 0, 0, family="tag16h5"))
    with pytest.raises(ValueError, match="table"):
        white_squares(Marker(500, 0.02, 0, 0))


def black_at(mesh_rows: np.ndarray, y: float, z: float) -> bool:
    return bool(((mesh_rows[:, 0] <= y) & (y < mesh_rows[:, 1]) & (mesh_rows[:, 2] <= z) & (z < mesh_rows[:, 3])).any())


def test_the_specks_leave_every_marker_its_white_edge() -> None:
    config, patches = BodyConfig(), specks()
    assert len(patches) > 40 and patches == specks()  # enough to hold on to, and the same every time
    for y0, y1, z0, z1 in patches:
        assert -config.board_wide_m / 2 < y0 < y1 < config.board_wide_m / 2 and config.seat_z < z0 < z1 < config.board_top_m
        for m in config.markers:
            edge = m.side_m / 2 + m.square_m
            assert y1 < m.left_m - edge or y0 > m.left_m + edge or z1 < m.up_m - edge or z0 > m.up_m + edge


def test_the_mesh_shows_the_tags_upright_and_not_mirrored() -> None:
    corners = np.array([[float(v) for v in line.split()[1:]] for line in black_mesh().vertices]).reshape(-1, 4, 3)
    rows = np.stack([corners[..., 1].min(1), corners[..., 1].max(1), corners[..., 2].min(1), corners[..., 2].max(1)], axis=1)
    for marker in BodyConfig().markers:
        seen = [[not black_at(rows, marker.left_m + (c - 3.5) * marker.square_m, marker.up_m + (3.5 - r) * marker.square_m) for c in range(ACROSS)]
                for r in range(ACROSS)]
        # Whoever looks at the board has the operator's left on the right, so columns run towards larger y.
        assert np.array_equal(np.array(seen), white_squares(marker))
    # Front faces point away from the chest.
    first = corners[0]
    assert np.cross(first[1] - first[0], first[2] - first[0])[0] > 0


def test_the_markers_lie_on_the_board_above_the_ledge() -> None:
    config = BodyConfig()
    for m in config.markers:
        assert abs(m.left_m) + m.half_m <= config.board_wide_m / 2 and m.up_m + m.half_m <= config.board_top_m
        assert m.up_m - m.side_m / 2 > SEAT_Z + config.guides_high_m
    for a in config.markers:
        for b in config.markers:
            if a != b:   # black never touches black
                assert max(abs(a.left_m - b.left_m), abs(a.up_m - b.up_m)) - (a.side_m + b.side_m) / 2 > 0.004


def test_the_printed_picture() -> None:
    assert picture(Marker(0, 0.09, 0, 0), 5).shape == (50, 50)
    assert picture(Marker(0, 0.09, 0, 0), 5)[0, 0] == 255 and picture(Marker(0, 0.09, 0, 0), 5)[5, 5] == 0


@pytest.fixture(scope="module")
def world(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return write_world(make_world(sample(4)), tmp_path_factory.mktemp("worlds"))[0] / "world.sdf"


def test_the_operator_in_the_world_file(world: Path) -> None:
    walk = add_operator(world, "follow", seed=2, start_s=11.0)
    model = next(m for m in ET.parse(world).iter("model") if m.get("name") == "operator")
    pose = [float(v) for v in model.findtext("pose", "").split()]
    assert pose[:3] == pytest.approx(walk.place(0.0)[0], abs=1e-4)
    link = model.find("link")
    assert link is not None and link.findtext("gravity") == "false"
    touched = {c.get("name") for c in link.findall("collision")}
    assert "operator_ledge_touch" in touched and "operator_guide_front_touch" in touched and not any("leg_" in str(n) for n in touched)
    names = [e.get("name") for e in [*link.findall("collision"), *link.findall("visual")]]
    assert len(names) == len(set(names))
    settings = next(p for p in model.findall("plugin") if p.findtext("module_name") == "sim.person.mover")
    assert (settings.findtext("script"), settings.findtext("seed"), settings.findtext("start_s")) == ("follow", "2", "11.0")
    assert Path(settings.findtext("scene", "")).name == "meta.json" and (world.parent / "meshes/operator_black.obj").exists()
    start = [float(v) for v in drone_start(walk).split(",")]
    assert start[2] == pytest.approx(1.35 + DROP_M, abs=1e-3) and start[5] == pytest.approx(walk.place(0.0)[1], abs=1e-3)
    ET.fromstring(f"<sdf>{extras(walk.place(0.0))}</sdf>")
    with pytest.raises(ValueError, match="already"):
        add_operator(world, "follow")


class FreeBody:
    """What the physics engine does with a commanded speed: it moves the model by speed times step. Speaks like Gazebo's Link."""

    def __init__(self, place: tuple[tuple[float, float, float], float]) -> None:
        self.at, self.turn = np.array(place[0]), np.array(rotation((0.0, 0.0, place[1])))
        self.speed = self.spin = np.zeros(3)

    def set_linear_velocity(self, _: object, speed: tuple[float, ...]) -> None:
        self.speed = self.turn @ np.array(speed)

    def set_angular_velocity(self, _: object, spin: tuple[float, ...]) -> None:
        self.spin = np.array(spin)

    def world_pose(self, _: object) -> SimpleNamespace:
        t = self.turn
        w = math.sqrt(max(0.0, 1 + t[0, 0] + t[1, 1] + t[2, 2])) / 2
        x, y, z = (t[2, 1] - t[1, 2]) / (4 * w), (t[0, 2] - t[2, 0]) / (4 * w), (t[1, 0] - t[0, 1]) / (4 * w)
        p, r = self.at, (w, x, y, z)
        return SimpleNamespace(pos=lambda: SimpleNamespace(x=lambda: p[0], y=lambda: p[1], z=lambda: p[2]),
                               rot=lambda: SimpleNamespace(w=lambda: r[0], x=lambda: r[1], y=lambda: r[2], z=lambda: r[3]))

    def step(self, dt: float) -> None:
        self.at = self.at + self.speed * dt
        angle = float(np.linalg.norm(self.spin)) * dt
        if angle > 0:
            k = self.spin * dt / angle
            cross = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            self.turn = self.turn @ (np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * cross @ cross)


class Seconds(float):
    def total_seconds(self) -> float:
        return float(self)


def test_the_mover_keeps_the_model_on_the_walk_and_recovers_from_a_push() -> None:
    walk = Walk(make_world(sample(4)).scene, "follow", 0, WalkConfig(start_s=1.0))
    model, mover, dt = FreeBody(walk.place(0.0)), Mover(), 0.004
    mover.walk, mover.link, mover.vector, mover.last = walk, model, lambda *v: v, walk.place(0.0)
    off = []
    for i in range(1, 5000):
        mover.pre_update(SimpleNamespace(paused=False, dt=Seconds(dt), sim_time=Seconds(i * dt)), None)
        model.step(dt)
        place, yaw = walk.place(i * dt)
        off.append(max(float(np.linalg.norm(model.at - place)), float(np.abs(model.turn - np.array(rotation((0, 0, yaw)))).max())))
        if i == 3000:
            model.at = model.at + [0.005, -0.003, 0.002]
            model.turn = model.turn @ np.array(rotation((0.01, -0.01, 0.01)))
    assert max(off) < 1e-6   # the push came after the comparison, and one step later it is gone
    assert walk.place(20.0)[0] != pytest.approx(walk.place(0.0)[0], abs=1.0)


def test_the_mover_never_flings_the_drone() -> None:
    speed, spin = command((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), (5.0, 0.0, 0.0), 3.0, 0.004)
    assert np.linalg.norm(speed) == pytest.approx(3.0) and np.linalg.norm(spin) == pytest.approx(6.0)


def rows(walk: Walk, shift: float = 0.0) -> np.ndarray:
    out = []
    for t in np.arange(0.02, 30, 0.02):
        (x, y, z), yaw = walk.place(t)
        out.append([t, x + shift * (t > 20), y, z, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    return np.array(out)


def test_the_check_in_gazebo_notices_what_goes_wrong() -> None:
    walk = Walk(make_world(sample(4)).scene, "follow", 0, WalkConfig(start_s=5.0))
    assert judge(walk, rows(walk), rows(walk))["passed"]
    assert not judge(walk, rows(walk, 0.01), rows(walk))["passed"]
    assert not judge(walk, rows(walk), rows(walk, 0.02))["passed"]
    assert not judge(walk, rows(walk), rows(walk)[:5])["passed"]
