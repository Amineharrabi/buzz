"""What the station finds on its map: where something is warm, and where there is room to stand together. In made-up rooms."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

import link_pb2
import numpy as np
import pytest
from scenes import CAMERA, Box, scan_box

from station.link import to_scan
from station.mapping.aligner import Correction
from station.mapping.layout import Cell, Layout
from station.mapping.mapper import FREE, SOLID, UNKNOWN, Mapper, MapperConfig
from station.mapping.scan import SILENT, STEP_M, Scan, pixel_rays, quantise
from station.phone.view import MarkerKind
from station.watching import open_space
from station.watching.heat import HeatConfig, HeatFinder, hidden, warm_pixels
from station.watching.open_space import OpenSpace, find, good_ground
from station.watching.watcher import Watcher

ROOM: Box = ((-3.0, -3.0, 0.0), (3.0, 3.0, 2.6))
SCAN_S = 0.6
Point = tuple[float, float, float]


def box(x: float, y: float, size: Point = (0.4, 0.4, 1.0), z: float = 0.0) -> Box:
    """Something that stands on the floor, or higher up."""
    return (x - size[0] / 2, y - size[1] / 2, z), (x + size[0] / 2, y + size[1] / 2, z + size[2])


def runs(warm: np.ndarray, kelvin: int = 20) -> bytes:
    """As buzz::WarmSpots writes them."""
    out = []
    for row in np.flatnonzero(warm.any(axis=1)):
        edges = np.flatnonzero(np.diff(np.concatenate([[False], warm[row], [False]]).astype(int)))
        out += [(int(row), int(a), int(b - a), kelvin) for a, b in zip(edges[::2], edges[1::2], strict=True)]
    return bytes(value for run in out[:30] for value in run)


def picture(seq: int, at: Point, yaw: float, things: list[Box], room: Box = ROOM, rim: int = 0) -> Scan:
    """What the drone sees of warm things in a room. rim: so many pixels around them look warm as well."""
    scan = scan_box(seq, at, yaw, room)
    rays, (c, s) = pixel_rays(CAMERA), (math.cos(yaw), math.sin(yaw))
    look = np.stack([c * rays[:, 0] - s * rays[:, 1], s * rays[:, 0] + c * rays[:, 1], rays[:, 2]], axis=-1)
    look = np.where(np.abs(look) < 1e-9, 1e-9, look)
    eye = np.array(at) + [c * CAMERA.mount[0], s * CAMERA.mount[0], CAMERA.mount[2]]
    nearest = np.full(len(look), np.inf)
    for low, high in things:
        a, b = (np.array(low) - eye) / look, (np.array(high) - eye) / look
        enter, leave = np.minimum(a, b).max(axis=1), np.maximum(a, b).min(axis=1)
        nearest = np.where((enter <= leave) & (enter > 0), np.minimum(nearest, enter), nearest)
    depth = quantise(nearest.reshape(scan.depth.shape), 5.0)
    warm = depth < scan.depth
    for _ in range(rim):
        wide = np.pad(warm, 1)
        warm = wide[1:-1, 1:-1] | wide[:-2, 1:-1] | wide[2:, 1:-1] | wide[1:-1, :-2] | wide[1:-1, 2:]
    return replace(scan, time_s=seq * SCAN_S, depth=np.minimum(depth, scan.depth), warm=runs(warm))


@dataclass
class Flight:
    """The map and the heat finder, fed like at the station."""

    mapper: Mapper = field(default_factory=lambda: Mapper(MapperConfig(aligner=None), CAMERA))
    finder: HeatFinder = field(default_factory=lambda: HeatFinder(CAMERA))
    seq: int = 0

    def __post_init__(self) -> None:
        self.nothing = Layout(0.1, self.mapper.layout.origin, self.mapper.layout.shape)  # as long as nothing was drawn

    def see(self, at: Point, towards: tuple[float, float], things: list[Box], rim: int = 0, spoil: bool = False) -> None:
        """One picture. spoil: as if the drone had left all the echoes from thick dust in it, close to its nose."""
        scan = picture(self.seq, at, math.atan2(towards[1] - at[1], towards[0] - at[0]), things, rim=rim)
        self.mapper.add(scan)
        self.mapper.refresh()
        if spoil:
            rng = np.random.default_rng(self.seq)
            echo = np.round((0.1 + 1.5 * rng.random(scan.depth.shape) ** 2) / STEP_M).astype(np.uint8)
            scan = replace(scan, depth=np.where(rng.random(scan.depth.shape) < 0.2, echo, scan.depth).astype(np.uint8))
        self.finder.take(scan, self.mapper.correction, self.mapper.layout)
        self.seq += 1

    def places(self) -> list[tuple[int, Point]]:
        return [(m.id, m.at) for m in self.finder.markers()]


def level(a: Point, b: tuple[float, float]) -> float:
    return math.dist(a[:2], b)


# Heat


def test_something_warm_gets_a_marker_once_it_was_seen_from_three_places() -> None:
    flight, stove = Flight(), box(2.0, 0.5)
    for k in range(12):  # turning on the spot shows it often, but from one place only
        flight.see((-1.0, 0.0, 1.0), (2.0, 0.5 + 0.1 * (k % 3)), [stove])
    flight.see((-0.65, 0.0, 1.0), (2.0, 0.5), [stove])
    assert not flight.places()
    flight.see((-0.3, 0.0, 1.0), (2.0, 0.5), [stove])
    ((number, at),) = flight.places()
    assert level(at, (1.8, 0.5)) < 0.1 and 0.2 < at[2] < 0.8  # the side that faces the drone
    for k in range(10):
        flight.see((1.0, -0.4 * k, 1.0), (2.0, 0.5), [stove])
    ((again, at),) = flight.places()
    assert again == number and level(at, (2.0, 0.5)) < 0.3


def test_every_warm_thing_gets_its_own_marker() -> None:
    flight, things = Flight(), [box(2.0, 1.5), box(2.0, -1.5), box(-2.0, 0.0)]
    for k in range(4):
        for thing in things:
            flight.see((0.4 * k - 0.6, 0.0, 1.0), (thing[0][0], thing[0][1]), things)
    assert len({number for number, _ in flight.places()}) == 3
    for thing in things:
        assert sum(level(at, (thing[0][0] + 0.2, thing[0][1] + 0.2)) < 0.4 for _, at in flight.places()) == 1


@pytest.mark.parametrize("warm", [b"\x01", b"12345", b"\xff" * 400, bytes([43, 0, 5, 9]), bytes([0, 50, 7, 9]), bytes([3, 3, 0, 9]), bytes(120), bytes(range(256)) * 200,
                                  np.random.default_rng(1).bytes(4000)],
                         ids=["one byte", "odd", "all ones", "row", "column", "no pixels", "zeros", "long", "noise"])
def test_bytes_that_make_no_sense_do_no_harm(warm: bytes) -> None:
    flight = Flight()
    for k in range(4):
        scan = replace(picture(k, (0.4 * k - 1.0, 0.0, 1.0), 0.0, []), warm=warm)
        flight.finder.take(scan, Correction(), flight.nothing)
        flight.finder.take(replace(scan, depth=np.zeros_like(scan.depth)), Correction(), flight.nothing)
    assert len(flight.finder.places) <= HeatConfig().most


def test_runs_that_do_not_fit_are_left_out_and_the_others_count() -> None:
    warm = warm_pixels(bytes([2, 50, 6, 20, 2, 51, 6, 20, 43, 0, 1, 20, 42, 0, 1, 20]), CAMERA)
    assert sorted(zip(*np.nonzero(warm), strict=True)) == [(2, c) for c in range(50, 56)] + [(42, 0)]
    assert not warm_pixels(bytes([2, 50, 6, 20, 7]), CAMERA).any()  # then nobody knows where a run begins


def test_heat_without_a_depth_is_a_direction_and_not_a_place() -> None:
    flight, stove = Flight(), box(2.0, 0.0)
    for k in range(6):
        scan = picture(k, (0.4 * k - 1.5, 0.0, 1.0), 0.0, [stove])
        flight.finder.take(replace(scan, depth=np.where(warm_pixels(scan.warm, CAMERA), SILENT, scan.depth).astype(np.uint8)), Correction(), flight.nothing)
    assert not flight.finder.places


def test_a_minute_in_front_of_one_thing_costs_no_more_than_the_first_seconds() -> None:
    flight, stove, rng, sizes = Flight(), box(2.0, 0.0), np.random.default_rng(2), []
    for _ in range(200):
        flight.see((0.3 * float(rng.normal()), 0.3 * float(rng.normal()), 1.0), (2.0, 0.0), [stove], rim=1)
        sizes.append((len(flight.finder.places), sum(p.cells.nbytes + 24 * len(p.views) for p in flight.finder.places)))
    assert len(flight.places()) == 1, flight.places()
    assert sizes[-1][0] <= 2 and sizes[-1][1] < 1.1 * sizes[140][1]


@pytest.mark.parametrize("rim, dust", [(1, False), (0, True)])
def test_the_marker_is_on_the_thing_and_not_on_the_wall_behind_or_in_the_dust(rim: int, dust: bool) -> None:
    flight, stove = Flight(), box(0.5, 0.0, (0.4, 0.4, 0.8))  # 2.5 m in front of the wall
    for k in range(12):
        flight.see((-2.0, 0.35 * (k % 6) - 0.9, 1.0), (0.5, 0.0), [stove], rim, dust)
    ((_, at),) = flight.places()
    assert level(at, (0.4, 0.0)) < 0.25


def test_an_echo_from_dust_is_not_a_thing() -> None:
    """Warm pixels whose depth ends in mid-air. The map knows that there is nothing."""
    flight = Flight()
    for k in range(8):
        flight.see((0.35 * k - 2.0, 0.0, 1.0), (3.0, 0.0), [])
    warm = np.zeros((CAMERA.height, CAMERA.width), dtype=bool)
    warm[20:23, 27:30] = True
    believed = HeatFinder(CAMERA)
    for k in range(4):
        scan = picture(20 + k, (0.35 * k - 2.0, 0.0, 1.0), 0.0, [])
        scan = replace(scan, warm=runs(warm), depth=np.where(warm, round((1.5 - 0.35 * k) / STEP_M), scan.depth).astype(np.uint8))  # always at the same place
        flight.finder.take(scan, Correction(), flight.mapper.layout)
        believed.take(scan, Correction(), flight.nothing)
    assert believed.markers() and not flight.places()


def test_a_reflection_behind_a_known_wall_is_not_believed() -> None:
    """A mirror shows a warm thing as far behind the wall as it is in front of it."""
    flight, mirrored, beyond = Flight(), box(4.5, 0.5), ((-3.0, -3.0, 0.0), (9.0, 3.0, 2.6))
    looks = [picture(k, (0.4 * k - 1.0, 0.0, 1.0), 0.0, [mirrored], beyond) for k in range(5)]
    for scan in looks:
        flight.finder.take(scan, Correction(), flight.nothing)
    assert len(flight.places()) == 1  # without a map it looks like any other thing
    flight = Flight()
    for k in range(5):
        flight.see((0.4 * k - 1.0, 0.0, 1.0), (3.0, 0.0), [])
    for scan in looks:
        flight.finder.take(scan, Correction(), flight.mapper.layout)
    assert not flight.places() and not flight.finder.places


def test_a_reflection_that_was_seen_before_its_wall_gets_no_marker_either() -> None:
    known, mirrored, beyond = Flight(), box(4.5, 0.5), ((-3.0, -3.0, 0.0), (9.0, 3.0, 2.6))
    for k in range(5):
        known.see((0.4 * k - 1.0, 0.0, 1.0), (3.0, 0.0), [])
    finder = HeatFinder(CAMERA)
    for k in range(5):
        early = k < 2
        finder.take(picture(k, (0.4 * k - 1.0, 0.0, 1.0), 0.0, [mirrored], beyond), Correction(), known.nothing if early else known.mapper.layout)
    finder.take(picture(9, (1.0, 0.0, 1.0), 0.0, []), Correction(), known.mapper.layout)
    assert finder.places and not finder.markers()


@pytest.mark.parametrize("x, behind", [(3.0, False), (3.15, False), (3.25, False), (3.9, True)])
def test_a_wall_hides_what_is_behind_it_but_not_itself(x: float, behind: bool) -> None:
    """Drift makes walls 30 cm thick on the map. Seen from beside it, a ray is inside such a wall for almost a metre before it ends at its surface."""
    layout, cells = Layout(0.1, (-5.0, -5.0), (120, 100)), np.full((120, 100), Cell.FREE, dtype=np.uint8)
    cells[79:82] = Cell.WALL  # x from 2.9 to 3.2
    layout.update([(0.0, cells)])
    assert hidden(layout, np.array([2.5, -3.0, 1.0]), np.array([[x, 0.5, 0.8]]), HeatConfig().behind_m).tolist() == [behind]


def test_a_warm_wall_is_believed_also_from_beside_it() -> None:
    """The view along a wall touches it long before it ends at the warm place."""
    flight, plate = Flight(), box(2.95, 0.0, (0.08, 0.8, 0.6), 0.6)
    for k in range(6):
        flight.see((2.4, -2.6 + 0.35 * k, 1.0), (2.9, 0.0), [plate])
    ((_, at),) = flight.places()
    assert level(at, (2.9, 0.0)) < 0.4


def test_a_marker_keeps_its_number_while_it_moves_with_the_correction() -> None:
    """The drone's position slides away by 40 cm, and the map notices. Then the position jumps by 70 cm more."""
    flight, stove = Flight(), box(2.0, 0.0)
    place, seq = [], 0
    for offset in [0.0] * 4 + [0.1, 0.2, 0.3] + [0.4] * 12 + [1.1] * 24:
        scan = picture(seq, (0.4 * (seq % 4) - 1.0, 0.0, 1.0), 0.0, [stove])
        flight.finder.take(scan, Correction(0.0, (0.0, offset, 0.0)), flight.nothing)
        place.append(flight.places())
        seq += 1
    assert {number for places in place[4:] for number, _ in places} == {1} and all(len(places) == 1 for places in place[4:])
    assert place[4][0][1][1] == pytest.approx(0.0, abs=0.05)
    assert place[18][0][1][1] == pytest.approx(0.4, abs=0.15)
    assert place[-1][0][1][1] == pytest.approx(1.1, abs=0.1)


def test_two_that_turn_out_to_be_one_become_one() -> None:
    flight, left, right = Flight(), box(2.6, 1.0, (0.4, 0.5, 0.8)), box(2.6, -1.0, (0.4, 0.5, 0.8))
    for k in range(4):
        flight.see((0.35 * k - 1.0, 1.0, 1.0), (2.6, 1.0), [left])
        flight.see((0.35 * k - 1.0, -1.0, 1.0), (2.6, -1.0), [right])
    assert [number for number, _ in flight.places()] == [1, 2]
    whole = box(2.6, 0.0, (0.4, 2.5, 0.8))
    for k in range(4):
        flight.see((0.35 * k - 1.0, 0.0, 1.0), (2.6, 0.0), [whole])
    ((number, at),) = flight.places()
    assert number == 1 and level(at, (2.4, 0.0)) < 0.3


@pytest.mark.parametrize("step_m", [0.05, 0.15, 0.5, 1.2])
def test_something_warm_that_moves_away_leaves_one_marker_and_is_not_followed(step_m: float) -> None:
    flight = Flight()
    for k in range(5):
        flight.see((-2.5, 0.35 * k - 0.7, 1.0), (2.0, -2.0), [box(2.0, -2.0)])
    ((number, first),) = flight.places()
    walked = 0
    while (y := -2.0 + step_m * (walked + 1)) < 2.5:
        walked += 1
        flight.see((-2.5, 0.35 * (walked % 5) - 0.7, 1.0), (2.0, y), [box(2.0, y)])
        ((still, at),) = flight.places()
        assert still == number and level(at, (first[0], first[1])) < 0.6
    for k in range(10):  # it has left the room
        flight.see((-2.5, 0.35 * (k % 5) - 0.7, 1.0), (2.0, 0.0), [])
    assert [n for n, _ in flight.places()] == [number]


def test_where_it_comes_to_rest_the_marker_goes() -> None:
    """One thing never has two markers, and the one it has is where it was seen last."""
    flight = Flight()
    for k in range(5):
        flight.see((-2.5, 0.35 * k - 0.7, 1.0), (2.0, -2.0), [box(2.0, -2.0)])
    ((number, _),) = flight.places()
    for k in range(1, 9):
        flight.see((-2.5, 0.35 * (k % 5) - 0.7, 1.0), (2.0, -2.0 + 0.45 * k), [box(2.0, -2.0 + 0.45 * k)])
    for k in range(30):
        ((still, at),) = flight.places()
        assert still == number and level(at, (1.8, -2.0)) < 0.6 or k * SCAN_S > HeatConfig().rest_s - 1.0
        flight.see((-2.5, 0.35 * (k % 5) - 0.7, 1.0), (2.0, 1.6), [box(2.0, 1.6)])
    ((still, at),) = flight.places()
    assert still == number and level(at, (1.8, 1.6)) < 0.2


def test_what_is_found_later_where_something_warm_once_passed_gets_its_own_marker() -> None:
    flight = Flight()
    for k in range(5):
        flight.see((-2.5, 0.35 * k - 0.7, 1.0), (2.0, -2.0), [box(2.0, -2.0)])
    for k in range(1, 9):
        flight.see((-2.5, 0.35 * (k % 5) - 0.7, 1.0), (2.0, -2.0 + 0.45 * k), [box(2.0, -2.0 + 0.45 * k)])
    flight.seq += 30  # looks elsewhere
    for k in range(5):
        flight.see((-2.5, 0.35 * k - 0.7, 1.0), (2.0, 0.5), [box(2.0, 0.5)])
    assert [number for number, _ in flight.places()] == [1, 2]


def test_warm_pixels_come_with_the_scan() -> None:
    scan = scan_box(1, (0.0, 0.0, 1.0), 0.6, ROOM)
    message = link_pb2.Scan(depth=scan.depth.tobytes(), warm=bytes([1, 2, 3, 20]))
    assert to_scan(link_pb2.Scan.FromString(message.SerializeToString()), CAMERA).warm == bytes([1, 2, 3, 20])
    assert Correction(0.2).scan(to_scan(message, CAMERA)).warm == bytes([1, 2, 3, 20])
    assert to_scan(link_pb2.Scan(depth=scan.depth.tobytes()), CAMERA).warm == b""


# Open spaces


def plan(*rooms: tuple[int, int, int, int], shape: tuple[int, int] = (200, 200)) -> np.ndarray:
    """Free rooms with a wall around them, given in cells: first column and row, and the ones after the last."""
    cells = np.zeros(shape, dtype=np.uint8)
    for x0, y0, x1, y1 in rooms:
        cells[x0 - 1:x1 + 1, y0 - 1:y1 + 1] = Cell.WALL
        cells[x0:x1, y0:y1] = Cell.FREE
    return cells


def drawn(*floors: np.ndarray) -> Layout:
    layout = Layout(0.1, (-5.0, -8.0), floors[0].shape)
    layout.update([(2.8 * k, cells) for k, cells in enumerate(floors)])
    return layout


def test_the_middle_of_a_room_is_an_open_space() -> None:
    (space,) = find(drawn(plan((20, 40, 61, 81))))
    assert space.storey == 0 and space.radius_m == pytest.approx(2.0, abs=0.06)
    assert space.at == pytest.approx((-5.0 + 4.05, -8.0 + 6.05), abs=0.06)
    assert not find(drawn(plan((20, 40, 47, 140))))  # 2.7 m wide


@pytest.mark.parametrize("kind", [Cell.UNKNOWN, Cell.WALL, Cell.OBSTACLE, Cell.HOLE])
def test_nothing_may_be_in_the_way(kind: Cell) -> None:
    cells = plan((20, 40, 80, 81))
    cells[60, 60] = kind
    (space,) = find(drawn(cells))
    assert math.dist(space.at, (-5.0 + 6.05, -8.0 + 6.05)) >= space.radius_m > 1.5
    cells[35:45, 58:63] = kind
    assert not find(drawn(cells))


def test_few_are_shown_and_far_apart() -> None:
    upstairs = plan((10, 10, 42, 42))
    spaces = find(drawn(plan((10, 10, 180, 180)), upstairs))
    ground = [s for s in spaces if s.storey == 0]
    assert len(ground) == 3 and [s.storey for s in spaces] == [0, 0, 0, 1]
    assert ground[0].radius_m > 8 and [s.radius_m for s in ground] == sorted((s.radius_m for s in ground), reverse=True)
    assert all(math.dist(a.at, b.at) >= 4.0 for a in ground for b in ground if a is not b)


def test_a_space_stays_where_it_is_unless_there_is_much_more_room_elsewhere() -> None:
    small, large = (10, 10, 45, 45), (60, 10, 100, 50)
    (before,) = find(drawn(plan(small)))
    assert find(drawn(plan(small, large)), before=[replace(before, at=(before.at[0] - 0.1, before.at[1]))])[0].at[0] == pytest.approx(before.at[0] - 0.1)
    assert find(drawn(plan(small, large)))[0].at[0] > 1.0
    assert find(drawn(plan(small, (60, 10, 130, 80))), before=[before])[0].at[0] > 1.0
    assert not find(drawn(plan((10, 10, 30, 30))), before=[before])  # a wall was found right across it


def standing(ceiling: tuple[slice, slice] = (slice(100, 160), slice(100, 160))) -> Mapper:
    """A map of floor everywhere, a street and a building of 6 x 6 m, with free space above it up to the ceilings, where there are any."""
    mapper = Mapper(MapperConfig(size=(26.0, 26.0, 8.0), aligner=None), CAMERA)
    floor = -int(mapper.first[2]) - 1
    mapper.state[:, :, floor] = SOLID
    mapper.state[:, :, floor + 1:floor + 27] = FREE
    mapper.state[(*ceiling, floor + 27)] = SOLID
    mapper.touched = (np.array([0, 0]), np.array([259, 259]))
    mapper.refresh()
    return mapper


def test_the_street_is_not_an_open_space() -> None:
    mapper = standing()
    assert len(find(mapper.layout)) == 3
    spaces = find(mapper.layout, good_ground(mapper))
    assert spaces and all(-3.0 <= s.at[k] - s.radius_m and s.at[k] + s.radius_m <= 3.0 for s in spaces for k in (0, 1))


def test_without_a_ceiling_nobody_knows_where_the_building_is() -> None:
    mapper = standing((slice(100, 105), slice(100, 105)))
    assert mapper.layout.storeys and not find(mapper.layout, good_ground(mapper))
    assert good_ground(Mapper(MapperConfig(aligner=None), CAMERA)) == {}


def test_floor_that_was_not_seen_is_not_open() -> None:
    """On the floor plan it is as free as the rest: the drone has only looked across it."""
    mapper = standing()
    floor = -int(mapper.first[2]) - 1
    (first, *_) = find(mapper.layout, good_ground(mapper))
    specks = np.random.default_rng(3).random((60, 60)) < 0.05
    mapper.state[100:160, 100:160, floor][specks] = FREE  # rays that graze a floor take single cells out of it
    mapper.state[100:160, 100:160, floor][20:25, 20:25] = UNKNOWN
    mapper.refresh()
    assert np.all(mapper.layout.storeys[0].cells[121:124, 121:124] == Cell.FREE)
    (space, *_) = find(mapper.layout, good_ground(mapper))
    assert 1.5 <= space.radius_m < first.radius_m - 0.3
    assert math.dist(space.at, (-0.75, -0.75)) > space.radius_m - 0.1


def test_the_largest_map_takes_little_time() -> None:
    """The whole grid of the mapper, with three storeys of a building that is larger than any a drone gets around in."""
    rooms = [(100 + 50 * i, 100 + 50 * k, 145 + 50 * i, 145 + 50 * k) for i in range(4) for k in range(4)]
    layout, took = drawn(*[plan(*rooms, shape=(440, 440))] * 3), []
    for _ in range(5):
        started = time.perf_counter()
        assert len(find(layout)) == 9
        took.append(time.perf_counter() - started)
    assert min(took) < 0.03


# Markers for the phone


@dataclass
class Commander:
    mapper: Mapper


def flown(commander: Commander, watcher: Watcher, things: list[Box], first: int = 0) -> None:
    for k in range(24):
        corner = k * math.pi / 12  # once around the room, or nobody has seen the floor in its middle
        scan = picture(first + k, (1.4 * math.cos(corner), 1.4 * math.sin(corner), 1.2), corner + (0.0 if k % 2 else math.pi), things)
        commander.mapper.add(scan)
        watcher.take(scan)
        commander.mapper.refresh()


def test_the_phone_gets_both_kinds_of_markers() -> None:
    commander = Commander(Mapper(MapperConfig(aligner=None), CAMERA))
    watcher = Watcher(commander)
    assert watcher.markers() == ()
    flown(commander, watcher, [box(2.7, 0.0)])
    markers = watcher.markers()
    assert {m.kind for m in markers} == {MarkerKind.HEAT, MarkerKind.OPEN_SPACE} and len({m.id for m in markers}) == len(markers)
    (heat,) = [m for m in markers if m.kind is MarkerKind.HEAT]
    assert level((*heat.at, 0.0), (2.5, 0.0)) < 0.3 and all(m.storey == commander.mapper.layout.storeys[0].number for m in markers)
    assert watcher.markers() == markers


def test_a_new_map_starts_without_markers_and_never_uses_a_number_again() -> None:
    commander = Commander(Mapper(MapperConfig(aligner=None), CAMERA))
    watcher = Watcher(commander)
    flown(commander, watcher, [box(2.7, 0.0)])
    old = watcher.markers()
    commander.mapper = Mapper(MapperConfig(aligner=None), CAMERA)
    assert old and watcher.markers() == ()
    flown(commander, watcher, [box(2.7, 0.0)])
    assert watcher.markers() and not {m.id for m in old} & {m.id for m in watcher.markers()}


def test_spaces_are_only_looked_for_when_the_map_has_changed_and_keep_their_numbers(monkeypatch: pytest.MonkeyPatch) -> None:
    commander, asked = Commander(Mapper(MapperConfig(aligner=None), CAMERA)), []
    watcher, layout = Watcher(commander), commander.mapper.layout
    answers = [[OpenSpace(0, (1.0, 1.0), 2.0)], [OpenSpace(0, (9.0, 9.0), 3.0), OpenSpace(0, (1.5, 1.0), 2.5)], []]

    def answer(_layout: Layout, _ground: dict[int, np.ndarray], before: list[OpenSpace], _config: object) -> list[OpenSpace]:
        asked.append(before)
        return answers[len(asked) - 1]

    monkeypatch.setattr(open_space, "find", answer)
    numbers = []
    for version in (1, 2, 3):
        layout.version = version
        numbers.append([(m.id, m.at) for m in watcher.markers()])
        watcher.markers()
    assert numbers == [[(1, (1.0, 1.0))], [(2, (9.0, 9.0)), (1, (1.5, 1.0))], []]
    assert asked == [[], answers[0], answers[1]]


def test_heat_upstairs_is_marked_upstairs() -> None:
    commander = Commander(Mapper(MapperConfig(aligner=None), CAMERA))
    watcher, above = Watcher(commander), ((-3.0, -3.0, 2.8), (3.0, 3.0, 5.4))
    for floor, room in ((0.0, ROOM), (2.8, above)):
        for k in range(24):
            scan = picture(k, (0.35 * (k % 4) - 0.5, 0.0, floor + 1.2), k * math.pi / 6, [box(2.7, 0.0, z=2.8)] if floor else [], room)
            commander.mapper.add(scan)
            watcher.take(scan)
        commander.mapper.refresh()
    watcher.take(picture(99, (0.0, 0.0, 4.0), 0.0, [], above))
    (heat,) = [m for m in watcher.markers() if m.kind is MarkerKind.HEAT]
    assert heat.storey == commander.mapper.layout.storeys[1].number
