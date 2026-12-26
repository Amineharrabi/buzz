"""Drone and operator in one frame, although both drift."""

from __future__ import annotations

import math
import zlib

import link_pb2
import numpy as np
import pytest
from scenes import scan_box

import chest_pb2
from station.companion import Companion
from station.mapping.aligner import Correction
from station.mapping.mapper import Mapper
from station.mapping.scan import Camera


class FixedMapper(Mapper):
    """A mapper whose correction is given instead of found."""

    def __init__(self, fix: Correction) -> None:
        super().__init__()
        self.fix = fix

    @property
    def correction(self) -> Correction:
        return self.fix


def chest(time_s: float, at: tuple[float, float, float], yaw: float = 0.0, range_m: float | None = None) -> chest_pb2.Chest:
    out = chest_pb2.Chest(time_s=time_s, yaw=yaw)
    out.position.x, out.position.y, out.position.z = at
    if range_m is not None:
        out.range_m = range_m
    return out


def status(time_s: float, at: np.ndarray, phase: str = "going", yaw: float = 0.0) -> link_pb2.Status:
    out = link_pb2.Status(time_s=time_s, phase=phase, yaw=yaw)
    out.position.x, out.position.y, out.position.z = at.tolist()
    return out


def in_dock(mapper: Mapper, at: tuple[float, float, float] = (0.0, 0.0, 0.0), yaw: float = 0.0, time_s: float = 0.0) -> Companion:
    """The drone sits in the dock at the start of its own frame, and the operator's own tracker says at."""
    companion = Companion()
    companion.take(chest(time_s, at, yaw), mapper)
    companion.hear_drone(status(time_s, np.zeros(3), phase="arming"), mapper)
    return companion


def packed(depth: np.ndarray) -> bytes:
    """A depth picture as the sensors on the chest send it."""
    return zlib.compress(np.diff(depth.astype(np.int16), axis=1, prepend=0).astype(np.uint8).tobytes())


def test_nobody_known_nothing_sent() -> None:
    assert Companion().for_drone(Mapper(), 0) is None and Companion().home() is None


def test_without_a_common_start_nobody_knows_where_the_operator_is() -> None:
    """The station has started again in flight, or the sensors on the chest only report since takeoff. The drone keeps the last place it knew."""
    companion, mapper = Companion(), Mapper()
    for i in range(40):
        companion.take(chest(i * 0.05, (12.0, -3.0, 0.0), range_m=2.0), mapper)
        companion.hear_drone(status(i * 0.05, np.array([1.0, 0.0, 0.0])), mapper)
        assert companion.for_drone(mapper, 23) is None and companion.home() is None
    companion.hear_drone(status(2.0, np.zeros(3), phase="wait_estimate"), mapper)
    assert companion.home() == pytest.approx((0.0, 0.0, 0.0))


def test_the_drone_is_told_in_its_own_frame() -> None:
    mapper = FixedMapper(Correction(math.radians(90), (1.0, 2.0, 0.0)))  # its frame has turned and shifted against the map
    companion = in_dock(mapper, time_s=-0.05)
    for i in range(40):
        companion.take(chest(i * 0.05, (i * 0.05, 0.0, 0.0)), mapper)
    told = companion.for_drone(mapper, 0)
    where = companion.tracker.whereabouts()
    assert where
    back = mapper.fix.point((told.position.x, told.position.y, told.position.z))
    assert back == pytest.approx(np.array(where.position), abs=1e-5)
    assert (told.velocity.x, told.velocity.y) == pytest.approx((1.0, 0.0), abs=0.05)  # as in the dock: the way the chest and its nose were facing
    assert told.yaw == pytest.approx(0.0, abs=1e-6) and where.yaw == pytest.approx(math.pi / 2)
    assert not told.standing


def test_the_trail_is_sent_in_pieces_from_where_the_drone_asks() -> None:
    mapper = Mapper()
    companion = in_dock(mapper)
    for i in range(1, 400):
        companion.take(chest(i * 0.05, (i * 0.05, 0.0, 0.0)), mapper)
    first, later, end = (companion.for_drone(mapper, n) for n in (0, 8, 1000))
    assert first.first_step == 0 and len(first.steps) == companion.config.steps.most and len(first.SerializeToString()) < 250
    assert later.first_step == 8 and later.steps[0].x == pytest.approx(first.steps[-1].x + 0.5, abs=0.15)
    assert not end.steps


def test_while_the_drone_cannot_be_heard_it_still_gets_the_step_it_asked_for_last() -> None:
    mapper = Mapper()
    companion = in_dock(mapper)
    for i in range(1, 400):
        companion.take(chest(i * 0.05, (i * 0.05, 0.0, 0.0)), mapper)
    heard = status(19.0, np.zeros(3))
    heard.next_step = 7
    companion.hear_drone(heard, mapper)
    assert companion.for_drone(mapper, 0).first_step == 7


def test_a_place_that_was_corrected_is_sent_again() -> None:
    """The operator walks 6 m and the drone has all of it. Then the ranges show that they are closer than thought."""
    mapper = Mapper()
    companion = in_dock(mapper)
    time_s, has = 0.0, dict[int, tuple[float, float]]()

    def second(x: float) -> None:
        """One second of standing there, with a packet in the middle that arrives."""
        nonlocal time_s
        for _ in range(20):
            time_s += 0.05
            companion.take(chest(time_s, (x, 0.0, 0.0)), mapper)
        heard = status(time_s, np.array([x, 3.0, 0.0]))
        heard.next_step = len(has)
        companion.hear_drone(heard, mapper)
        told = companion.for_drone(mapper, heard.next_step)
        for k, step in enumerate(told.steps):
            assert told.first_step + k <= len(has)  # no gaps, or the drone would not take it
            has[told.first_step + k] = (step.x, step.y)

    for k in range(1, 25):
        second(0.25 * k)
    assert len(has) == 13 and all(y == 0.0 for _, y in has.values())
    for _ in range(40):
        assert companion.tracker.ranged(time_s, (8.0, 2.0, 0.0), 0.05, math.dist((8.0, 2.0), (6.3, 0.3)))
        second(6.0)
    knows = {number: place[:2] for number, place in companion.tracker.trail()}
    assert knows[0] == (0.0, 0.0) and knows[12][1] > 0.1
    assert has == {number: pytest.approx(place, abs=1e-5) for number, place in knows.items()}

def test_ranges_are_used_with_the_place_the_drone_had_then() -> None:
    mapper = Mapper()
    companion, rng = in_dock(mapper, (0.0, 5.0, 0.0)), np.random.default_rng(1)
    companion.start = Correction()  # both frames are those of the map here
    off = 0.0
    for i in range(1, 1200):  # the operator walks 50 m to and fro, and their own tracker stretches every way north by 5%
        t = i * 0.05
        true = np.array([0.0, 5 - abs(5 - (0.8 * t) % 10), 0.0])
        off = 0.05 * 0.8 * t
        drone = np.array([4 * math.cos(0.3 * t), 4 * math.sin(0.3 * t), 0.5])
        reach = float(np.linalg.norm(drone - true)) + rng.normal(0, 0.05) if i % 4 == 0 else None
        companion.take(chest(t, (0.0, float(true[1]) + off, 0.0), range_m=reach), mapper)
        if i % 10 == 0:
            companion.hear_drone(status(t, drone), mapper)
    where = companion.tracker.whereabouts()
    assert where and off > 2.0
    assert np.linalg.norm(np.array(where.position[:2]) - true[:2]) < 0.6
    assert companion.believed > 200


def test_ranges_from_a_gap_in_the_radio_are_not_used() -> None:
    mapper = Mapper()
    companion = in_dock(mapper)
    for i in range(1, 99):
        companion.take(chest(i * 0.05, (0.0, 0.0, 0.0), range_m=3.0), mapper)
    companion.hear_drone(status(4.9, np.array([5.0, 0.0, 0.0])), mapper)
    assert companion.believed == companion.refused == 0
    assert not companion.ranges


def test_the_dock_gives_both_the_same_start() -> None:
    """The operator has walked about before the launch, so the frame of their own tracker is anywhere."""
    companion, mapper = Companion(), Mapper()
    for i in range(40):
        companion.take(chest(i * 0.05, (12.0, -3.0, 0.1), yaw=math.radians(90)), mapper)
        if i % 10 == 9:
            companion.hear_drone(status(i * 0.05, np.array([0.01, 0.0, 0.0]), phase="arming"), mapper)
    companion.hear_drone(status(2.0, np.array([0.5, 0.0, 0.0]), phase="climbing"), mapper)
    for i in range(40, 80):  # then one metre ahead, and turned to the left
        companion.take(chest(i * 0.05, (12.0, -3.0 + min(1.0, 0.05 * (i - 39)), 0.1), yaw=math.radians(min(180, 90 + 5 * (i - 39)))), mapper)
    where = companion.tracker.whereabouts()
    assert where and where.position == pytest.approx((1.01, 0.0, 0.0), abs=0.02)
    assert where.yaw == pytest.approx(math.radians(90), abs=1e-3)


def test_a_second_launch_starts_afresh() -> None:
    companion, mapper = Companion(), Mapper()
    companion.take(chest(500.0, (0.0, 0.0, 0.0)), mapper)
    companion.hear_drone(status(500.0, np.array([7.0, 0.0, 0.0])), mapper)
    companion.take(chest(3.0, (30.0, 5.0, 0.0), yaw=1.0), mapper)  # its clock has started again, and so has its frame
    companion.hear_drone(status(3.0, np.zeros(3), phase="wait_estimate"), mapper)
    companion.take(chest(3.05, (30.0, 5.0, 0.0), yaw=1.0), mapper)
    assert companion.home() == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)


def test_a_message_that_makes_no_sense_changes_nothing() -> None:
    """The operator's own tracker loses its place just when a picture is due. That used to end the station."""
    mapper = Mapper()
    for i in range(24):
        mapper.add(scan_box(i, (0.0, 0.0, 0.0), i * math.pi / 6, ((-2.0, -2.0, -1.3), (3.0, 2.0, 1.3))))
    companion = in_dock(mapper)
    before = companion.home()
    for k, (time_s, at, yaw) in enumerate([(1.0, (math.nan, 0.0, 0.0), 0.0), (1.1, (0.0, math.inf, 0.0), 0.0), (1.2, (0.0, 0.0, 0.0), math.nan), (math.nan, (0.0, 0.0, 0.0), 0.0)]):
        message = chest(time_s, at, yaw, range_m=1.0)
        message.packed = packed(scan_box(k, (0.0, 0.0, 0.0), 0.3, ((-2.0, -2.0, -1.3), (3.0, 2.0, 1.3))).depth)
        companion.take(message, mapper)
    assert companion.home() == before and companion.pictures == 0 and not companion.ranges
    assert all(math.isfinite(entry[0]) for entry in companion.lately)  # nor does it become part of the next start


@pytest.mark.parametrize("echoes", [0.0, 0.1])
def test_dust_does_not_spoil_a_picture(echoes: float) -> None:
    """One pixel in ten shows a speck of dust in the air. Then hardly any piece of wall is free of them, and in seven of 23 buildings the pictures
    were of no use at all."""
    mapper, room, rng = Mapper(), ((-2.0, -2.0, -1.3), (3.0, 2.0, 1.3)), np.random.default_rng(3)
    for i in range(24):
        mapper.add(scan_box(i, (0.0, 0.0, 0.0), i * math.pi / 6, room))
    companion = in_dock(mapper)
    message = chest(0.05, (0.2, 0.1, 0.0), 0.6)  # where their own tracker thinks they are
    depth = scan_box(99, (0.0, 0.0, 0.0), 0.6, room, noise=0.01).depth
    message.packed = packed(np.where(rng.random(depth.shape) < echoes, (depth * rng.uniform(0.1, 0.8, depth.shape)).astype(depth.dtype), depth))
    companion.tracker.unsure(0.3, 0.05)
    companion.take(message, mapper)
    # The picture was taken with the drone's camera. The one on the chest sits somewhere else on its wearer, so to them it looks as if they stood that far away.
    ahead, up = Camera().mount[0], Camera().mount[2] - companion.config.picture.mount[2]
    there = (ahead * math.cos(0.6), ahead * math.sin(0.6), up)
    assert companion.pictures == 1 and companion.home() == pytest.approx(there, abs=0.05)


def walked(companion: Companion, mapper: Mapper, from_s: float, to_s: float, drift: float = 0.0) -> None:
    """At 1 m/s along x, while the operator's own tracker slides sideways. Its frame began somewhere else."""
    for i in range(round(from_s * 20) + 1, round(to_s * 20) + 1):
        companion.take(chest(i * 0.05, (12.0, -3.0 + i * 0.05, 0.0), yaw=math.radians(90) + drift), mapper)


def test_a_station_that_starts_again_in_flight_goes_on_where_it_was() -> None:
    mapper = Mapper()
    first = in_dock(mapper, (12.0, -3.0, 0.0), yaw=math.radians(90))
    walked(first, mapper, 0.0, 10.0)
    first.hear_drone(status(10.0, np.array([5.0, 0.0, 0.0])), mapper)
    known = first.remember(77)
    assert known and known.drone == 77 and known.place == pytest.approx((10.0, 0.0, 0.0), abs=0.01)

    second = Companion()
    second.known = known
    walked(second, mapper, 16.0, 17.0)  # it was gone for 6 s
    assert second.for_drone(mapper, 21) is None
    heard = status(17.0, np.array([5.0, 0.0, 0.0]))
    heard.next_step = 21
    second.hear_drone(heard, mapper)
    walked(second, mapper, 17.0, 19.0)
    told = second.for_drone(mapper, 21)
    assert (told.position.x, told.position.y) == pytest.approx((19.0, 0.0), abs=0.05)
    assert told.sigma_m > 0.9            # too much to go looking for the dock, until ranges or pictures say more
    assert told.first_step == 21 and told.steps[0].x == pytest.approx(10.0, abs=0.1)  # where the drone's own trail ends


@pytest.mark.parametrize("gone_s, moved_m", [(200.0, 0.0), (6.0, 60.0), (-5.0, 0.0)])
def test_a_station_that_was_gone_too_long_does_not_guess(gone_s: float, moved_m: float) -> None:
    """Nor if the operator's own tracker is somewhere else now: it has started again as well."""
    mapper = Mapper()
    first = in_dock(mapper)
    known = first.remember(77)
    second = Companion()
    second.known = known
    second.take(chest(gone_s, (moved_m, 0.0, 0.0)), mapper)
    second.hear_drone(status(gone_s, np.zeros(3)), mapper)
    assert second.home() is None and second.known is None


def test_when_the_drone_starts_again_the_old_place_means_nothing() -> None:
    mapper = Mapper()
    companion = in_dock(mapper)
    walked(companion, mapper, 0.0, 5.0)
    companion.forget()
    assert companion.home() is None and companion.for_drone(mapper, 0) is None and companion.remember(1) is None
