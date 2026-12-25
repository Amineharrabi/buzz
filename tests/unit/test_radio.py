"""The simulated radio, checked against published measurements and simple arithmetic."""

from __future__ import annotations

import numpy as np
import pytest

from sim.link.channel import Channel, ChannelConfig
from sim.link.radio import Radio, RadioConfig, Walls
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample
from sim.worldgen.scene import Solid

HERE, THERE = np.array([0.0, 0.0, 1.0]), np.array([4.0, 0.0, 1.0])


def slab(material: str, thick: float = 0.25, at: float = 2.0, yaw: float = 0.0) -> Solid:
    return Solid("wall", "box", (at, 0.0, 1.0), (thick, 3.0, 3.0), material, (0.0, 0.0, yaw))  # type: ignore[arg-type]


def test_a_concrete_wall_costs_what_was_measured() -> None:
    assert Walls([slab("wall")]).loss_db(HERE, THERE) == pytest.approx(17.8, abs=1.0)  # Kang and Seo 2020, 25 cm at 2.45 GHz


def test_walls_add_up_and_wood_costs_little() -> None:
    one, two = Walls([slab("wall")]).loss_db(HERE, THERE), Walls([slab("wall"), slab("wall", at=3.0)]).loss_db(HERE, THERE)
    assert two == pytest.approx(2 * one)
    assert Walls([slab("wood", 0.04)]).loss_db(HERE, THERE) < 3.0


def test_a_slanting_way_through_a_wall_is_longer() -> None:
    straight, turned = (Walls([slab("wall", yaw=yaw)]).loss_db(HERE, THERE) for yaw in (0.0, 1.0))
    assert turned > 1.5 * straight


def test_what_is_beside_the_line_costs_nothing() -> None:
    assert Walls([slab("wall")]).loss_db(HERE + [0, 5, 0], THERE + [0, 5, 0]) == 0.0
    assert Walls([slab("wall", at=6.0)]).loss_db(HERE, THERE) == 0.0


def test_the_radio_reaches_into_the_building_but_not_everywhere() -> None:
    scene = make_world(sample(4)).scene
    radio = Radio(scene, RadioConfig(fading_db=0.0), np.random.default_rng(0))
    start = np.array(scene.start) + [0, 0, 1.0]
    assert radio.loss(radio.strength_dbm(start, start + [1.0, 0, 0], 0.0)) < 0.02
    rooms = [radio.loss(radio.strength_dbm(start, np.array([*room.rect.centre, room.level * scene.level_height + 1.2]), 0.0)) for room in scene.rooms]
    assert min(rooms) < 0.02 and max(rooms) > 0.99


def feed(channel: Channel, packets: int, size: int, every_s: float, loss: float) -> list[bytes]:
    out = []
    for step in range(int(packets * every_s / 0.01) + 200):
        now = 0.01 * step
        if step % round(every_s / 0.01) == 0 and step * 0.01 / every_s < packets:
            channel.send(bytes([step % 251]) * size, now)
        out += channel.arrived(now, loss)
    return out


def test_everything_arrives_over_a_good_radio() -> None:
    assert len(feed(Channel(ChannelConfig(), np.random.default_rng(0)), 100, 1000, 0.05, 0.0)) == 100


def test_nothing_arrives_when_every_packet_is_lost() -> None:
    channel = Channel(ChannelConfig(), np.random.default_rng(0))
    assert feed(channel, 50, 1000, 0.05, 1.0) == []
    assert channel.counts.lost == 50


def test_more_than_the_radio_can_carry_is_thrown_away() -> None:
    channel = Channel(ChannelConfig(bits_per_s=100_000), np.random.default_rng(0))
    got = feed(channel, 200, 1000, 0.02, 0.0)  # four times too much
    assert channel.counts.overflowed > 100
    assert len(got) == pytest.approx(200 / 4.1, rel=0.4)


def test_a_packet_waits_for_those_before_it() -> None:
    channel = Channel(ChannelConfig(bits_per_s=80_000, jitter_s=1e-6), np.random.default_rng(0))
    for number in range(3):
        channel.send(bytes([number]) * 972, 0.0)  # 0.1 s each
    arrivals = [(round(0.01 * s, 2), p[0]) for s in range(60) for p in channel.arrived(0.01 * s, 0.0)]
    assert [n for _, n in arrivals] == [0, 1, 2]
    assert [t for t, _ in arrivals] == pytest.approx([0.13, 0.23, 0.33], abs=0.021)
