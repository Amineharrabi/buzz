"""The relay between station and drone in the full simulator."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from sim.link.channel import ChannelConfig
from sim.link.radio import Radio, RadioConfig
from sim.link.relay import Relay, Tail, chest
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample


def test_the_newest_complete_line_says_where_the_drone_is(tmp_path: Path) -> None:
    file = tmp_path / "truth.csv"
    assert Tail(file).place() is None
    file.write_text("time_s,x,y,z,qw,qx,qy,qz\n", encoding="utf-8")
    assert Tail(file).place() is None
    file.write_text("time_s,x,y,z,qw,qx,qy,qz\n1.0,1,2,3,1,0,0,0\n1.02,1.5,2.5,3.5,1,0,0,0\n1.04,9", encoding="utf-8")
    place = Tail(file).place()
    assert place is not None and place.tolist() == [1.5, 2.5, 3.5]
    assert Tail(file).row() == [1.02, 1.5, 2.5, 3.5, 1.0, 0.0, 0.0, 0.0]


def passed_on(relay: Relay, at: np.ndarray, cut: bool, start_s: float) -> int:
    count = 0
    for step in range(200):
        now = start_s + 0.01 * step
        relay.look(at, cut, now)
        relay.down.send(b"x" * 100, now)
        count += len(relay.down.arrived(now, relay.loss))
    return count


def test_nothing_gets_through_a_cut_or_the_whole_building() -> None:
    scene = make_world(sample(4)).scene
    relay = Relay(Radio(scene, RadioConfig(), np.random.default_rng(0)), chest(scene), ChannelConfig(), np.random.default_rng(1))
    near = chest(scene) + [0.5, 0.0, 0.0]
    assert passed_on(relay, near, False, 0.0) > 180
    assert passed_on(relay, near, True, 10.0) < 15  # what was already on its way
    assert passed_on(relay, near, False, 20.0) > 180
    far = max(scene.rooms, key=lambda r: abs(r.rect.centre[1] - scene.start[1]) + r.level * scene.level_height)
    assert passed_on(relay, np.array([*far.rect.centre, far.level * scene.level_height + 1.2]), False, 30.0) < 60
