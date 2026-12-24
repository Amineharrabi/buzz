"""Where the station sends the drone next, in made-up rooms."""

from __future__ import annotations

import math

import numpy as np
import pytest
from scenes import CAMERA, scan_box

from station.exploring.scout import Scout, ScoutConfig, building_mask, look_for_views
from station.mapping.mapper import FREE, SOLID, Mapper, MapperConfig

ROOM = ((-2.0, -2.0, 0.0), (4.0, 2.0, 2.6))
HOME = (0.0, 0.0, 1.0)


def mapped(yaws: list[float], scout: Scout | None = None) -> Mapper:
    mapper = Mapper(MapperConfig(aligner=None), CAMERA)
    for i, yaw in enumerate(yaws):
        mapper.add(scan_box(i, HOME, yaw, ROOM))
        if scout:
            scout.looked(mapper, HOME, yaw)
    return mapper


def test_looks_at_what_is_still_unseen() -> None:
    mapper, scout = mapped([0.0] * 3), Scout()
    view = scout.choose(mapper, HOME, HOME, 200.0, 0.0)
    assert view and view.gain_m3 > 1.2
    seen_first = abs(math.remainder(math.atan2(view.place[1], view.place[0]), 2 * math.pi)) < 0.92
    assert seen_first or math.dist(view.place, HOME) < 0.6  # it only goes where it has looked
    assert ROOM[0][0] < view.place[0] < ROOM[1][0] and ROOM[0][1] < view.place[1] < ROOM[1][1]


def test_what_was_looked_at_in_vain_attracts_it_less() -> None:
    scout = Scout()
    mapper = mapped([0.0] * 12, scout)
    before = look_for_views(mapper, HOME, HOME, ScoutConfig())
    after = look_for_views(mapper, HOME, HOME, ScoutConfig(), scout.tired)
    ahead = [sum(v.gain_m3 for v in views if abs(v.yaw) < 0.3 and v.place[0] < 1.0) for views in (before, after)]
    assert ahead[1] < 0.8 * ahead[0]


def test_the_battery_decides_how_far_it_goes() -> None:
    mapper, scout = mapped([0.0] * 3), Scout()
    assert scout.choose(mapper, HOME, HOME, 3.0, 0.0) is None
    near, far = Scout().choose(mapper, HOME, HOME, 10.0, 0.0), look_for_views(mapper, HOME, HOME, ScoutConfig())
    assert near and near.way_m < max(v.way_m for v in far)
    c = ScoutConfig()
    assert c.look_s + c.pace_s_per_m * near.way_m + c.home_pace_s_per_m * near.home_m < 10.0


def test_does_not_go_back_to_a_place_it_could_not_reach() -> None:
    mapper, scout = mapped([0.0] * 3), Scout()
    first = scout.choose(mapper, HOME, HOME, 200.0, 0.0)
    assert first
    scout.goal_failed()
    second = scout.choose(mapper, HOME, HOME, 200.0, 0.0)
    assert second and math.dist(first.place, second.place) >= scout.config.ban_m


def test_keeps_its_goal_unless_another_is_much_better() -> None:
    mapper, scout = mapped([0.0] * 3), Scout()
    first = scout.choose(mapper, HOME, HOME, 200.0, 0.0)
    assert first and scout.choose(mapper, HOME, HOME, 200.0, 0.0) is first


def test_the_street_is_not_the_building() -> None:
    mapper = mapped([k * math.pi / 4 for k in range(8)] * 3)
    c, r = ScoutConfig(), 0.1
    mask = building_mask(mapper.state, r, c)
    assert mask is not None
    x, y = (round(v / r) - mapper.first[k] for k, v in ((0, 1.0), (1, 0.0)))
    assert mask[x, y]
    assert not mask[round(8.0 / r) - mapper.first[0], y]
    assert building_mask(Mapper().state, r, c) is None


@pytest.mark.parametrize("seconds", [30.0, 200.0])
def test_every_view_can_be_reached_and_left_again(seconds: float) -> None:
    mapper = mapped([0.0, 0.8, 1.6] * 3)
    for view in look_for_views(mapper, HOME, HOME, ScoutConfig()):
        assert view.way_m >= math.dist(view.place, HOME) - 0.2
        assert abs(view.way_m - view.home_m) < 1e-6


def test_a_glimpse_of_a_ceiling_is_enough_to_know_the_building() -> None:
    """In front of building 3 the drone had seen 3.9 m2 of ceiling when it turned to the street, and explored that until the battery was low."""
    c, r = ScoutConfig(), 0.1
    state = np.full((200, 100, 40), FREE, dtype=np.uint8)
    state[:, :, 0] = SOLID
    lintel = state.copy()
    lintel[100:102, 40:50, 21] = SOLID
    assert building_mask(lintel, r, c) is None
    state[100:115, 40:55, 26] = SOLID  # a corner of the first room, 1.5 m wide
    mask = building_mask(state, r, c)
    assert mask is not None and mask[107, 47] and not mask[60, 47]
