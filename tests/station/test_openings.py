"""A peek has to go through an opening, whatever else there is to see."""

from __future__ import annotations

import math

import numpy as np
import pytest

from station.exploring.openings import room_of, rooms_at
from station.exploring.scout import Scout
from station.mapping.mapper import FREE, SOLID, UNKNOWN, Mapper, MapperConfig

R = 0.1
HOME = (0.05, 0.05, 1.05)


def house(door: tuple[float, float] = (-0.45, 0.45), seen_from_m: float = -3.0) -> Mapper:
    """The drone is in the middle of a room of 6 x 5 m. The wall 1.5 m ahead has a door 0.9 m wide, and behind it is a second room, of which only
    the first 1.6 m have been seen. The own room has not been looked at behind seen_from_m either."""
    mapper = Mapper(MapperConfig(aligner=None))
    state = mapper.state

    def fill(x: tuple[float, float], y: tuple[float, float], z: tuple[float, float], what: int) -> None:
        low, high = (np.round(np.array([v[k] for v in (x, y, z)]) / R).astype(int) - mapper.first for k in (0, 1))
        state[low[0]:high[0], low[1]:high[1], low[2]:high[2]] = what

    fill((-4.5, 5.5), (-2.6, 2.6), (-0.2, 2.8), SOLID)
    fill((-4.4, 1.5), (-2.5, 2.5), (0.0, 2.6), FREE)
    fill((1.7, 5.4), (-2.5, 2.5), (0.0, 2.6), FREE)
    fill((1.5, 1.7), door, (0.0, 2.0), FREE)
    fill((3.3, 5.5), (-2.6, 2.6), (-0.2, 2.8), UNKNOWN)
    fill((-4.5, seen_from_m), (-2.6, 2.6), (-0.2, 2.8), UNKNOWN)
    columns = np.argwhere(np.any(state != UNKNOWN, axis=2))
    mapper.touched = columns.min(axis=0), columns.max(axis=0)
    return mapper


@pytest.mark.parametrize("door", [(-0.45, 0.45), (1.3, 2.2), (-2.3, -1.1)])
def test_a_wall_with_a_door_makes_two_rooms(door: tuple[float, float]) -> None:
    mapper = house(door)
    rooms = rooms_at(mapper.state, round(1.0 / R) - int(mapper.first[2]), R)

    def at(x: float, y: float) -> int:
        return int(rooms[int(x / R) - mapper.first[0], int(y / R) - mapper.first[1]])

    middle = sum(door) / 2
    assert at(-1.0, 0.0) and at(2.5, 0.0) and at(-1.0, 0.0) != at(2.5, 0.0)
    assert at(1.6, middle) == 0 and room_of(rooms, (int(1.4 / R) - mapper.first[0], int(middle / R) - mapper.first[1]), R) == at(-1.0, 0.0)


def test_neither_a_corridor_nor_a_table_is_an_opening() -> None:
    state = np.full((80, 40, 30), FREE, dtype=np.uint8)
    state[:, :14], state[:, 26:] = SOLID, SOLID           # 1.2 m wide
    assert len(np.unique(rooms_at(state, 10, R))) == 2    # one room, and the walls
    state = np.full((80, 40, 30), FREE, dtype=np.uint8)
    state[40:46, :16, :12], state[40:46, 24:, :12] = SOLID, SOLID  # two tables as high as the drone flies, 0.8 m apart
    assert len(np.unique(rooms_at(state, 10, R))) == 2


@pytest.mark.parametrize("door", [(-0.45, 0.45), (1.3, 2.2)])
def test_a_peek_goes_through_the_door_although_there_is_more_to_see_on_this_side(door: tuple[float, float]) -> None:
    mapper, scout = house(door, seen_from_m=-1.5), Scout()
    most = scout.choose(mapper, HOME, HOME, 200.0, 0.0)
    assert most and most.place[0] < 1.5   # what the drone would like best is on its own side
    view = scout.behind_next_opening(mapper, HOME, 0.0, HOME, 200.0, 0.0, 3.5)
    assert view and view.place[0] > 1.7 and view.way_m <= 3.5 and scout.goal is view


def test_no_opening_no_peek() -> None:
    mapper, scout = house(seen_from_m=-1.5), Scout()
    assert scout.behind_next_opening(mapper, HOME, 0.0, HOME, 200.0, 0.0, 1.0) is None  # too far
    x = slice(int(1.5 / R) - mapper.first[0], int(1.7 / R) - mapper.first[0])
    mapper.state[x, mapper.state.shape[1] // 2 - 20:mapper.state.shape[1] // 2 + 20] = SOLID
    assert scout.behind_next_opening(mapper, HOME, math.pi, HOME, 200.0, 0.0, 3.5) is None
