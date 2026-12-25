"""Flights must not fight over the processor, but one must always be able to go."""

from __future__ import annotations

import threading
import time

from runner.turns import Turns, idle_threads


def _fly_two(idle: float, pace: float = 1.0, take_off: bool = True) -> int:
    """How many of two flights were in the air at once."""
    turns, flying, most, lock = Turns(lambda: idle, pace), 0, 0, threading.Lock()

    def flight() -> None:
        nonlocal flying, most
        with turns.turn() as aloft:
            with lock:
                flying += 1
                most = max(most, flying)
            if take_off:
                aloft()
            time.sleep(0.3)
            with lock:
                flying -= 1

    both = [threading.Thread(target=flight) for _ in range(2)]
    for thread in both:
        thread.start()
    for thread in both:
        thread.join(timeout=20)
        assert not thread.is_alive()
    return most


def test_two_flights_go_together_on_a_quiet_computer() -> None:
    assert _fly_two(idle=12.0) == 2


def test_the_second_waits_while_the_computer_is_busy() -> None:
    assert _fly_two(idle=1.0) == 1


def test_the_second_waits_until_the_first_is_in_the_air() -> None:
    """Before that nobody can see how much of the processor it needs."""
    assert _fly_two(idle=12.0, take_off=False) == 1


def test_a_repeated_flight_has_to_get_into_the_air_again() -> None:
    turns = Turns(lambda: 12.0)
    with turns.turn() as aloft:
        aloft()
        aloft()  # twice does no harm
        assert turns.starting == 0
    with turns.turn():
        assert turns.starting == 1
    assert turns.starting == turns.flying == 0


def test_slower_flights_need_less() -> None:
    assert _fly_two(idle=5.0) == 1
    assert _fly_two(idle=5.0, pace=0.5) == 2


def test_idle_threads_is_a_share_of_this_computer() -> None:
    assert 0.0 <= idle_threads(0.2) <= 1024
