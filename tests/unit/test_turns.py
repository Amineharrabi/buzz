"""Flights must not fight over the processor, but one must always be able to go."""

from __future__ import annotations

import threading
import time

import pytest

from runner import turns
from runner.turns import Turns, idle_threads


def _fly_two(monkeypatch: pytest.MonkeyPatch, idle: float) -> int:
    """How many of two flights were in the air at once."""
    monkeypatch.setattr(turns, "SETTLE_S", 0.0)
    take, flying, most, lock = Turns(lambda: idle), 0, 0, threading.Lock()

    def flight() -> None:
        nonlocal flying, most
        with take:
            with lock:
                flying += 1
                most = max(most, flying)
            time.sleep(0.3)
            with lock:
                flying -= 1

    both = [threading.Thread(target=flight) for _ in range(2)]
    for thread in both:
        thread.start()
    for thread in both:
        thread.join(timeout=10)
        assert not thread.is_alive()
    return most


def test_two_flights_go_together_on_a_quiet_computer(monkeypatch: pytest.MonkeyPatch) -> None:
    assert _fly_two(monkeypatch, idle=12.0) == 2


def test_the_second_waits_while_the_computer_is_busy(monkeypatch: pytest.MonkeyPatch) -> None:
    assert _fly_two(monkeypatch, idle=1.0) == 1


def test_a_new_flight_gets_time_to_show_what_it_needs() -> None:
    take = Turns(lambda: 12.0)
    with take:
        assert not take._take(room=True)


def test_idle_threads_is_a_share_of_this_computer() -> None:
    assert 0.0 <= idle_threads(0.2) <= 1024
