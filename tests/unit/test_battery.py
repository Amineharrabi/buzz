"""The simulated battery must agree with the flight time in docs/airframe.md."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from sim.airframes.spec import load
from sim.sensors.battery import Battery

FRAME = load(Path(__file__).parents[2] / "config" / "airframes" / "buzz_100.toml")


def test_hovering_lasts_as_long_as_the_airframe_sheet_says() -> None:
    battery, seconds = Battery(FRAME, 1.0, np.random.default_rng(0)), 0.0
    while battery.charge > 1 - FRAME.power.usable_fraction:
        battery.step(0.5, [FRAME.hover_speed_rad_s] * 4)
        seconds += 0.5
    assert seconds / 60 == pytest.approx(FRAME.hover_minutes, rel=0.01)


def test_climbing_costs_more_than_hovering_and_standing_costs_little() -> None:
    battery, watts = Battery(FRAME, 1.0, np.random.default_rng(0)), []
    for factor in (0.0, 1.0, 1.1):
        battery.step(0.1, [FRAME.hover_speed_rad_s * factor] * 4)
        watts.append(battery.power_w)
    assert watts == pytest.approx([5.0, FRAME.hover_power_w, 5.0 + (FRAME.hover_power_w - 5.0) * 1.331])


@pytest.mark.parametrize("seed", range(5))
def test_the_gauge_is_a_little_off(seed: int) -> None:
    battery = Battery(FRAME, 0.6, np.random.default_rng(seed))
    battery.step(0.1, [FRAME.hover_speed_rad_s] * 4)
    reading = battery.reading()
    assert reading.charge == pytest.approx(0.6, abs=0.02)
    assert reading.voltage * reading.current == pytest.approx(battery.power_w, rel=0.031)
