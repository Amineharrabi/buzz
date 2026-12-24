"""The drone's battery, drained by what the rotors really do, and the gauge that reports it with small errors."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from sim.airframes.spec import Airframe

LAMP_W = 0.4               # average, see docs/airframe.md
CELL_FULL_V, CELL_EMPTY_V = 4.2, 3.3
CELLS = 1
GAUGE_ERROR = 0.02         # a constant share of the charge, different in every flight
GAUGE_STEP = 0.005         # it reports in steps
POWER_ERROR = 0.03


@dataclass(frozen=True)
class Reading:
    voltage: float
    current: float   # amperes, positive while the battery is drained
    charge: float    # 0 to 1


class Battery:
    """Power follows the cube of the rotor speed, matched to the hover power of docs/airframe.md."""

    def __init__(self, frame: Airframe, charge: float, rng: np.random.Generator) -> None:
        self.capacity_j = frame.power.battery_wh * 3600
        self.electronics_w = frame.power.electronics_w
        self.watts_per_cube = (frame.hover_power_w - frame.power.electronics_w) / (4 * frame.hover_speed_rad_s**3)
        self.charge, self.power_w = charge, self.electronics_w
        self.gauge = 1 + float(rng.uniform(-GAUGE_ERROR, GAUGE_ERROR))
        self.power_gauge = 1 + float(rng.uniform(-POWER_ERROR, POWER_ERROR))

    def step(self, dt_s: float, rotor_speeds: Sequence[float], lamp: float = 0.0) -> None:
        self.power_w = self.electronics_w + lamp * LAMP_W + self.watts_per_cube * float(np.sum(np.abs(rotor_speeds) ** 3.0))
        self.charge = max(0.0, self.charge - self.power_w * dt_s / self.capacity_j)

    def reading(self) -> Reading:
        voltage = CELLS * (CELL_EMPTY_V + (CELL_FULL_V - CELL_EMPTY_V) * self.charge)
        shown = min(1.0, round(self.charge * self.gauge / GAUGE_STEP) * GAUGE_STEP)
        return Reading(voltage, self.power_w * self.power_gauge / voltage, shown)
