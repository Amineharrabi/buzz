"""Typed airframe description, loaded from config/airframes/*.toml."""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, fields
from pathlib import Path
from typing import Any

GRAVITY = 9.80665
AIR_DENSITY = 1.2


@dataclass(frozen=True)
class Geometry:
    outer_width_m: float
    prop_diameter_m: float
    guard_thickness_m: float
    guard_gap_m: float
    body_height_m: float


@dataclass(frozen=True)
class Mass:
    takeoff_kg: float
    rotor_kg: float
    gyration_width_m: float


@dataclass(frozen=True)
class Propulsion:
    max_thrust_per_motor_n: float
    max_speed_rad_s: float
    idle_speed_rad_s: float
    torque_to_thrust_m: float
    spin_up_s: float
    spin_down_s: float
    drag_per_rotor: float


@dataclass(frozen=True)
class Power:
    battery_wh: float
    usable_fraction: float
    propulsion_efficiency: float
    electronics_w: float


@dataclass(frozen=True)
class Control:
    rate_p: float
    rate_i: float
    rate_d: float
    yaw_rate_p: float
    yaw_rate_i: float
    attitude_p: float
    position_p: float
    velocity_p: float
    height_p: float
    climb_rate_p: float
    takeoff_ramp_s: float
    spool_up_s: float
    max_tilt_deg: float
    max_speed_xy_m_s: float
    max_speed_z_m_s: float


@dataclass(frozen=True)
class Cameras:
    stereo_baseline_m: float
    stereo_width_px: int
    stereo_height_px: int
    stereo_hz: int
    stereo_hfov_rad: float
    tof_width_px: int
    tof_height_px: int
    tof_hz: int
    tof_hfov_rad: float
    tof_range_m: float


@dataclass(frozen=True)
class Airframe:
    name: str
    px4_airframe_id: int
    geometry: Geometry
    mass: Mass
    propulsion: Propulsion
    power: Power
    control: Control
    cameras: Cameras

    @property
    def motor_offset_m(self) -> float:
        """Distance of each motor from the centre along x and along y."""
        g = self.geometry
        guard_radius = g.prop_diameter_m / 2 + g.guard_gap_m + g.guard_thickness_m
        return g.outer_width_m / 2 - guard_radius

    @property
    def thrust_to_weight(self) -> float:
        return 4 * self.propulsion.max_thrust_per_motor_n / (self.mass.takeoff_kg * GRAVITY)

    @property
    def motor_constant(self) -> float:
        """Thrust per squared rotor speed, N/(rad/s)^2."""
        p = self.propulsion
        return p.max_thrust_per_motor_n / p.max_speed_rad_s**2

    @property
    def hover_speed_rad_s(self) -> float:
        return math.sqrt(self.mass.takeoff_kg * GRAVITY / 4 / self.motor_constant)

    @property
    def hover_throttle(self) -> float:
        """Hover command between 0 and 1, as PX4's simulated ESC scales it."""
        p = self.propulsion
        return (self.hover_speed_rad_s - p.idle_speed_rad_s) / (p.max_speed_rad_s - p.idle_speed_rad_s)

    @property
    def inertia(self) -> tuple[float, float, float]:
        """Principal moments (xx, yy, zz) of a solid box with the takeoff mass."""
        m, w, h = self.mass.takeoff_kg, self.mass.gyration_width_m, self.geometry.body_height_m
        side = m / 12 * (w * w + h * h)
        return side, side, m / 12 * (2 * w * w)

    @property
    def hover_power_w(self) -> float:
        """Electrical hover power from momentum theory, including electronics."""
        area = 4 * math.pi * (self.geometry.prop_diameter_m / 2) ** 2
        ideal = math.sqrt((self.mass.takeoff_kg * GRAVITY) ** 3 / (2 * AIR_DENSITY * area))
        return ideal / self.power.propulsion_efficiency + self.power.electronics_w

    @property
    def hover_minutes(self) -> float:
        return self.power.battery_wh * self.power.usable_fraction / self.hover_power_w * 60

    def validate(self) -> None:
        """Raise ValueError if the design cannot be built or cannot fly."""
        g = self.geometry
        guard_radius = g.prop_diameter_m / 2 + g.guard_gap_m + g.guard_thickness_m
        if self.motor_offset_m < guard_radius:
            raise ValueError(f"{self.name}: four {g.prop_diameter_m * 1000:.0f} mm propellers do not fit")
        if self.thrust_to_weight < 1.8:
            raise ValueError(f"{self.name}: thrust-to-weight {self.thrust_to_weight:.2f} is too low to control")
        if not 0.2 < self.hover_throttle < 0.8:
            raise ValueError(f"{self.name}: hover throttle {self.hover_throttle:.2f} leaves no control margin")


def _section(cls: type, data: dict[str, Any], name: str) -> Any:
    expected = {f.name for f in fields(cls)}
    given = set(data)
    if given != expected:
        raise ValueError(f"[{name}] missing {sorted(expected - given)}, unknown {sorted(given - expected)}")
    return cls(**data)


def load(path: Path) -> Airframe:
    """Read and validate an airframe file."""
    raw = tomllib.loads(path.read_text(encoding="utf-8"))
    sections = {"geometry": Geometry, "mass": Mass, "propulsion": Propulsion,
                "power": Power, "control": Control, "cameras": Cameras}
    frame = Airframe(
        name=raw["name"], px4_airframe_id=raw["px4_airframe_id"],
        **{key: _section(cls, raw[key], key) for key, cls in sections.items()},
    )
    frame.validate()
    return frame
