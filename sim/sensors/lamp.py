"""The drone's lamp in Gazebo: a wide white LED next to the cameras.

The numbers describe an LED of roughly one watt. They are assumptions until one is measured.
"""

from __future__ import annotations

from typing import Any

RANGE_M = 8.0
CONSTANT, LINEAR, QUADRATIC = 0.3, 0.2, 0.35
INNER_RAD, OUTER_RAD, FALLOFF = 0.9, 2.2, 0.8
FULL = 0.9  # colour value at full power


def lamp_sdf(front_m: float) -> str:
    """The lamp starts switched off. Its beam points forward and a little down."""
    return f"""
      <light name="lamp" type="spot"><pose>{front_m:.4f} 0 0.012 0 0.15 0</pose><diffuse>0 0 0 1</diffuse><specular>0 0 0 1</specular>
        <attenuation><range>{RANGE_M}</range><constant>{CONSTANT}</constant><linear>{LINEAR}</linear><quadratic>{QUADRATIC}</quadratic></attenuation>
        <direction>1 0 0</direction><spot><inner_angle>{INNER_RAD}</inner_angle><outer_angle>{OUTER_RAD}</outer_angle><falloff>{FALLOFF}</falloff></spot>
        <cast_shadows>false</cast_shadows></light>"""


def light_fields(light: Any, power: float) -> None:
    """Fill a gz.msgs.Light. Gazebo replaces every property, so all of them must be sent."""
    level = FULL * max(0.0, min(1.0, power))
    for colour in (light.diffuse, light.specular):
        colour.r = colour.g = colour.b = level if colour is light.diffuse else 0.0
        colour.a = 1.0
    light.attenuation_constant, light.attenuation_linear, light.attenuation_quadratic = CONSTANT, LINEAR, QUADRATIC
    light.range, light.intensity, light.cast_shadows = RANGE_M, 1.0, False
    light.direction.x = 1.0
    light.spot_inner_angle, light.spot_outer_angle, light.spot_falloff = INNER_RAD, OUTER_RAD, FALLOFF
