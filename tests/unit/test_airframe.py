"""The 10 cm drone must fit its size limit, fly, and be described the same way to PX4 and Gazebo."""

from __future__ import annotations

import dataclasses
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from sim.airframes.generate import MOTORS, generate, model_sdf, px4_airframe
from sim.airframes.spec import Airframe, load

SPEC = Path(__file__).parents[2] / "config" / "airframes" / "buzz_100.toml"


@pytest.fixture()
def frame() -> Airframe:
    return load(SPEC)


def _params(script: str) -> dict[str, float]:
    return {k: float(v) for k, v in re.findall(r"^param set-default (\S+) (\S+)$", script, re.M)}


def test_whole_drone_fits_in_ten_centimetres(frame: Airframe) -> None:
    g = frame.geometry
    reach = frame.motor_offset_m + g.prop_diameter_m / 2 + g.guard_gap_m + g.guard_thickness_m
    assert 2 * reach == pytest.approx(g.outer_width_m)
    assert g.outer_width_m <= 0.100


def test_propellers_do_not_overlap(frame: Airframe) -> None:
    assert 2 * frame.motor_offset_m > frame.geometry.prop_diameter_m


def test_oversized_propellers_are_rejected(frame: Airframe) -> None:
    big = dataclasses.replace(frame, geometry=dataclasses.replace(frame.geometry, prop_diameter_m=0.055))
    with pytest.raises(ValueError, match="do not fit"):
        big.validate()


def test_overweight_drone_is_rejected(frame: Airframe) -> None:
    heavy = dataclasses.replace(frame, mass=dataclasses.replace(frame.mass, takeoff_kg=0.120))
    with pytest.raises(ValueError, match="thrust-to-weight"):
        heavy.validate()


def test_unknown_spec_key_is_an_error(tmp_path: Path) -> None:
    text = SPEC.read_text(encoding="utf-8").replace("takeoff_kg", "takeof_kg")
    (tmp_path / "bad.toml").write_text(text, encoding="utf-8")
    with pytest.raises(ValueError, match="takeof_kg"):
        load(tmp_path / "bad.toml")


def test_model_mass_adds_up_to_takeoff_weight(frame: Airframe) -> None:
    model = ET.fromstring(model_sdf(frame))
    assert sum(float(m.text or 0) for m in model.iter("mass")) == pytest.approx(frame.mass.takeoff_kg, abs=1e-5)


def test_max_thrust_in_the_model_matches_the_spec(frame: Airframe) -> None:
    model = ET.fromstring(model_sdf(frame))
    constants = [float(e.text or 0) for e in model.iter("motorConstant")]
    speeds = [float(e.text or 0) for e in model.iter("maxRotVelocity")]
    for constant, speed in zip(constants, speeds, strict=True):
        assert constant * speed**2 == pytest.approx(frame.propulsion.max_thrust_per_motor_n, rel=1e-3)


def test_px4_and_gazebo_agree_on_motor_positions_and_spin(frame: Airframe) -> None:
    model = ET.fromstring(model_sdf(frame))
    params = _params(px4_airframe(frame, "x"))
    for i, (_, _, spin) in enumerate(MOTORS):
        pose = model.find(f".//link[@name='rotor_{i}']/pose")
        assert pose is not None and pose.text is not None
        x, y = (float(v) for v in pose.text.split()[:2])
        assert params[f"CA_ROTOR{i}_PX"] == pytest.approx(x, abs=1e-4)
        assert params[f"CA_ROTOR{i}_PY"] == pytest.approx(-y, abs=1e-4)
        assert (params[f"CA_ROTOR{i}_KM"] > 0) == (spin == "ccw")


def test_px4_keeps_control_of_every_axis(frame: Airframe) -> None:
    """PX4's ControlAllocator drops an axis if no motor's entry for it exceeds 0.05. That once cost the drone its yaw control."""
    p = _params(px4_airframe(frame, "x"))
    for i in range(4):
        thrust = p[f"CA_ROTOR{i}_CT"]
        for arm in ("PX", "PY", "KM"):
            assert abs(thrust * p[f"CA_ROTOR{i}_{arm}"]) > 0.1


def test_drone_never_relies_on_gps_or_compass(frame: Airframe) -> None:
    params = _params(px4_airframe(frame, "x"))
    assert params["SYS_HAS_GPS"] == params["EKF2_GPS_CTRL"] == params["SYS_HAS_MAG"] == 0
    assert "navsat" not in model_sdf(frame) and "magnetometer" not in model_sdf(frame)


def test_motion_sensor_is_not_perfect(frame: Airframe) -> None:
    """Without an offset and a slow wander, vision would look better in simulation than it can be on real parts."""
    imu = ET.fromstring(model_sdf(frame)).find(".//sensor[@type='imu']/imu")
    assert imu is not None
    for kind, smallest in (("angular_velocity", 0.001), ("linear_acceleration", 0.01)):
        for axis in "xyz":
            noise = imu.find(f"{kind}/{axis}/noise")
            assert noise is not None
            assert float(noise.findtext("bias_stddev", "0")) >= smallest
            assert float(noise.findtext("dynamic_bias_stddev", "0")) > 0


def test_blind_variant_renders_nothing(tmp_path: Path) -> None:
    names = generate(SPEC, tmp_path / "models", tmp_path / "airframes")
    assert names == ["gz_buzz_100", "gz_buzz_100_blind"]
    blind = (tmp_path / "models" / "buzz_100_blind" / "model.sdf").read_text()
    assert "camera" not in blind
    assert sorted(p.name for p in (tmp_path / "airframes").iterdir()) == ["22100_gz_buzz_100", "22101_gz_buzz_100_blind"]
