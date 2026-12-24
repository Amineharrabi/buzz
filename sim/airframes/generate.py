"""Turn an airframe spec into a Gazebo model and a PX4 airframe script."""

from __future__ import annotations

import argparse
from pathlib import Path

from sim.airframes.spec import Airframe, load
from sim.sensors.lamp import lamp_sdf

# PX4 motor order for an X quad: front-right, back-left, front-left, back-right.
# Signs are (x forward, y left); spin is seen from above.
# PX4 ignores an axis whose largest mixer entry is below 0.05, and with its default of 6.5 the small propellers' torque
# falls below that, so the drone could not turn. Only the proportions matter otherwise, because PX4 normalises the mixer.
MIXER_THRUST = 40.0

MOTORS: tuple[tuple[int, int, str], ...] = ((1, -1, "ccw"), (-1, 1, "ccw"), (1, 1, "cw"), (-1, -1, "cw"))
# Rotor joints turn slower than real rotors so the physics step can resolve them.
ROTOR_SLOWDOWN = 50


# A small MEMS motion sensor after calibration: a leftover offset that differs at every start, and a slow wander.
# Without them dead reckoning looks far too good. Typical for the BMI270 class, not measured on a real part.
# Offsets are standard deviations, the wander is a random walk per square root of a second.
# Gazebo lets the offset fade with the same time constant as the wander. It stands in for a sensor that warms up, see D58.
GYRO_OFFSET, GYRO_WANDER = 0.003, 2e-5   # rad/s
ACCEL_OFFSET, ACCEL_WANDER = 0.03, 3e-4  # m/s^2
WANDER_S = 300.0


def _noise(stddev: float, offset: float = 0.0, wander: float = 0.0) -> str:
    bias = (f"<bias_mean>0</bias_mean><bias_stddev>{offset}</bias_stddev><dynamic_bias_stddev>{wander}</dynamic_bias_stddev>"
            f"<dynamic_bias_correlation_time>{WANDER_S}</dynamic_bias_correlation_time>") if offset else ""
    return f"<noise type='gaussian'><mean>0</mean><stddev>{stddev}</stddev>{bias}</noise>"


def _axes(tag: str, xy: float, z: float, offset: float, wander: float) -> str:
    level = _noise(xy, offset, wander)
    return f"<{tag}><x>{level}</x><y>{level}</y><z>{_noise(z, offset, wander)}</z></{tag}>"


def _rotor(frame: Airframe, index: int) -> str:
    sx, sy, spin = MOTORS[index]
    d, p = frame.motor_offset_m, frame.propulsion
    r, m = frame.geometry.prop_diameter_m / 2, frame.mass.rotor_kg
    z = frame.geometry.body_height_m / 2
    disc, side = 0.5 * m * r * r, 0.25 * m * r * r
    colour = "0.9 0.3 0.1 1" if sx > 0 else "0.15 0.15 0.15 1"
    return f"""
    <link name="rotor_{index}">
      <pose>{sx * d:.5f} {sy * d:.5f} {z:.5f} 0 0 0</pose>
      <inertial><mass>{m}</mass><inertia><ixx>{side:.4e}</ixx><iyy>{side:.4e}</iyy><izz>{disc:.4e}</izz></inertia></inertial>
      <visual name="prop"><geometry><cylinder><radius>{r:.5f}</radius><length>0.001</length></cylinder></geometry>
        <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material><transparency>0.5</transparency></visual>
    </link>
    <joint name="rotor_{index}_joint" type="revolute"><parent>base_link</parent><child>rotor_{index}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis></joint>
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{index}_joint</jointName><linkName>rotor_{index}</linkName><turningDirection>{spin}</turningDirection>
      <timeConstantUp>{p.spin_up_s}</timeConstantUp><timeConstantDown>{p.spin_down_s}</timeConstantDown>
      <maxRotVelocity>{p.max_speed_rad_s}</maxRotVelocity><motorConstant>{frame.motor_constant:.6e}</motorConstant>
      <momentConstant>{p.torque_to_thrust_m}</momentConstant><commandSubTopic>command/motor_speed</commandSubTopic>
      <motorNumber>{index}</motorNumber><rotorDragCoefficient>{p.drag_per_rotor}</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-08</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>{ROTOR_SLOWDOWN}</rotorVelocitySlowdownSim><motorType>velocity</motorType>
    </plugin>"""


def _cameras(frame: Airframe) -> str:
    c, front = frame.cameras, frame.geometry.outer_width_m / 2
    stereo = "".join(f"""
      <sensor name="stereo_{side}" type="camera"><pose>{front:.4f} {y:.4f} 0 0 0 0</pose>
        <always_on>1</always_on><update_rate>{c.stereo_hz}</update_rate><topic>/drone/stereo/{side}</topic>
        <camera><horizontal_fov>{c.stereo_hfov_rad}</horizontal_fov>
          <image><width>{c.stereo_width_px}</width><height>{c.stereo_height_px}</height><format>L8</format></image>
          <clip><near>0.03</near><far>30</far></clip>{_noise(0.007)}</camera></sensor>"""
                     for side, y in (("left", c.stereo_baseline_m / 2), ("right", -c.stereo_baseline_m / 2)))
    return stereo + f"""
      <sensor name="tof" type="depth_camera"><pose>{front:.4f} 0 0.01 0 0 0</pose>
        <always_on>1</always_on><update_rate>{c.tof_hz}</update_rate><topic>/drone/tof</topic>
        <camera><horizontal_fov>{c.tof_hfov_rad}</horizontal_fov>
          <image><width>{c.tof_width_px}</width><height>{c.tof_height_px}</height><format>R_FLOAT32</format></image>
          <clip><near>0.05</near><far>{c.tof_range_m}</far></clip></camera></sensor>"""


def model_sdf(frame: Airframe, imu_hz: int = 250, cameras: bool = True) -> str:
    """Gazebo model. With cameras=False nothing is rendered, for fast control tests."""
    g = frame.geometry
    ixx, iyy, izz = frame.inertia
    body_mass = frame.mass.takeoff_kg - 4 * frame.mass.rotor_kg
    name = frame.name if cameras else f"{frame.name}_blind"
    w, h = g.outer_width_m, g.body_height_m
    # PX4 takes its position from the default topic. With cameras it must not get the truth, so the topic is renamed.
    hidden = "<odom_covariance_topic>/truth/odometry_with_covariance</odom_covariance_topic>" if cameras else ""
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- Generated by sim/airframes/generate.py from config/airframes/{frame.name}.toml. Do not edit by hand. -->
<sdf version="1.9">
  <model name="{name}">
    <pose>0 0 {h / 2:.4f} 0 0 0</pose>
    <self_collide>false</self_collide>
    <link name="base_link">
      <inertial><mass>{body_mass:.5f}</mass><inertia><ixx>{ixx:.4e}</ixx><iyy>{iyy:.4e}</iyy><izz>{izz:.4e}</izz></inertia></inertial>
      <collision name="hull"><geometry><box><size>{w} {w} {h}</size></box></geometry>
        <surface><contact><ode><min_depth>0.0005</min_depth><max_vel>0.1</max_vel></ode></contact></surface></collision>
      <visual name="body"><geometry><box><size>{w * 0.5:.4f} {w * 0.42:.4f} {h * 0.6:.4f}</size></box></geometry>
        <material><ambient>0.1 0.1 0.12 1</ambient><diffuse>0.15 0.15 0.18 1</diffuse></material></visual>
      <sensor name="air_pressure_sensor" type="air_pressure"><gz_frame_id>base_link</gz_frame_id><always_on>1</always_on><update_rate>50</update_rate>
        <air_pressure><pressure>{_noise(3)}</pressure></air_pressure></sensor>
      <sensor name="imu_sensor" type="imu"><gz_frame_id>base_link</gz_frame_id><always_on>1</always_on><update_rate>{imu_hz}</update_rate>
        <imu>{_axes("angular_velocity", 0.0008726646, 0.0008726646, GYRO_OFFSET, GYRO_WANDER)}{_axes("linear_acceleration", 0.00637, 0.00686, ACCEL_OFFSET, ACCEL_WANDER)}</imu></sensor>{_cameras(frame) + lamp_sdf(frame.geometry.outer_width_m / 2) if cameras else ""}
    </link>{"".join(_rotor(frame, i) for i in range(4))}
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher"><dimensions>3</dimensions>
      <odom_topic>/truth/odometry</odom_topic>{hidden}</plugin>
  </model>
</sdf>
"""


def px4_airframe(frame: Airframe, model: str) -> str:
    """PX4 startup script. Position comes from visual odometry, or from simulator truth in the camera-free variant."""
    c, p, d = frame.control, frame.propulsion, frame.motor_offset_m
    lines = [
        "#!/bin/sh", "#", f"# @name Gazebo {model}", "#", "# @type Quadrotor", "#",
        f"# Generated from config/airframes/{frame.name}.toml. Do not edit by hand.", "",
        ". ${R}etc/init.d/rc.mc_defaults", "",
        "PX4_SIMULATOR=${PX4_SIMULATOR:=gz}", "PX4_GZ_WORLD=${PX4_GZ_WORLD:=empty_room}",
        f"PX4_SIM_MODEL=${{PX4_SIM_MODEL:={model}}}", "", "param set-default SIM_GZ_EN 1", "",
        "param set-default CA_AIRFRAME 0", "param set-default CA_ROTOR_COUNT 4",
    ]
    params: list[tuple[str, float | int]] = []
    for i, (sx, sy, spin) in enumerate(MOTORS):
        # PX4 body frame has y to the right, Gazebo has y to the left.
        params += [(f"CA_ROTOR{i}_PX", round(sx * d, 5)), (f"CA_ROTOR{i}_PY", round(-sy * d, 5)),
                   (f"CA_ROTOR{i}_CT", MIXER_THRUST),
                   (f"CA_ROTOR{i}_KM", p.torque_to_thrust_m if spin == "ccw" else -p.torque_to_thrust_m)]
    for i in range(1, 5):
        params += [(f"SIM_GZ_EC_FUNC{i}", 100 + i), (f"SIM_GZ_EC_MIN{i}", int(p.idle_speed_rad_s)),
                   (f"SIM_GZ_EC_MAX{i}", int(p.max_speed_rad_s))]
    params += [
        ("MPC_THR_HOVER", round(frame.hover_throttle, 3)),
        # Rate and attitude gains for the light airframe.
        ("MC_ROLLRATE_P", c.rate_p), ("MC_ROLLRATE_I", c.rate_i), ("MC_ROLLRATE_D", c.rate_d),
        ("MC_PITCHRATE_P", c.rate_p), ("MC_PITCHRATE_I", c.rate_i), ("MC_PITCHRATE_D", c.rate_d),
        ("MC_YAWRATE_P", c.yaw_rate_p), ("MC_YAWRATE_I", c.yaw_rate_i),
        ("MC_ROLL_P", c.attitude_p), ("MC_PITCH_P", c.attitude_p),
        # PX4's defaults suit drones 25 times heavier: slow takeoff, soft position hold.
        ("MPC_XY_P", c.position_p), ("MPC_XY_VEL_P_ACC", c.velocity_p),
        ("MPC_Z_P", c.height_p), ("MPC_Z_VEL_P_ACC", c.climb_rate_p),
        ("MPC_TKO_RAMP_T", c.takeoff_ramp_s), ("COM_SPOOLUP_TIME", c.spool_up_s),
        # Indoor speed and tilt limits.
        ("MPC_TILTMAX_AIR", c.max_tilt_deg), ("MPC_XY_VEL_MAX", c.max_speed_xy_m_s),
        ("MPC_XY_CRUISE", c.max_speed_xy_m_s), ("MPC_Z_VEL_MAX_UP", c.max_speed_z_m_s),
        ("MPC_Z_VEL_MAX_DN", c.max_speed_z_m_s),
        # No GPS indoors, and no compass near the dock magnet and rebar: vision gives position and yaw.
        ("SYS_HAS_GPS", 0), ("EKF2_GPS_CTRL", 0), ("SYS_HAS_MAG", 0), ("EKF2_MAG_TYPE", 5),
        ("EKF2_EV_CTRL", 15), ("EKF2_HGT_REF", 3), ("EKF2_EV_DELAY", 0),
        # Vision takes 70 to 300 ms per picture. PX4 throws away what is older than this, and its default is 200 ms.
        ("EKF2_DELAY_MAX", 400),
        ("EKF2_EVP_NOISE", 0.02), ("EKF2_EVV_NOISE", 0.05), ("EKF2_EVA_NOISE", 0.02),
        # A downward flow and range sensor takes over when vision fails.
        ("EKF2_OF_CTRL", 1), ("EKF2_OF_DELAY", 0), ("EKF2_RNG_CTRL", 1), ("EKF2_RNG_DELAY", 0), ("SENS_FLOW_ROT", 0),
        # But it must not give the height. Near the ground PX4 prefers it to vision, and then takes every step, table and
        # slab edge below for a change of its own height. So that is only allowed below 1 cm, and without vision the
        # barometer gives the height. Its default noise of 3.5 m is meant for wind.
        ("EKF2_RNG_A_HMAX", 0.01), ("EKF2_BARO_NOISE", 0.5),
        # No pilot radio and no ground station: the onboard layer flies in offboard mode.
        ("COM_RC_IN_MODE", 4), ("COM_RCL_EXCEPT", 4), ("NAV_DLL_ACT", 0), ("NAV_RCL_ACT", 0),
        # Message times stay in simulation time instead of being mapped to the wall clock.
        ("UXRCE_DDS_SYNCT", 0),
    ]
    lines += [f"param set-default {name} {value}" for name, value in params]
    return "\n".join(lines) + "\n"


def generate(spec: Path, models_dir: Path, airframes_dir: Path, imu_hz: int = 250) -> list[str]:
    """Write the camera and camera-free variants. Returns the PX4 model names."""
    frame = load(spec)
    airframes_dir.mkdir(parents=True, exist_ok=True)
    names = []
    for offset, cameras in enumerate((True, False)):
        name = frame.name if cameras else f"{frame.name}_blind"
        folder = models_dir / name
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "model.sdf").write_text(model_sdf(frame, imu_hz, cameras), encoding="utf-8", newline="\n")
        (folder / "model.config").write_text(
            f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n',
            encoding="utf-8", newline="\n")
        script = airframes_dir / f"{frame.px4_airframe_id + offset}_gz_{name}"
        script.write_text(px4_airframe(frame, name), encoding="utf-8", newline="\n")
        names.append(f"gz_{name}")
    return names


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("spec", type=Path)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--airframes", type=Path, required=True)
    parser.add_argument("--imu-hz", type=int, default=250)
    args = parser.parse_args()
    print("\n".join(generate(args.spec, args.models, args.airframes, args.imu_hz)))


if __name__ == "__main__":
    main()
