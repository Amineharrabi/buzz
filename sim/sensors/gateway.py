"""Turn Gazebo's perfect sensors into realistic ones, and publish them on the drone's ROS domain.

This is the only place where simulator truth (the drone's pose and the building) touches sensor data,
and it only uses it to make the data worse.
"""

from __future__ import annotations

import argparse
import json
import math
import queue
import struct
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import IO, Any

import numpy as np
import rclpy
from gz.msgs10.actuators_pb2 import Actuators as GzActuators
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.imu_pb2 import IMU as GzImu
from gz.msgs10.light_pb2 import Light as GzLight
from gz.msgs10.odometry_pb2 import Odometry as GzOdometry
from gz.transport13 import Node as GzNode
from px4_msgs.msg import DistanceSensor, SensorOpticalFlow, VehicleOdometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Image, Imu
from std_msgs.msg import Float32

from sim.airframes.spec import Airframe, load
from sim.person.body import body
from sim.person.walk import DockPose
from sim.sensors.battery import Battery
from sim.worldgen.rubble import Rubble, RubbleFinder
from sim.sensors.corruption import CameraModel, DepthModel, apply_panes, corrupt_image, corrupt_ranges, optical_depth
from sim.sensors.lamp import light_fields
from sim.sensors.small import FlowModel, RangeModel, floor_light, measure_flow, measure_range
from sim.sensors.raycast import SceneRays, camera_rays
from sim.sensors.thermal import ThermalCamera, to_counts
from sim.worldgen.metadata import load_scene
from sim.worldgen.scene import Scene, Solid

TOF_BINNING = 2           # real time-of-flight cameras also average neighbouring pixels to reach full range
HAZE_GRID = (10, 16)      # rows, columns of the coarse haze estimate
FLOW_PERIOD_S = 0.02
BATTERY_PERIOD_S = 0.1
HALF = math.sqrt(0.5)


def multiply(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, float, float, float]:
    """Quaternion product, both as w, x, y, z."""
    (aw, ax, ay, az), (bw, bx, by, bz) = a, b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def ned_attitude(w: float, x: float, y: float, z: float) -> tuple[float, float, float, float]:
    """From x forward, z up in an east-north-up world to PX4's x forward, z down in a north-east-down world."""
    return multiply(multiply((0.0, HALF, HALF, 0.0), (w, x, y, z)), (0.0, 1.0, 0.0, 0.0))


def stamp_ns(header: Any) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nsec)


def rotation_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


@dataclass
class Truth:
    """Where the drone really is. Kept for a moment, because pictures arrive later than they were taken."""

    entries: deque[tuple[int, np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = field(default_factory=lambda: deque(maxlen=100))

    def add(self, ns: int, position: np.ndarray, turn: np.ndarray, velocity: np.ndarray, rate: np.ndarray) -> None:
        self.entries.append((ns, position, turn, velocity, rate))

    def pose(self, ns: int) -> tuple[np.ndarray, np.ndarray]:
        """Position and rotation at the nearest known time."""
        if not self.entries:
            return np.zeros(3), np.eye(3)
        _, position, turn, _, _ = min(tuple(self.entries), key=lambda e: abs(e[0] - ns))
        return position, turn


@dataclass
class PlannedFault:
    """A failure that starts once the drone is this far from its start: black cameras, total darkness, a broken battery cell, or rubble on the way back."""

    kind: str = ""
    after_m: float = math.inf
    seconds: float = math.inf
    log: Path | None = None
    start_ns: int | None = None

    def active(self, ns: int, travelled_m: float) -> bool:
        if not self.kind:
            return False
        if self.start_ns is None:
            if travelled_m < self.after_m:
                return False
            self.start_ns = ns
            if self.log:
                line = {"time_s": ns * 1e-9, "kind": self.kind, "seconds": self.seconds}
                self.log.write_text(json.dumps(line).replace("Infinity", "1e9") + "\n", encoding="utf-8")
        return ns - self.start_ns < self.seconds * 1e9


def rubble_sdf(rubble: Rubble) -> str:
    box = "<geometry><box><size>{:.2f} {:.2f} {:.2f}</size></box></geometry>".format(*rubble.size)
    return (f"<sdf version='1.10'><model name='rubble'><static>true</static><pose>{' '.join(f'{v:.3f}' for v in rubble.centre)} 0 0 0</pose><link name='link'>"
            f"<collision name='collision'>{box}</collision><visual name='visual'>{box}"
            "<material><ambient>0.5 0.45 0.4 1</ambient><diffuse>0.5 0.45 0.4 1</diffuse></material></visual></link></model></sdf>")


class RubbleThread(threading.Thread):
    """Blocks a narrow place behind the drone as soon as there is one that leaves it another way home."""

    def __init__(self, scene: Scene, spawn: Callable[[Rubble], None]) -> None:
        super().__init__(daemon=True)
        self.finder, self.spawn, self.trail, self.wanted = RubbleFinder(scene), spawn, [], threading.Event()

    def at(self, position: np.ndarray) -> None:
        if position[2] > 0.4 and (not self.trail or float(np.linalg.norm(position - self.trail[-1])) > 0.1):
            self.trail.append(position)

    def run(self) -> None:
        self.wanted.wait()
        while not (rubble := self.finder.find(list(self.trail), self.trail[0])):
            time.sleep(0.5)
        self.spawn(rubble)


class Faults:
    """Everything that goes wrong between the world and the sensor output."""

    def __init__(self, frame: Airframe, scene: Scene | None, seed: int) -> None:
        self.scene = scene
        self.rays = SceneRays(scene) if scene else None
        self.rng = np.random.default_rng(seed)
        self.front = frame.geometry.outer_width_m / 2
        c = frame.cameras
        self.depth_model, self.camera_model = DepthModel(max_range=c.tof_range_m), CameraModel()
        self.tof_shape = (c.tof_height_px // TOF_BINNING, c.tof_width_px // TOF_BINNING)
        self.tof_rays = camera_rays(self.tof_shape[1], self.tof_shape[0], c.tof_hfov_rad)
        rows, cols = HAZE_GRID
        u, v = np.meshgrid((np.arange(cols) + 0.5) / cols * 2 - 1, (np.arange(rows) + 0.5) / rows * 2 - 1)
        tan = np.tan(c.stereo_hfov_rad / 2)
        rays = np.stack([np.ones(u.shape), -u * tan, -v * tan * c.stereo_height_px / c.stereo_width_px], axis=-1).reshape(-1, 3)
        self.haze_rays = rays / np.linalg.norm(rays, axis=1, keepdims=True)
        self.thermal_camera = ThermalCamera(scene or Scene(0, 1, 1, 1, 3, (0, 0, 0), 0, 0, 0), self.rays)
        self.thermal_rng = np.random.default_rng([seed, 1])  # dice of its own, so the errors of the other sensors stay as they were

    def stereo(self, left: np.ndarray, right: np.ndarray, position: np.ndarray, turn: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Both images share one gain, as synchronised cameras do."""
        thickness = None
        if self.scene and self.rays and (self.scene.dust > 0 or self.scene.smoke):
            directions = self.haze_rays @ turn.T
            hits = self.rays.cast(position, directions, 12.0, skip=("glass",))
            thickness = optical_depth(self.scene, position, directions, np.minimum(hits.distance, 12.0)).reshape(HAZE_GRID)
        both = corrupt_image(np.concatenate([left, right], axis=1), thickness, self.camera_model, self.rng, views=2)
        width = left.shape[1]
        return np.ascontiguousarray(both[:, :width]), np.ascontiguousarray(both[:, width:])

    def tof(self, depth: np.ndarray, position: np.ndarray, turn: np.ndarray) -> np.ndarray:
        """Depth along the camera axis in metres, NaN where nothing came back."""
        rows, cols = self.tof_shape
        z = depth[: rows * TOF_BINNING, : cols * TOF_BINNING][TOF_BINNING // 2::TOF_BINNING, TOF_BINNING // 2::TOF_BINNING].ravel().astype(float)
        ranges = np.where(np.isfinite(z), z, np.inf) / self.tof_rays[:, 0]
        directions = self.tof_rays @ turn.T
        origin = position + turn @ np.array([self.front, 0.0, 0.01])
        scene = self.scene
        if self.rays and scene:
            ranges = apply_panes(self.rays, origin, directions, ranges, self.depth_model)
        else:
            scene = Scene(0, 1, 1, 1, 3, (0, 0, 0), 0, 0, 0)
        measured = corrupt_ranges(scene, origin, directions, ranges, self.depth_model, self.rng)
        return (measured * self.tof_rays[:, 0]).reshape(rows, cols).astype(np.float32)

    def thermal(self, position: np.ndarray, turn: np.ndarray) -> np.ndarray:
        """Hundredths of a kelvin above 0 degrees Celsius. Gazebo has no part in this picture."""
        return to_counts(self.thermal_camera.picture(position, turn, self.thermal_rng))


class Recorder:
    """Writes stereo and IMU data for vio_replay."""

    def __init__(self, folder: Path) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        self.imu: IO[str] = (folder / "imu.csv").open("w", encoding="utf-8")
        self.frames: IO[bytes] = (folder / "frames.bin").open("wb")
        self.started = False

    def add_imu(self, ns: int, a: Any, w: Any) -> None:
        self.imu.write(f"{ns},{a.x:.7g},{a.y:.7g},{a.z:.7g},{w.x:.7g},{w.y:.7g},{w.z:.7g}\n")

    def add_pair(self, ns: int, left: np.ndarray, right: np.ndarray) -> None:
        if not self.started:
            self.frames.write(struct.pack("<ii", left.shape[1], left.shape[0]))
            self.started = True
        self.frames.write(struct.pack("<q", ns) + left.tobytes() + right.tobytes())


class Worker(threading.Thread):
    """Handles messages off Gazebo's thread. If it falls behind, the oldest message is dropped."""

    def __init__(self, handle: Callable[[Any], None], depth: int) -> None:
        super().__init__(daemon=True)
        self.handle, self.inbox, self.dropped, self.done, self.busy_s = handle, queue.Queue(depth), 0, 0, 0.0
        self.start()

    def put(self, item: Any) -> None:
        try:
            self.inbox.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    def run(self) -> None:
        while True:
            item = self.inbox.get()
            started = time.monotonic()
            self.handle(item)
            self.busy_s += time.monotonic() - started
            self.done += 1

    def mean_ms(self) -> float:
        return round(1e3 * self.busy_s / max(1, self.done), 1)


class Gateway:
    def __init__(self, args: argparse.Namespace) -> None:
        frame = load(args.airframe)
        self.faults = Faults(frame, load_scene(args.meta) if args.meta else None, args.seed)
        self.recorder = Recorder(args.record) if args.record else None
        self.charge_after = args.charge_after
        self.fault_log = args.fault_log
        # Rubble takes its time to find a place, so it writes to the log itself once it has come down.
        self.fault = PlannedFault(args.fault, args.fault_after, args.fault_for, None if args.fault == "blocked" else args.fault_log)
        self.truth, self.start, self.light, self.next_flow_ns = Truth(), None, 255.0, 0
        self.flow_model, self.range_model = FlowModel(), RangeModel()
        self.world, self.model = args.world, args.model
        self.wearer: list[Solid] = []  # the operator's body and the dock, now
        self.rubble = RubbleThread(self.faults.scene, self.drop) if args.fault == "blocked" and self.faults.scene else None
        if self.rubble:
            self.rubble.start()
        self.battery, self.battery_failed = Battery(frame, args.charge, self.faults.rng), False
        self.rotor_speeds, self.lamp, self.drained_ns, self.told_ns = [0.0] * 4, 0.0, 0, 0
        self.battery_log = args.battery_log.open("w", encoding="utf-8") if args.battery_log else None
        if self.battery_log:
            self.battery_log.write("time_s,power_w,charge\n")
        self.node = rclpy.create_node("sensor_gateway")
        best_effort = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.imu_out = self.node.create_publisher(Imu, "/drone/imu", QoSProfile(depth=200))
        self.left_out = self.node.create_publisher(Image, "/drone/stereo/left", best_effort)
        self.right_out = self.node.create_publisher(Image, "/drone/stereo/right", best_effort)
        self.tof_out = self.node.create_publisher(Image, "/drone/tof", best_effort)
        self.thermal_out = self.node.create_publisher(Image, "/drone/thermal", best_effort)
        self.flow_out = self.node.create_publisher(SensorOpticalFlow, "/fmu/in/sensor_optical_flow", best_effort)
        self.range_out = self.node.create_publisher(DistanceSensor, "/fmu/in/distance_sensor", best_effort)
        self.battery_out = self.node.create_publisher(BatteryState, "/drone/battery", best_effort)
        self.truth_out = self.node.create_publisher(VehicleOdometry, "/fmu/in/vehicle_visual_odometry", best_effort) if args.truth else None
        self.node.create_subscription(Float32, "/drone/lamp", self.on_lamp, 1)
        self.waiting: dict[str, dict[int, np.ndarray]] = {"left": {}, "right": {}}
        self.lock = threading.Lock()
        self.newest_ns = 0
        self.rendered_late: deque[float] = deque(maxlen=100)
        self.sent_late: deque[float] = deque(maxlen=100)
        self.stereo_worker, self.tof_worker = Worker(self.publish_pair, 3), Worker(self.publish_tof, 2)
        self.thermal_worker, self.next_thermal_ns = Worker(self.publish_thermal, 2), 0
        self.gz = GzNode()
        base = f"/world/{args.world}/model/{args.model}/link/base_link/sensor"
        subscriptions: list[tuple[Any, str, Callable[[Any], None]]] = [
            (GzImu, f"{base}/imu_sensor/imu", self.on_imu),
            (GzOdometry, "/truth/odometry", self.on_truth),
            (GzOdometry, "/truth/operator", self.on_operator),
            (GzActuators, f"/{args.model}/command/motor_speed", self.on_motors),
            (GzImage, "/drone/stereo/left", lambda m: self.on_image("left", m)),
            (GzImage, "/drone/stereo/right", lambda m: self.on_image("right", m)),
            (GzImage, "/drone/tof", self.tof_worker.put),
        ]
        for kind, topic, callback in subscriptions:
            if not self.gz.subscribe(kind, topic, callback):
                raise RuntimeError(f"cannot subscribe to {topic}")

    def on_imu(self, msg: Any) -> None:
        ns, a, w = stamp_ns(msg.header), msg.linear_acceleration, msg.angular_velocity
        self.newest_ns = ns
        out = Imu()
        out.header.stamp.sec, out.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        out.header.frame_id = "body"
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = a.x, a.y, a.z
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = w.x, w.y, w.z
        self.imu_out.publish(out)
        if self.recorder:
            self.recorder.add_imu(ns, a, w)

    def on_truth(self, msg: Any) -> None:
        ns, p, q = stamp_ns(msg.header), msg.pose.position, msg.pose.orientation
        position, turn = np.array([p.x, p.y, p.z]), rotation_matrix(q.w, q.x, q.y, q.z)
        v, w = msg.twist.linear, msg.twist.angular
        velocity, rate = np.array([v.x, v.y, v.z]), np.array([w.x, w.y, w.z])  # both in the drone's own axes
        self.truth.add(ns, position, turn, velocity, rate)
        if self.start is None:
            self.start = position
        if ns >= self.next_thermal_ns:
            self.next_thermal_ns = ns + int(1e9 / self.faults.thermal_camera.model.hz)
            self.thermal_worker.put((ns, position, turn))
        if ns >= self.next_flow_ns:
            self.next_flow_ns = ns + int(FLOW_PERIOD_S * 1e9)
            self.publish_flow(ns, position, turn, velocity, rate)
            self.drain_battery(ns)
            if self.rubble:
                self.rubble.at(position)
                if float(np.linalg.norm((position - self.start)[:2])) >= self.fault.after_m:
                    self.rubble.wanted.set()
            if self.truth_out:
                self.publish_truth(ns, position, turn @ velocity, ned_attitude(q.w, q.x, q.y, q.z))

    def on_operator(self, msg: Any) -> None:
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.wearer = body(DockPose(stamp_ns(msg.header) * 1e-9, (p.x, p.y, p.z), yaw, (0.0, 0.0, 0.0), False))

    def drop(self, rubble: Rubble) -> None:
        request = EntityFactory(sdf=rubble_sdf(rubble), name="rubble")
        done, reply = self.gz.request(f"/world/{self.world}/create", request, EntityFactory, GzBoolean, 5000)
        line = {"time_s": self.newest_ns * 1e-9, "kind": "blocked", "seconds": 1e9, "centre": rubble.centre.tolist(), "size": rubble.size.tolist(),
                "done": bool(done and reply.data)}
        if line["done"]:
            self.faults.thermal_camera.put_in_the_way(Solid("rubble", "box", tuple(rubble.centre), tuple(rubble.size), "concrete"))
        print(json.dumps(line))
        if self.fault_log:
            self.fault_log.write_text(json.dumps(line) + "\n", encoding="utf-8")

    def on_motors(self, msg: Any) -> None:
        self.rotor_speeds = list(msg.velocity)

    def drain_battery(self, ns: int) -> None:
        """Counts what the rotors use, and tells the drone what its gauge shows."""
        if self.drained_ns:
            self.battery.step((ns - self.drained_ns) * 1e-9, self.rotor_speeds, self.lamp)
        self.drained_ns = ns
        if self.fault.kind == "battery" and not self.battery_failed and self.is_failing(ns):
            self.battery_failed = True
            self.battery.charge = min(self.battery.charge, self.charge_after)
        if ns - self.told_ns < BATTERY_PERIOD_S * 1e9:
            return
        self.told_ns = ns
        shown, out = self.battery.reading(), BatteryState()
        out.header.stamp.sec, out.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        out.voltage, out.current, out.percentage, out.present = shown.voltage, -shown.current, shown.charge, True
        self.battery_out.publish(out)
        if self.battery_log:
            self.battery_log.write(f"{ns * 1e-9:.3f},{self.battery.power_w:.2f},{self.battery.charge:.5f}\n")
            self.battery_log.flush()

    def publish_truth(self, ns: int, position: np.ndarray, velocity: np.ndarray, attitude: tuple[float, ...]) -> None:
        """Let PX4 steer by the true position. Only for making clean recordings."""
        out = VehicleOdometry()
        out.timestamp = out.timestamp_sample = ns // 1000
        out.pose_frame, out.velocity_frame = VehicleOdometry.POSE_FRAME_NED, VehicleOdometry.VELOCITY_FRAME_NED
        out.position = [float(position[1]), float(position[0]), float(-position[2])]
        out.velocity = [float(velocity[1]), float(velocity[0]), float(-velocity[2])]
        out.q = [float(v) for v in attitude]
        out.angular_velocity = [math.nan] * 3
        out.position_variance = out.orientation_variance = [1e-4] * 3
        out.velocity_variance = [1e-3] * 3
        self.truth_out.publish(out)

    def is_failing(self, ns: int) -> bool:
        if self.start is None or not self.truth.entries:
            return False
        return self.fault.active(ns, float(np.linalg.norm((self.truth.entries[-1][1] - self.start)[:2])))

    def publish_flow(self, ns: int, position: np.ndarray, turn: np.ndarray, velocity: np.ndarray, rate: np.ndarray) -> None:
        height = measure_range(self.faults.rays, position, turn, self.range_model, self.faults.rng, self.wearer)
        dark = self.is_failing(ns) and self.fault.kind == "darkness"
        light = 0.0 if dark else floor_light(self.light, height, self.flow_model)  # "darkness" means every light fails
        flow = measure_flow(velocity, rate, height, light, FLOW_PERIOD_S, self.flow_model, self.faults.rng)
        out = SensorOpticalFlow()
        out.timestamp = out.timestamp_sample = ns // 1000
        out.device_id = 1
        out.pixel_flow = [flow.x, flow.y]
        out.delta_angle = [float(rate[0]) * FLOW_PERIOD_S, -float(rate[1]) * FLOW_PERIOD_S, -float(rate[2]) * FLOW_PERIOD_S]
        out.delta_angle_available = True
        out.distance_available = False
        out.integration_timespan_us = round(FLOW_PERIOD_S * 1e6)
        out.quality = flow.quality
        out.max_flow_rate = self.flow_model.max_rate
        out.min_ground_distance, out.max_ground_distance = self.range_model.shortest, self.range_model.longest
        self.flow_out.publish(out)
        below = DistanceSensor()
        below.timestamp, below.device_id = ns // 1000, 2
        below.min_distance, below.max_distance = self.range_model.shortest, self.range_model.longest
        below.current_distance = height if math.isfinite(height) else 0.0
        below.signal_quality = 100 if math.isfinite(height) else 0
        below.type, below.orientation = DistanceSensor.MAV_DISTANCE_SENSOR_LASER, DistanceSensor.ROTATION_DOWNWARD_FACING
        below.h_fov = below.v_fov = 0.05
        below.q = [1.0, 0.0, 0.0, 0.0]
        self.range_out.publish(below)

    def on_lamp(self, msg: Float32) -> None:
        """Turn the drone's lamp up or down in Gazebo."""
        self.lamp = float(msg.data)
        light = GzLight(name="lamp", type=GzLight.SPOT)
        light_fields(light, float(msg.data))
        done, reply = self.gz.request(f"/world/{self.world}/light_config", light, GzLight, GzBoolean, 1000)
        if not done or not reply.data:
            print(f"the lamp did not respond to {msg.data:.2f}")

    def on_image(self, side: str, msg: Any) -> None:
        ns = stamp_ns(msg.header)
        image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
        with self.lock:
            self.waiting[side][ns] = image
            if ns not in self.waiting["left"] or ns not in self.waiting["right"]:
                return
            pair = (ns, self.waiting["left"].pop(ns), self.waiting["right"].pop(ns))
            for images in self.waiting.values():
                for old in [k for k in images if k < ns]:
                    del images[old]
        self.rendered_late.append((self.newest_ns - ns) / 1e6)
        self.stereo_worker.put(pair)

    def publish_pair(self, pair: tuple[int, np.ndarray, np.ndarray]) -> None:
        ns, left, right = pair
        self.light = float(left[::8, ::8].mean())
        if self.is_failing(ns) and self.fault.kind in ("cameras", "darkness"):
            left, right = np.zeros_like(left), np.zeros_like(right)
        left, right = self.faults.stereo(left, right, *self.truth.pose(ns))
        self.left_out.publish(self.image(ns, left, "mono8", "camera_left"))
        self.right_out.publish(self.image(ns, right, "mono8", "camera_right"))
        self.sent_late.append((self.newest_ns - ns) / 1e6)
        if self.recorder:
            self.recorder.add_pair(ns, left, right)

    def publish_tof(self, msg: Any) -> None:
        depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
        self.tof_out.publish(self.image(stamp_ns(msg.header), self.faults.tof(depth, *self.truth.pose(stamp_ns(msg.header))), "32FC1", "tof"))

    def publish_thermal(self, taken: tuple[int, np.ndarray, np.ndarray]) -> None:
        ns, position, turn = taken
        self.thermal_out.publish(self.image(ns, self.faults.thermal(position, turn), "mono16", "thermal"))

    @staticmethod
    def image(ns: int, pixels: np.ndarray, encoding: str, frame: str) -> Image:
        out = Image()
        out.header.stamp.sec, out.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        out.header.frame_id = frame
        out.height, out.width = pixels.shape
        out.encoding, out.step = encoding, pixels.shape[1] * pixels.itemsize
        out.data.frombytes(pixels.tobytes())
        return out

    def stats(self) -> dict[str, Any]:
        """Counts, and how late pictures are: after rendering, and when they leave here."""
        def middle(values: deque[float]) -> float:
            return round(float(np.median(values)), 1) if values else 0.0
        return {"rendered_late_ms": middle(self.rendered_late), "sent_late_ms": middle(self.sent_late),
                "stereo_ms": self.stereo_worker.mean_ms(), "tof_ms": self.tof_worker.mean_ms(), "cpu_s": round(time.process_time(), 1),
                "stereo": self.stereo_worker.done, "stereo_dropped": self.stereo_worker.dropped,
                "tof": self.tof_worker.done, "tof_dropped": self.tof_worker.dropped,
                "thermal_ms": self.thermal_worker.mean_ms(), "thermal": self.thermal_worker.done, "thermal_dropped": self.thermal_worker.dropped}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--airframe", type=Path, required=True)
    parser.add_argument("--world", required=True)
    parser.add_argument("--model", required=True)
    parser.add_argument("--meta", type=Path, help="meta.json of a generated building")
    parser.add_argument("--truth", action="store_true", help="let PX4 steer by the true position instead of vision")
    parser.add_argument("--record", type=Path, help="also save stereo and IMU data here")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--charge", type=float, default=1.0, help="of the battery at the start, 0 to 1")
    parser.add_argument("--charge-after", type=float, default=0.4, help="charge that is left when the battery fails")
    parser.add_argument("--battery-log", type=Path)
    parser.add_argument("--fault", choices=["cameras", "darkness", "battery", "blocked"], default="", help="what fails during the flight")
    parser.add_argument("--fault-after", type=float, default=math.inf, help="metres from the start at which it fails")
    parser.add_argument("--fault-for", type=float, default=math.inf, help="seconds it stays broken")
    parser.add_argument("--fault-log", type=Path)
    args = parser.parse_args()
    rclpy.init()
    gateway = Gateway(args)
    try:
        threading.Thread(target=rclpy.spin, args=(gateway.node,), daemon=True).start()
        while rclpy.ok():
            time.sleep(5)
            print(json.dumps(gateway.stats()))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
