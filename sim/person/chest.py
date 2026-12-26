"""The sensors on the operator's chest: their own tracker, the radio that measures the distance to the drone, and a depth camera.

  python -m sim.person.chest --station station:5700 --world sim/worlds/seed_0004 --run /run_out

runs them in the full simulator. It reads the true places of the drone and the operator from truth.csv and operator.csv, and sends the
station what the sensors make of them. In reality a wire does that, so nothing gets lost here.
"""

from __future__ import annotations

import argparse
import math
import signal
import socket
import sys
import time
import zlib
from collections.abc import Callable
from pathlib import Path

import chest_pb2
import numpy as np

from sim.link.relay import Tail
from sim.person.ranging import Ranger, RangerConfig
from sim.person.tracker import OwnTracker, TrackerConfig
from sim.person.walk import DockPose
from sim.sensors.corruption import DepthModel, corrupt_ranges, true_ranges
from sim.sensors.raycast import SceneRays
from sim.worldgen.metadata import load_scene
from sim.worldgen.scene import Scene
from station.companion import CompanionConfig
from station.mapping.scan import pixel_rays, quantise

Look = Callable[[np.ndarray, np.ndarray, DepthModel], np.ndarray]  # from an eye along unit rays to the true distances
EVERY_S = 0.05
PICTURE_S = 1.0


def pack(depth: np.ndarray) -> bytes:
    """A depth picture as the drone sends it, see link_node.cpp."""
    return zlib.compress(np.diff(depth.astype(np.int16), axis=1, prepend=0).astype(np.uint8).tobytes(), 9)


class ChestSensors:
    def __init__(self, scene: Scene, rng: np.random.Generator, own: TrackerConfig = TrackerConfig()) -> None:
        self.scene, self.rng, self.model = scene, rng, DepthModel()
        self.tracker, self.ranger = OwnTracker(own, rng), Ranger(scene, RangerConfig(), rng)
        self.camera = CompanionConfig().picture
        pixels = pixel_rays(self.camera)
        self.length = np.linalg.norm(pixels, axis=1)
        self.rays = pixels / self.length[:, None]

    def sense(self, pose: DockPose, drone: np.ndarray, look: Look | None = None) -> chest_pb2.Chest:
        """What the station is told. With look, there is a depth picture too."""
        place, yaw = self.tracker.step(pose)
        out = chest_pb2.Chest(time_s=pose.time_s, yaw=yaw)
        out.position.x, out.position.y, out.position.z = place
        distance = self.ranger.measure(np.array(pose.position), drone, pose.time_s, pose)
        if distance is not None:
            out.range_m = distance
        if look is not None:
            out.packed = self._picture(pose, look)
        return out

    def _picture(self, pose: DockPose, look: Look) -> bytes:
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        eye, rays = np.array(pose.position) + turn @ np.array(self.camera.mount), self.rays @ turn.T
        depth = corrupt_ranges(self.scene, eye, rays, look(eye, rays, self.model), self.model, self.rng) / self.length
        return pack(quantise(depth, self.model.max_range).reshape(self.camera.height, self.camera.width))


def pose_from(row: list[float]) -> DockPose:
    """From a line of operator.csv: time, place and turn as a quaternion."""
    time_s, x, y, z, qw, qx, qy, qz = row
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return DockPose(time_s, (x, y, z), yaw, (0.0, 0.0, 0.0), False)  # the sensors need neither the speed nor what the script says


class Wire:
    """To the station. While it is not there yet, messages are dropped."""

    def __init__(self, address: str) -> None:
        host, port = address.rsplit(":", 1)
        self.address, self.found = (host, int(port)), False
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, message: bytes) -> None:
        try:
            if not self.found:
                self.socket.connect(self.address)
                self.found = True
            self.socket.send(message)
        except OSError:
            pass


def run(args: argparse.Namespace) -> None:
    scene = load_scene(args.world / "meta.json")
    sensors, rays, wire = ChestSensors(scene, np.random.default_rng([scene.seed, args.seed, 3])), SceneRays(scene), Wire(args.station)
    drone, operator = Tail(args.run / "truth.csv"), Tail(args.run / "operator.csv")
    sent_s = pictured_s = -math.inf
    while True:
        time.sleep(0.01)
        there, here = drone.row(), operator.row()
        if there is None or here is None or here[0] - sent_s < EVERY_S:
            continue
        sent_s = here[0]
        picture = sent_s - pictured_s >= PICTURE_S
        pictured_s = sent_s if picture else pictured_s
        wire.send(sensors.sense(pose_from(here), np.array(there[1:4]), (lambda eye, look, model: true_ranges(rays, eye, look, model)) if picture else None)
                  .SerializeToString())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--station", default="station:5700", help="host:port")
    parser.add_argument("--world", type=Path, required=True, help="folder with meta.json")
    parser.add_argument("--run", type=Path, required=True, help="folder with truth.csv and operator.csv")
    parser.add_argument("--seed", type=int, default=0)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    run(parser.parse_args())


if __name__ == "__main__":
    main()
