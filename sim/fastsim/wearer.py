"""The operator in the fast tier: walks through the same building, wears the sensors, and carries the dock.

The markers are not rendered. Whether a camera can read one, and how far off the reading is, follows published measurements
(docs/docking_numbers.md) and is the same as in onboard/buzz_core/test/test_docking.cpp.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

import chest_pb2
import numpy as np
from buzz_fast import Boxes

from sim.person.body import MARKERS, BodyConfig, parts
from sim.person.chest import ChestSensors
from sim.person.tracker import TrackerConfig
from sim.person.walk import DockPose, Walk
from sim.worldgen.scene import Scene, Solid, rotation

Seen = tuple[int, tuple[float, float, float], float]  # marker, its place in the drone's level frame, and the way it faces
WAIT = ("follow", "leave")          # these set off when they are told to. A tour starts by itself, and somebody who stands never does
BODY = ("operator_torso", "operator_head", "operator_leg_left", "operator_leg_right")


@dataclass(frozen=True)
class SightModel:
    """How the cameras read a marker."""

    focal_px: float = 343.5
    half_width_px: float = 320.0
    half_height_px: float = 200.0
    ahead_m: float = 0.05          # of the drone's centre
    half_base_m: float = 0.025     # to each side
    least_px: float = 25.0         # a smaller marker cannot be read. Published: 14 for perfect pictures
    steepest: float = math.cos(math.radians(65))
    found: float = 0.95            # share of pictures in which a readable marker is found. Published: 99.9% in smooth motion
    found_dark: float = 0.90       # and in dim light
    wrong: float = 0.01            # share of readings that are somewhere else (assumed)
    wrong_m: float = 0.2           # by about this much in each direction (assumed)
    corner_px: float = 0.3         # typical error of a corner (assumed)
    turn_error: float = 0.05       # of the way it faces, in radians (assumed)
    lens: float = 0.005            # every distance is wrong by this share, the same during a whole flight (assumed)
    aim_rad: float = math.radians(0.3)  # and the cameras look this far past where they should, the same during a whole flight (assumed)
    late_steps: int = 2            # simulation steps until the drone knows about it


def _boxes(solids: Sequence[Solid]) -> Boxes:
    return Boxes(np.array([s.centre for s in solids]), np.array([s.size for s in solids]) / 2, np.array([rotation(s.rpy) for s in solids]), [0] * len(solids))


class FastOperator:
    def __init__(self, scene: Scene, script: str, seed: int, rng: np.random.Generator, own: TrackerConfig = TrackerConfig(), config: BodyConfig = BodyConfig()) -> None:
        self.rng = rng
        self.walk = Walk(scene, script, seed)
        self.waits = script in WAIT
        if self.waits:
            self.walk.wait()
        self.sensors = ChestSensors(scene, rng, own)
        self.config, self.sight = config, SightModel()
        self.sight = replace(self.sight, found=self.sight.found_dark) if scene.ambient < 0.15 else self.sight
        self.lens, self.aim = 1 + self.sight.lens * float(rng.normal()), self.sight.aim_rad * rng.normal(size=2)
        # Both in the frame of the dock, which they are fixed to.
        self.everything, self.body = _boxes(parts(self.config)), _boxes([s for s in parts(self.config) if s.kind in BODY])
        self.pose = self.walk.at(0.0)

    def move(self, now: float) -> DockPose:
        self.pose = self.walk.at(now)
        return self.pose

    def set_off(self, now: float) -> None:
        """Begin to walk, if the script has been waiting for that."""
        if self.waits:
            self.waits = False
            self.walk.set_off(now)

    def _turn(self) -> np.ndarray:
        c, s = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    def seat(self, place: np.ndarray) -> np.ndarray:
        """The same place in the dock's frame: ahead of the chest, to the operator's left, and up, from where a docked drone would be."""
        return (place - np.array(self.pose.position)) @ self._turn()

    def place(self, seat: np.ndarray) -> np.ndarray:
        """From the dock's frame back into the world."""
        return np.array(self.pose.position) + self._turn() @ seat

    def ranges(self, eye: np.ndarray, look: np.ndarray, most: float, glass_angle: float) -> np.ndarray:
        """What sensors see of the operator and the dock."""
        return self.everything.ranges(tuple(self.seat(eye)), look @ self._turn(), most, glass_angle)

    def room(self, place: np.ndarray) -> float:
        """From a place to the torso, the head or a leg. Ledge, guides and board are left out."""
        return self.body.distance(tuple(self.seat(place)))

    def chest(self, now: float, drone: np.ndarray, building: Boxes | None = None) -> chest_pb2.Chest:
        """What the sensors on the chest tell the station. With the building, there is a depth picture too."""
        pose = replace(self.pose, time_s=now)
        if building is None:
            return self.sensors.sense(pose, drone)
        return self.sensors.sense(pose, drone, lambda eye, rays, model: building.ranges(tuple(eye), rays, model.max_range, model.glass_angle))

    def markers(self, drone: np.ndarray, yaw: float, lean: float = 0.0) -> list[Seen]:
        """What both cameras of a drone at this place read from the board. lean: how far its nose points down, which moves everything up in the picture."""
        c, s = math.cos(yaw), math.sin(yaw)
        facing, out = math.remainder(self.pose.yaw - yaw, 2 * math.pi), []
        for marker in MARKERS:
            x, y, z = self.place(np.array([self.config.board_x, marker.left_m, marker.up_m])) - drone
            place = np.array([c * x + s * y, -s * x + c * y, z])
            for side in (self.sight.half_base_m, -self.sight.half_base_m):
                if (seen := self._read(marker.side_m, place, facing, side, lean)) is not None:
                    out.append((marker.id, *seen))
        return out

    def _read(self, side_m: float, place: np.ndarray, facing: float, camera_left: float, lean: float) -> tuple[tuple[float, float, float], float] | None:
        m, far = self.sight, place - [self.sight.ahead_m, camera_left, 0.0]
        if far[0] < 0.03:
            return None
        size, straight = m.focal_px * side_m / far[0], -(math.cos(facing) * far[0] + math.sin(facing) * far[1]) / float(np.linalg.norm(far))
        across, upwards = abs(far[1]) / far[0] * m.focal_px, abs(far[2] / far[0] + lean) * m.focal_px
        inside = across + 0.6 * size < m.half_width_px and upwards + 0.6 * size < m.half_height_px
        if size < m.least_px or straight < m.steepest or not inside or self.rng.random() > m.found:
            return None
        off = m.corner_px / m.focal_px * far[0]  # to the side. Along the line of sight it is worse, and grows with the distance
        seen = self.lens * far + self.rng.normal(0, 1, 3) * [off * far[0] / side_m, off / 2, off / 2] + [m.ahead_m, camera_left, 0.0]
        seen[1:] += float(far[0]) * self.aim
        if self.rng.random() < m.wrong:
            seen += self.rng.normal(0, m.wrong_m, 3)
        return (float(seen[0]), float(seen[1]), float(seen[2])), facing + float(self.rng.normal(0, m.turn_error))
