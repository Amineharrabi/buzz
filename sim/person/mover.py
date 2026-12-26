"""Moves the operator in Gazebo along a Walk. Gazebo loads this file through its own Python system loader.

In every physics step the model gets exactly the speed that brings it to the next place of the walk. Its real place is read back each time,
so nothing adds up. It is moved by speed and not by setting its place, because only then does the physics engine know that the ledge
moves, and friction carries the drone along.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from sim.person.walk import Walk, WalkConfig
from sim.worldgen.metadata import load_scene
from sim.worldgen.scene import Vec3

Turned = tuple[float, float, float, float]  # quaternion w, x, y, z
TOP_SPEED, TOP_SPIN = 3.0, 6.0  # m/s and rad/s. Anything above is a fault, and must not throw the drone off
# PX4 puts the drone into the dock 3.5 s after Gazebo has started its clock, at the place where the dock was at the start. In one case of 40 the sway has
# carried the ledge away by then, and the drone drops beside its guides. It takes off at 10 s at the earliest, and then everything sways as it should.
CALM_S = 6.0


def walk_config(start_s: float) -> WalkConfig:
    """How the operator moves in Gazebo."""
    return WalkConfig(start_s=start_s, calm_s=CALM_S)


def command(here: Vec3, turned: Turned, there: Vec3, yaw: float, dt: float) -> tuple[Vec3, Vec3]:
    """The speed and the turn rate, both in the model's own frame, that bring it there within one step."""
    w, x, y, z = turned
    way = tuple(q - p for p, q in zip(here, there, strict=True))
    # From the world into the model's frame: the inverse rotation.
    axes = ((1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)),
            (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)),
            (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)))
    speed = [sum(a * b for a, b in zip(axis, way, strict=True)) / dt for axis in axes]
    # The turn still missing, as seen from the model: conjugate(turned) * yaw.
    cos, sin = math.cos(yaw / 2), math.sin(yaw / 2)
    left = [w * cos + z * sin, -x * cos - y * sin, -y * cos + x * sin, -z * cos + w * sin]
    if left[0] < 0:
        left = [-v for v in left]
    size = math.sqrt(left[1] ** 2 + left[2] ** 2 + left[3] ** 2)
    scale = 2 / dt if size < 1e-9 else 2 * math.atan2(size, left[0]) / size / dt
    return _limit(speed, TOP_SPEED), _limit([v * scale for v in left[1:]], TOP_SPIN)


def _limit(values: list[float], top: float) -> Vec3:
    shrink = min(1.0, top / max(1e-9, math.sqrt(sum(v * v for v in values))))
    return values[0] * shrink, values[1] * shrink, values[2] * shrink


class Mover:
    """The interface Gazebo's loader expects. Times are simulation time, so the walk does not depend on how fast the computer is."""

    def configure(self, entity: int, sdf: Any, ecm: Any, events: Any) -> None:
        from gz.math7 import Vector3d  # only inside the simulator image
        from gz.sim8 import Link, Model
        self.vector = Vector3d
        self.link = Link(Model(entity).link_by_name(ecm, "body"))
        if not self.link.valid(ecm):  # Gazebo itself would crash here without a word
            raise RuntimeError("the operator's model has no link called body")
        self.link.enable_velocity_checks(ecm, True)  # without this Gazebo does not report the link's place
        self.walk = Walk(load_scene(Path(sdf.get_string("scene"))), sdf.get_string("script"), sdf.get_int("seed"), walk_config(sdf.get_double("start_s")))
        self.last = self.walk.place(0.0)

    def pre_update(self, info: Any, ecm: Any) -> None:
        dt = info.dt.total_seconds()
        if info.paused or dt <= 0:
            return
        # Gazebo has already moved its clock on: this is the time at the end of the step.
        there, yaw = self.walk.place(info.sim_time.total_seconds())
        pose = self.link.world_pose(ecm)
        if pose is None:  # not known in the very first step
            half = self.last[1] / 2
            here, turned = self.last[0], (math.cos(half), 0.0, 0.0, math.sin(half))
        else:
            p, r = pose.pos(), pose.rot()
            here, turned = (p.x(), p.y(), p.z()), (r.w(), r.x(), r.y(), r.z())
        speed, spin = command(here, turned, there, yaw, dt)
        self.link.set_linear_velocity(ecm, self.vector(*speed))
        self.link.set_angular_velocity(ecm, self.vector(*spin))
        self.last = there, yaw


def get_system() -> Mover:
    return Mover()
