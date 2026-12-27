"""The world as plain data: one list of solids that every consumer shares.

Gazebo files, map truth, reachability and sensor models are all derived from a Scene,
so they cannot disagree about where a wall is.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Literal

Vec3 = tuple[float, float, float]
Shape = Literal["box", "cylinder"]
# What a solid is made of. Sensor models treat glass and mirror differently from the rest.
Material = Literal["wall", "plain_wall", "floor", "ceiling", "concrete", "wood", "metal", "glass", "mirror", "ground"]


def q(value: float) -> float:
    """Round to 0.1 mm, so files are identical on every platform."""
    return round(value, 4) + 0.0


@dataclass(frozen=True)
class Solid:
    """A box (size = x, y, z) or a cylinder (size = diameter, diameter, length along its z axis)."""

    kind: str
    shape: Shape
    centre: Vec3
    size: Vec3
    material: Material
    rpy: Vec3 = (0.0, 0.0, 0.0)
    level: int = 0

    def __post_init__(self) -> None:
        for name in ("centre", "size", "rpy"):
            object.__setattr__(self, name, tuple(q(v) for v in getattr(self, name)))
        if min(self.size) < 0.001:
            raise ValueError(f"{self.kind}: every side must be at least 1 mm, got {self.size}")


@dataclass(frozen=True)
class Rect:
    """Axis-aligned rectangle on the floor plan, in metres."""

    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def width(self) -> float:
        return self.x1 - self.x0

    @property
    def depth(self) -> float:
        return self.y1 - self.y0

    @property
    def centre(self) -> tuple[float, float]:
        return (self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2

    def shrink(self, margin: float) -> Rect:
        return Rect(self.x0 + margin, self.y0 + margin, self.x1 - margin, self.y1 - margin)

    def contains(self, other: Rect) -> bool:
        e = 1e-9
        return self.x0 <= other.x0 + e and self.y0 <= other.y0 + e and self.x1 >= other.x1 - e and self.y1 >= other.y1 - e

    def overlaps(self, other: Rect) -> bool:
        e = 1e-9
        return self.x0 < other.x1 - e and other.x0 < self.x1 - e and self.y0 < other.y1 - e and other.y0 < self.y1 - e


@dataclass(frozen=True)
class Room:
    level: int
    rect: Rect
    lamp: float  # brightness, 0 means no working lamp
    textured: bool  # False gives plain walls, which visual odometry struggles with


@dataclass(frozen=True)
class Smoke:
    """A cloud with extra light extinction per metre inside a sphere."""

    centre: Vec3
    radius: float
    extinction: float


@dataclass(frozen=True)
class Heat:
    """A box that is warmer than the room around it. What it is stays in here: drone and station only ever learn where it is warm."""

    kind: str
    centre: Vec3
    size: Vec3
    kelvin: float  # above the surroundings
    level: int = 0

    def __post_init__(self) -> None:
        for name in ("centre", "size"):
            object.__setattr__(self, name, tuple(q(v) for v in getattr(self, name)))


@dataclass
class Scene:
    """Everything there is to know about one generated building."""

    seed: int
    width: float
    depth: float
    levels: int
    level_height: float
    start: Vec3
    start_yaw: float
    ambient: float
    dust: float  # light extinction per metre everywhere
    rooms: list[Room] = field(default_factory=list)
    solids: list[Solid] = field(default_factory=list)
    smoke: list[Smoke] = field(default_factory=list)
    counts: dict[str, int] = field(default_factory=dict)  # hazards actually placed
    heat: list[Heat] = field(default_factory=list)  # whatever of it stands in a room is also one of the solids

    def ground(self) -> Solid:
        """The terrain around the building. Not part of solids, because every scene has it."""
        return Solid("ground", "box", (self.width / 2, self.depth / 2, -0.05), (60.0, 60.0, 0.1), "ground")

    def note(self, hazard: str, amount: int = 1) -> None:
        self.counts[hazard] = self.counts.get(hazard, 0) + amount


Matrix = tuple[Vec3, Vec3, Vec3]


def rotation(rpy: Vec3) -> Matrix:
    """Rotation matrix for roll, pitch, yaw, in Gazebo's convention (Rz * Ry * Rx)."""
    (sr, cr), (sp, cp), (sy, cy) = ((math.sin(a), math.cos(a)) for a in rpy)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
