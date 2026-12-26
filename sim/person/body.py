"""What the operator looks like: a body of plain boxes, the ledge with its guides, and the board with the markers.

All of it is fixed to the dock pose: x the way the chest faces, y to the operator's left, z up. Only boxes are used, because ray casting
treats cylinders as square rods, and both simulators should see the same person.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, replace

import numpy as np

from sim.person.markers import Marker, white_squares
from sim.person.walk import DockPose
from sim.worldgen.building import DOCK_HEIGHT
from sim.worldgen.mesh import Mesh
from sim.worldgen.scene import Solid, Vec3

# Id 0 is seen from far away, the row of small ones over the ledge. Any lower, and the cameras lose them just before the drone sinks into the guides. A row, because
# this close a camera sees only 11 cm of the board: with two markers, a slip of 3 cm to the side was enough to lose both.
ROW = (0.052, 0.026, 0.0, -0.026, -0.052)  # to the operator's left
MARKERS = (Marker(0, 0.09, 0.0, 0.115), *(Marker(1 + i, 0.02, left, 0.045) for i, left in enumerate(ROW)))


@dataclass(frozen=True)
class BodyConfig:
    """Lengths in metres. Sizes of the body are those of an average adult with a vest (assumed)."""

    height_m: float = 1.80
    dock_height_m: float = DOCK_HEIGHT
    chest_m: float = 0.12               # from the dock pose back to the chest
    torso_m: Vec3 = (0.24, 0.45, 0.65)  # deep, wide, high
    hips_m: float = 0.85                # above the ground
    head_m: Vec3 = (0.20, 0.16, 0.28)
    leg_m: float = 0.13                 # thick
    leg_apart_m: float = 0.10           # from the middle to each leg

    drone_width_m: float = 0.100        # as in config/airframes/buzz_100.toml
    drone_height_m: float = 0.035
    seat_m: float = 0.106               # width between the guides where the drone sits
    ledge_thick_m: float = 0.010
    # Sloped sides left, right and in front. A funnel is what makes docking reliable in published work (research for M6).
    guides: bool = True
    guides_open_m: float = 0.156        # width at the top of the guides
    guides_high_m: float = 0.025
    guide_thick_m: float = 0.005        # (assumed)
    guide_friction: float = 0.2         # smooth plastic (assumed). At 45 degrees a drone slides down below 1.0

    board_ahead_m: float = 0.010        # the board's front, from the chest
    board_thick_m: float = 0.006
    board_wide_m: float = 0.130
    board_top_m: float = 0.175          # above the dock pose
    markers: tuple[Marker, ...] = MARKERS

    @classmethod
    def for_drone(cls, width_m: float) -> BodyConfig:
        """The same dock for a drone of another size: a wider seat, further from the chest, with the same slack and the same guides."""
        wider = width_m - cls.drone_width_m
        return cls(drone_width_m=width_m, seat_m=cls.seat_m + wider, guides_open_m=cls.guides_open_m + wider, chest_m=cls.chest_m + wider / 2)

    @property
    def seat_z(self) -> float:
        """The surface the drone stands on."""
        return -self.drone_height_m / 2

    @property
    def board_x(self) -> float:
        """The front of the board."""
        return self.board_ahead_m - self.chest_m


def parts(config: BodyConfig = BodyConfig()) -> list[Solid]:
    """Everything, in the frame of the dock pose."""
    c, person = config, "concrete"  # sensors only care about glass and mirrors, and concrete stops the radio about as well as a body does
    axis, ground = -c.chest_m - c.torso_m[0] / 2, -c.dock_height_m
    top = c.height_m + ground
    legs = [Solid(f"operator_leg_{side}", "box", (axis, y, ground + c.hips_m / 2), (c.leg_m, c.leg_m, c.hips_m), person)  # type: ignore[arg-type]
            for side, y in (("left", c.leg_apart_m), ("right", -c.leg_apart_m))]
    back, low = -c.chest_m, c.seat_z - c.ledge_thick_m
    return [
        Solid("operator_torso", "box", (axis, 0.0, ground + c.hips_m + c.torso_m[2] / 2), c.torso_m, person),  # type: ignore[arg-type]
        Solid("operator_head", "box", (axis, 0.0, top - c.head_m[2] / 2), c.head_m, person),  # type: ignore[arg-type]
        *legs,
        Solid("operator_ledge", "box", ((c.seat_m / 2 + back) / 2, 0.0, (c.seat_z + low) / 2),
              (c.seat_m / 2 - back, c.seat_m, c.ledge_thick_m), "wood"),
        *(_guides(c) if c.guides else []),
        Solid("operator_board", "box", (c.board_x - c.board_thick_m / 2, 0.0, (c.seat_z + c.board_top_m) / 2),
              (c.board_thick_m, c.board_wide_m, c.board_top_m - c.seat_z), "wood"),
    ]


def _guides(c: BodyConfig) -> list[Solid]:
    """Plates that rise outwards from the edges of the seat. Where two meet, each ends hidden below the other."""
    out, seat = (c.guides_open_m - c.seat_m) / 2, c.seat_m / 2
    slope, length = math.atan2(c.guides_high_m, out), math.hypot(out, c.guides_high_m)
    # The middle of a plate lies half its thickness below its surface, which runs from the seat's edge to the top.
    away = seat + out / 2 + math.sin(slope) * c.guide_thick_m / 2
    z = c.seat_z + c.guides_high_m / 2 - math.cos(slope) * c.guide_thick_m / 2
    back, front = c.board_x, c.guides_open_m / 2
    sides = [Solid(f"operator_guide_{name}", "box", ((front + back) / 2, sign * away, z), (front - back, length, c.guide_thick_m), "wood",
                   (sign * slope, 0.0, 0.0)) for name, sign in (("left", 1), ("right", -1))]
    # The one towards the chest hides nothing: it ends 1 cm below the cameras of a drone in the seat, and the markers begin above it.
    ends = [Solid("operator_guide_back", "box", (-away, 0.0, z), (length, c.guides_open_m, c.guide_thick_m), "wood", (0.0, slope, 0.0))]
    return [*sides, *ends, Solid("operator_guide_front", "box", (away, 0.0, z), (length, c.guides_open_m, c.guide_thick_m), "wood", (0.0, -slope, 0.0))]


def body(pose: DockPose, config: BodyConfig = BodyConfig()) -> list[Solid]:
    """Torso, head, legs, ledge with guides, and marker board in the world, for ray casting."""
    (x, y, z), cos, sin = pose.position, math.cos(pose.yaw), math.sin(pose.yaw)
    return [replace(s, centre=(x + cos * s.centre[0] - sin * s.centre[1], y + sin * s.centre[0] + cos * s.centre[1], z + s.centre[2]),
                    rpy=(s.rpy[0], s.rpy[1], s.rpy[2] + pose.yaw)) for s in parts(config)]


def black_mesh(config: BodyConfig = BodyConfig()) -> Mesh:
    """The black squares of all markers and the specks around them, a hair in front of the white board. Real squares need no texture, so nothing can come out
    mirrored, upside down or blurred."""
    mesh, x = Mesh(), config.board_x + 0.0005
    for marker in config.markers:
        s = marker.square_m
        left, top = marker.left_m - marker.side_m / 2, marker.up_m + marker.side_m / 2
        for row, squares in enumerate(white_squares(marker)):
            for first, last in _runs(~squares):
                y0, y1, z0, z1 = left + first * s, left + last * s, top - (row + 1) * s, top - row * s
                mesh.quad([(x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)], [(0, 0), (1, 0), (1, 1), (0, 1)], (1.0, 0.0, 0.0))
    for y0, y1, z0, z1 in specks(config):
        mesh.quad([(x, y0, z0), (x, y1, z0), (x, y1, z1), (x, y0, z1)], [(0, 0), (1, 0), (1, 1), (0, 1)], (1.0, 0.0, 0.0))
    return mesh


def specks(config: BodyConfig = BodyConfig()) -> list[tuple[float, float, float, float]]:
    """Small black patches printed on the free parts of the board, as (right, left, low, high). Close to the board the cameras see nothing else, and the drone needs
    corners to hold on to. They keep away from the markers, which need a white edge of one square."""
    rng, wide, out = random.Random(1), config.board_wide_m / 2 - 0.003, []
    for _ in range(4000):
        w, h = rng.uniform(0.003, 0.009), rng.uniform(0.003, 0.009)
        y, z = rng.uniform(-wide, wide - w), rng.uniform(config.seat_z + 0.004, config.board_top_m - 0.003 - h)
        near_marker = any(y < m.left_m + m.side_m / 2 + 1.3 * m.square_m and y + w > m.left_m - m.side_m / 2 - 1.3 * m.square_m and
                          z < m.up_m + m.side_m / 2 + 1.3 * m.square_m and z + h > m.up_m - m.side_m / 2 - 1.3 * m.square_m for m in config.markers)
        if not near_marker and all(y > b + 0.002 or y + w < a - 0.002 or z > d + 0.002 or z + h < c - 0.002 for a, b, c, d in out):
            out.append((y, y + w, z, z + h))
    return out


def vest_mesh(config: BodyConfig = BodyConfig()) -> Mesh:
    """Pockets, straps and seams on the chest, a hair in front of it (assumed). Nobody wears a perfectly smooth grey surface, and on one the drone's vision has nothing to track."""
    mesh, rng, x, (_, wide, high) = Mesh(), random.Random(2), 0.001 - config.chest_m, config.torso_m
    low = config.hips_m - config.dock_height_m
    for _ in range(140):
        w, h = rng.choice([(0.05, 0.008), (0.008, 0.05), (0.03, 0.02), (0.015, 0.012), (0.09, 0.012)])
        y, z = rng.uniform(-wide / 2, wide / 2 - w), rng.uniform(low, low + high - h)
        mesh.quad([(x, y, z), (x, y + w, z), (x, y + w, z + h), (x, y, z + h)], [(0, 0), (1, 0), (1, 1), (0, 1)], (1.0, 0.0, 0.0))
    return mesh


def _runs(black: np.ndarray) -> list[tuple[int, int]]:
    """Neighbouring black squares of one row, as (first, one after the last)."""
    edges = np.flatnonzero(np.diff(np.pad(black.astype(int), 1)))
    return [(int(a), int(b)) for a, b in zip(edges[::2], edges[1::2], strict=True)]
