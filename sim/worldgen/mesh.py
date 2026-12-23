"""Turn solids into one textured mesh per surface look, with texture detail at true scale."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from sim.worldgen.scene import Solid, Vec3, q, rotation

# Gazebo warns about meshes without a material. The world file then replaces it with the textured one.
MATERIAL_FILE = "newmtl surface\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\n"
TILE_M = 2.0  # one texture image covers 2 x 2 m
# Corners of each box face (signs of x, y, z), counter-clockwise from outside, and the two axes that span it.
FACES: tuple[tuple[int, int, tuple[Vec3, Vec3, Vec3, Vec3], tuple[int, int]], ...] = (
    (0, 1, ((1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1)), (1, 2)),
    (0, -1, ((-1, 1, -1), (-1, -1, -1), (-1, -1, 1), (-1, 1, 1)), (1, 2)),
    (1, 1, ((1, 1, -1), (-1, 1, -1), (-1, 1, 1), (1, 1, 1)), (0, 2)),
    (1, -1, ((-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1)), (0, 2)),
    (2, 1, ((-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)), (0, 1)),
    (2, -1, ((-1, 1, -1), (1, 1, -1), (1, -1, -1), (-1, -1, -1)), (0, 1)),
)


@dataclass
class Mesh:
    """Triangles in Wavefront OBJ form."""

    vertices: list[str] = field(default_factory=list)
    uvs: list[str] = field(default_factory=list)
    normals: list[str] = field(default_factory=list)
    faces: list[str] = field(default_factory=list)

    def quad(self, corners: list[Vec3], uv: list[tuple[float, float]], normal: Vec3) -> None:
        first = len(self.vertices) + 1
        self.vertices += [f"v {q(x):.4f} {q(y):.4f} {q(z):.4f}" for x, y, z in corners]
        self.uvs += [f"vt {q(u):.4f} {q(v):.4f}" for u, v in uv]
        self.normals.append(f"vn {q(normal[0]):.4f} {q(normal[1]):.4f} {q(normal[2]):.4f}")
        n = len(self.normals)
        for a, b, c in ((0, 1, 2), (0, 2, 3)):
            self.faces.append(" ".join(["f", *(f"{first + i}/{first + i}/{n}" for i in (a, b, c))]))

    def text(self) -> str:
        return "\n".join(["mtllib surface.mtl", "o surface", *self.vertices, *self.uvs, *self.normals, "usemtl surface", *self.faces]) + "\n"


def add_box(mesh: Mesh, solid: Solid, index: int) -> None:
    """Add the six faces. Each solid starts at its own place in the texture, so walls do not look alike."""
    r = rotation(solid.rpy)
    half = [s / 2 for s in solid.size]
    shift = (index * 0.37 % 1.0, index * 0.61 % 1.0)
    for axis, sign, corners, (u_axis, v_axis) in FACES:
        points, uv = [], []
        for corner in corners:
            local = [corner[k] * half[k] for k in range(3)]
            points.append(tuple(solid.centre[i] + sum(r[i][k] * local[k] for k in range(3)) for i in range(3)))
            uv.append((local[u_axis] / TILE_M + shift[0], local[v_axis] / TILE_M + shift[1]))
        mesh.quad(points, uv, (r[0][axis] * sign, r[1][axis] * sign, r[2][axis] * sign))


def add_rod(mesh: Mesh, solid: Solid, sides: int = 6) -> None:
    """Add a wire or bar as a thin prism without end caps."""
    r = rotation(solid.rpy)
    radius, half = solid.size[0] / 2, solid.size[2] / 2

    def place(local: Vec3) -> Vec3:
        return tuple(solid.centre[i] + sum(r[i][k] * local[k] for k in range(3)) for i in range(3))  # type: ignore[return-value]

    ring = [(radius * math.cos(2 * math.pi * i / sides), radius * math.sin(2 * math.pi * i / sides)) for i in range(sides + 1)]
    for (x0, y0), (x1, y1) in zip(ring, ring[1:], strict=False):
        mid = math.hypot(x0 + x1, y0 + y1)
        normal = ((x0 + x1) / mid, (y0 + y1) / mid, 0.0)
        turned: Vec3 = tuple(sum(r[i][k] * normal[k] for k in range(3)) for i in range(3))  # type: ignore[assignment]
        mesh.quad([place((x0, y0, -half)), place((x1, y1, -half)), place((x1, y1, half)), place((x0, y0, half))],
                  [(0, 0), (0.1, 0), (0.1, 1), (0, 1)], turned)


def add_solid(mesh: Mesh, solid: Solid, index: int) -> None:
    if solid.shape == "box":
        add_box(mesh, solid, index)
    else:
        add_rod(mesh, solid)
