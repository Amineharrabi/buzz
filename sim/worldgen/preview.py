"""Top-down pictures of a world, one panel per level, for people to look at."""

from __future__ import annotations

import numpy as np

from sim.worldgen.scene import Scene, Solid
from sim.worldgen.voxels import VOXEL, Reach, distance_to, half_extent

PIXEL_M = 0.04
MARGIN_M = 0.4
SLICES = (0.15, 1.2, 1.9)  # heights above the floor to look at
COLOURS: dict[str, tuple[int, int, int]] = {
    "wall": (45, 48, 56), "door": (150, 95, 45), "glass": (0, 160, 215), "mirror": (190, 40, 190),
    "street": (150, 150, 145), "rubble": (140, 125, 100), "stair": (110, 110, 200), "wire": (220, 40, 40), "rebar": (220, 90, 30),
}
WARM = (240, 205, 0)
FLOOR, REACHED, HOLE, PAPER = (222, 222, 222), (206, 236, 206), (250, 214, 150), (255, 255, 255)


def _paint(image: np.ndarray, solid: Solid, base: float, colour: tuple[int, int, int], grow: float) -> None:
    """Colour every pixel where the solid crosses one of the slice heights."""
    half = half_extent(solid) + grow
    height, width = image.shape[:2]
    x0, x1 = (int((solid.centre[0] + s * half[0] + MARGIN_M) / PIXEL_M) for s in (-1, 1))
    y0, y1 = (int((solid.centre[1] + s * half[1] + MARGIN_M) / PIXEL_M) for s in (-1, 1))
    xs, ys = np.arange(max(0, x0), min(width, x1 + 2)), np.arange(max(0, y0), min(height, y1 + 2))
    if not xs.size or not ys.size:
        return
    gx, gy = np.meshgrid((xs + 0.5) * PIXEL_M - MARGIN_M, (ys + 0.5) * PIXEL_M - MARGIN_M)
    for z in SLICES if solid.kind != "stair" else (solid.centre[2] - base,):
        points = np.stack([gx, gy, np.full_like(gx, base + z)], axis=-1).reshape(-1, 3)
        image[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1][(distance_to(solid, points) <= grow).reshape(gx.shape)] = colour


def level_image(scene: Scene, reach: Reach, level: int) -> np.ndarray:
    """RGB picture of one level, y pointing up."""
    shape = (round((scene.depth + 2 * MARGIN_M) / PIXEL_M), round((scene.width + 2 * MARGIN_M) / PIXEL_M))
    image = np.full((*shape, 3), PAPER, dtype=np.uint8)
    base = level * scene.level_height
    rows = np.arange(shape[0]) * PIXEL_M + PIXEL_M / 2 - MARGIN_M
    cols = np.arange(shape[1]) * PIXEL_M + PIXEL_M / 2 - MARGIN_M
    gx, gy = np.meshgrid(cols, rows)
    inside = (gx > 0) & (gx < scene.width) & (gy > 0) & (gy < scene.depth)
    i = np.clip((gx / VOXEL).astype(int), 0, reach.columns[level].shape[0] - 1)
    j = np.clip((gy / VOXEL).astype(int), 0, reach.columns[level].shape[1] - 1)
    image[inside] = FLOOR
    image[inside & reach.columns[level][i, j]] = REACHED
    if level > 0:  # openings in this level's floor
        floor = np.zeros(shape, dtype=bool)
        for slab in (s for s in scene.solids if s.kind == "slab" and s.level == level - 1):
            floor |= (np.abs(gx - slab.centre[0]) <= slab.size[0] / 2) & (np.abs(gy - slab.centre[1]) <= slab.size[1] / 2)
        image[inside & ~floor] = HOLE
    for solid in (s for s in scene.solids if s.level == level and s.kind in COLOURS):
        thin = solid.kind in ("wire", "rebar", "glass", "mirror")
        _paint(image, solid, base, COLOURS[solid.kind], 0.035 if thin else 0.0)
    for warm in (h for h in scene.heat if h.level == level):
        _paint(image, Solid(warm.kind, "box", warm.centre, warm.size, "wall", level=level), base, WARM, 0.035)
    if level == 0:
        sx, sy = int((scene.start[0] + MARGIN_M) / PIXEL_M), 0
        image[sy:sy + 8, max(0, sx - 6):sx + 7] = (20, 160, 60)
    return image[::-1]


def world_image(scene: Scene, reach: Reach) -> np.ndarray:
    """All levels side by side, ground floor first."""
    panels = [level_image(scene, reach, level) for level in range(scene.levels)]
    gap = np.full((panels[0].shape[0], 10, 3), 255, dtype=np.uint8)
    return np.concatenate([part for panel in panels for part in (panel, gap)][:-1], axis=1)


def contact_sheet(images: list[np.ndarray], columns: int = 4) -> np.ndarray:
    """Several pictures on one page."""
    height, width = max(i.shape[0] for i in images) + 16, max(i.shape[1] for i in images) + 16
    rows = -(-len(images) // columns)
    sheet = np.full((rows * height, columns * width, 3), 255, dtype=np.uint8)
    for n, image in enumerate(images):
        y, x = n // columns * height + 8, n % columns * width + 8
        sheet[y:y + image.shape[0], x:x + image.shape[1]] = image
    return sheet
