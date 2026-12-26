"""Pictures for the documentation, rendered by the same Gazebo that flies the drone. Nothing is retouched.

  python -m sim.pictures drone config/airframes/buzz_100.toml out_folder            the design, built from the numbers in its file
  python -m sim.pictures flight eval/runs/<run> out.png [--turn 35] [--far 1.0]      a recorded flight in its building, with the roof off
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import tempfile
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

from sim.airframes.spec import Airframe, load
from sim.bench.render_bench import MODE_ENV
from sim.bench.snapshot import grab_image
from sim.person.body import BodyConfig, black_mesh, vest_mesh
from sim.person.gazebo import MESH, VEST, model_sdf
from sim.worldgen.gazebo import meshes, world_sdf, write_textures
from sim.worldgen.mesh import MATERIAL_FILE
from sim.worldgen.metadata import load_scene
from sim.worldgen.png import write_rgb
from sim.worldgen.scene import Scene, Solid

# Colours of a hand-built prototype: printed guards, bare boards, shrink wrap.
PRINTED, CARBON, BOARD, METAL, BLACK, WRAP, BLADE, LENS, GOLD = ("0.78 0.76 0.70", "0.09 0.09 0.10", "0.05 0.24 0.13", "0.55 0.55 0.57", "0.03 0.03 0.03", "0.13 0.25 0.55",
                                                                 "0.75 0.33 0.10", "0.02 0.03 0.08", "0.70 0.55 0.20")


class Parts:
    """Collects visuals of one Gazebo link."""

    def __init__(self) -> None:
        self.text: list[str] = []

    def add(self, shape: str, at: tuple[float, float, float], colour: str, rpy: tuple[float, float, float] = (0.0, 0.0, 0.0), shine: float = 0.08) -> None:
        pose = " ".join(f"{v:.5f}" for v in (*at, *rpy))
        self.text.append(f'<visual name="p{len(self.text)}"><pose>{pose}</pose><geometry>{shape}</geometry><material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse>'
                         f"<specular>{shine} {shine} {shine} 1</specular></material></visual>")

    def box(self, size: tuple[float, float, float], at: tuple[float, float, float], colour: str, rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        self.add(f"<box><size>{size[0]:.5f} {size[1]:.5f} {size[2]:.5f}</size></box>", at, colour, rpy)

    def rod(self, radius: float, length: float, at: tuple[float, float, float], colour: str, rpy: tuple[float, float, float] = (0.0, 0.0, 0.0), shine: float = 0.08) -> None:
        self.add(f"<cylinder><radius>{radius:.5f}</radius><length>{length:.5f}</length></cylinder>", at, colour, rpy, shine)

    def ball(self, radius: float, at: tuple[float, float, float], colour: str) -> None:
        self.add(f"<sphere><radius>{radius:.4f}</radius></sphere>", at, colour)


def design(frame: Airframe) -> Parts:
    """The drone as docs/airframe.md describes it. Sizes that are in its file come from there, the rest are those of real parts (assumed)."""
    p, g, off = Parts(), frame.geometry, frame.motor_offset_m
    ring, top = g.prop_diameter_m / 2 + g.guard_gap_m + g.guard_thickness_m / 2, g.body_height_m / 2
    plane = top - 0.006                                            # of the propellers
    corners = [(sx * off, sy * off, sx * sy) for sx in (1, -1) for sy in (1, -1)]
    for n, (x, y, spin) in enumerate(corners):
        pieces = 40
        for i in range(pieces):                                    # the guard, printed: two hoops with posts in between
            a = 2 * math.pi * (i + 0.5) / pieces
            at, chord = (x + ring * math.cos(a), y + ring * math.sin(a)), 2 * ring * math.tan(math.pi / pieces) + 0.0002
            for z in (plane + 0.0045, plane - 0.0065):
                p.box((g.guard_thickness_m, chord, 0.0018), (*at, z), PRINTED, (0.0, 0.0, a))
            if i % 5 == 0:
                p.box((g.guard_thickness_m, 0.0016, 0.011), (*at, plane - 0.001), PRINTED, (0.0, 0.0, a))
        for k in range(3):                                         # arms that carry the motor
            a = 2 * math.pi * k / 3 + 0.35 * n
            p.box((ring, 0.0024, 0.0022), (x + ring / 2 * math.cos(a), y + ring / 2 * math.sin(a), plane - 0.0085), PRINTED, (0.0, 0.0, a))
        p.rod(0.0043, 0.0075, (x, y, plane - 0.0045), METAL, shine=0.4)
        p.rod(0.0036, 0.0016, (x, y, plane - 0.0001), BLACK)
        for k in range(3):                                         # blades, set at an angle
            a = 2 * math.pi * k / 3 + 0.9 * n
            p.box((g.prop_diameter_m / 2 - 0.001, 0.0052, 0.0007), (x + g.prop_diameter_m / 4 * math.cos(a), y + g.prop_diameter_m / 4 * math.sin(a), plane + 0.001), BLADE, (0.30 * spin, 0.0, a))
        p.rod(0.0022, 0.003, (x, y, plane + 0.0016), METAL, shine=0.4)
    low = plane - 0.0112
    p.box((0.046, 0.046, 0.0012), (0.0, 0.0, low), CARBON)         # plate, with the 42 mm computer on it
    p.box((0.042, 0.042, 0.0011), (0.0, 0.0, low + 0.0034), BOARD)
    for x, y, w, d, h in ((0.004, 0.002, 0.012, 0.012, 0.0014), (-0.011, 0.009, 0.007, 0.009, 0.0011), (-0.012, -0.008, 0.008, 0.006, 0.0012), (0.014, -0.012, 0.005, 0.005, 0.0010), (0.013, 0.013, 0.004, 0.006, 0.0010)):
        p.box((w, d, h), (x, y, low + 0.0039 + h / 2), BLACK)
    for x, y in ((0.0185, 0.0185), (0.0185, -0.0185), (-0.0185, 0.0185), (-0.0185, -0.0185)):
        p.rod(0.0014, 0.0045, (x, y, low + 0.002), GOLD, shine=0.4)
    p.box((0.052, 0.030, 0.0115), (-0.003, 0.0, low - 0.0068), WRAP)  # battery, held by a strap
    p.box((0.010, 0.0305, 0.0120), (-0.006, 0.0, low - 0.0068), BLACK)
    for y in (0.0022, -0.0022):
        p.rod(0.0009, 0.016, (-0.031, y, low - 0.0035), "0.6 0.05 0.05" if y > 0 else BLACK, (0.0, 1.1, 0.0))
    nose = g.outer_width_m / 2 - 0.0050                             # the cameras look out between the front guards, and do not stick out
    p.box((0.0016, 0.062, 0.0085), (nose - 0.0045, 0.0, low - 0.001), CARBON)
    for y in (frame.cameras.stereo_baseline_m / 2, -frame.cameras.stereo_baseline_m / 2):
        p.box((0.0050, 0.0085, 0.0085), (nose - 0.001, y, low - 0.001), BLACK)
        p.rod(0.0032, 0.0030, (nose + 0.0028, y, low - 0.001), METAL, (0.0, math.pi / 2, 0.0), 0.4)
        p.rod(0.0024, 0.0004, (nose + 0.0045, y, low - 0.001), LENS, (0.0, math.pi / 2, 0.0), 0.9)
    p.box((0.0040, 0.0120, 0.0060), (nose - 0.0015, 0.0, low + 0.0005), BOARD)       # depth camera
    p.rod(0.0020, 0.0008, (nose + 0.0009, 0.0028, low + 0.0005), LENS, (0.0, math.pi / 2, 0.0), 0.9)
    p.box((0.0008, 0.0030, 0.0030), (nose + 0.0009, -0.0030, low + 0.0005), GOLD)
    p.box((0.0045, 0.0085, 0.0085), (nose - 0.0015, 0.0125, low - 0.0015), METAL)    # thermal camera
    p.rod(0.0020, 0.0010, (nose + 0.0012, 0.0125, low - 0.0015), GOLD, (0.0, math.pi / 2, 0.0), 0.6)
    p.box((0.0012, 0.0050, 0.0050), (nose - 0.0005, -0.0125, low - 0.001), "0.95 0.92 0.70")  # lamp
    p.box((0.013, 0.013, 0.0016), (0.031, 0.0, low - 0.0062), BOARD)                 # flow and range sensor, looking down
    p.rod(0.0028, 0.0025, (0.033, 0.0, low - 0.0080), BLACK)
    p.rod(0.0004, 0.030, (-0.030, 0.012, low + 0.012), BLACK, (0.0, -0.5, 0.0))      # antenna
    return p


def _camera(eye: np.ndarray, at: np.ndarray, size: tuple[int, int], hfov: float) -> str:
    way = at - eye
    yaw, pitch = math.atan2(way[1], way[0]), -math.atan2(way[2], math.hypot(way[0], way[1]))
    return f"""
    <model name="onlooker"><static>true</static><pose>{eye[0]:.4f} {eye[1]:.4f} {eye[2]:.4f} 0 {pitch:.5f} {yaw:.5f}</pose><link name="eye"><sensor name="eye" type="camera">
      <always_on>1</always_on><update_rate>10</update_rate><topic>/picture</topic><camera><horizontal_fov>{hfov}</horizontal_fov>
      <image><width>{size[0]}</width><height>{size[1]}</height><format>R8G8B8</format><anti_aliasing>8</anti_aliasing></image><clip><near>0.01</near><far>120</far></clip></camera></sensor></link></model>"""


SUN = """
    <light name="sun" type="directional"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>0.75 0.73 0.68 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.45 0.35 -0.85</direction></light>"""


def render(scene: Scene, extra: str, more_meshes: dict[str, str], mode: str) -> np.ndarray:
    """One picture of this scene with something added to it, as rows of RGB."""
    home = Path(tempfile.mkdtemp(prefix="picture_"))
    folder = home / "worlds" / "scene"
    (folder / "meshes").mkdir(parents=True)
    write_textures(folder.parent / "textures")
    for look, mesh in meshes(scene).items():
        (folder / "meshes" / f"{look}.obj").write_text(mesh.text(), encoding="utf-8")
    for name, text in more_meshes.items():
        (folder / "meshes" / f"{name}.obj").write_text(text, encoding="utf-8")
    (folder / "meshes" / "surface.mtl").write_text(MATERIAL_FILE, encoding="utf-8")
    text = world_sdf(scene, "scene").replace("<shadows>false</shadows>", "<shadows>true</shadows>").replace("</world>", f"{SUN}{extra}\n  </world>")
    (folder / "world.sdf").write_text(text, encoding="utf-8")
    env = {**os.environ, **MODE_ENV[mode], "HOME": str(home), "GZ_PARTITION": "pictures", "GZ_SIM_RESOURCE_PATH": f"{folder}:{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}"}
    with (home / "gazebo.log").open("wb") as log:
        server = subprocess.Popen(["gz", "sim", "-s", "--headless-rendering", "-r", "-v", "2", str(folder / "world.sdf")], env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            time.sleep(8)  # until every texture is there
            width, height, data = grab_image("/picture", env)
        finally:
            server.terminate()
            server.wait(20)
    shutil.rmtree(home, ignore_errors=True)
    return np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3)


def save(image: np.ndarray, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    write_rgb(path, image.shape[1], image.shape[0], image.tobytes())


def drone(spec: Path, out: Path, mode: str) -> None:
    """The design on a bench, from the front and from below."""
    frame = load(spec)
    bench = Scene(0, 4.0, 4.0, 1, 2.6, (0.0, 0.0, 0.0), 0.0, 0.42, 0.0)
    for name, eye, lift, pitch in (("front", (0.185, 0.115, 0.125), 0.0, 0.0), ("below", (0.22, -0.15, 0.115), 0.075, -1.15)):
        body = f'\n    <model name="drone"><static>true</static><pose>0 0 {1.0 + frame.geometry.body_height_m / 2 + lift:.4f} 0 {pitch} 0</pose><link name="all">{"".join(design(frame).text)}</link></model>'
        table = Parts()
        table.box((0.60, 0.60, 0.02), (0.0, 0.0, 0.99), "0.42 0.40 0.36")
        for i in range(10):                                        # a ruler, 10 cm long
            table.box((0.004, 0.010, 0.0008), (0.066, -0.045 + 0.010 * i, 1.0004), BLACK if i % 2 else "0.9 0.9 0.9")
        extra = body + f'\n    <model name="bench"><static>true</static><link name="top">{"".join(table.text)}</link></model>' + _camera(np.array([eye[0], eye[1], 1.0 + eye[2]]), np.array([0.0, 0.0, 1.0 + 0.012 + lift]), (1400, 900), 0.62)
        save(render(bench, extra, {}, mode), out / f"drone-{name}.png")


def _roof_off(scene: Scene) -> list[Solid]:
    """Without the topmost slab, the lintels right below it, and what hangs from it. So one can look into the upper storey."""
    ceiling = scene.levels * scene.level_height
    return [s for s in scene.solids if not (s.kind in ("slab", "wire", "rebar") and s.centre[2] > ceiling - 0.6)]


def flight(run: Path, worlds: Path, out: Path, mode: str, turn_deg: float, far: float, storey: int | None) -> None:
    """The true path of a flight, from blue at takeoff to red at the end, the drone where it was half way, and the operator where they stood at the end."""
    config = json.loads((run / "config.json").read_text(encoding="utf-8"))
    scene = load_scene(worlds / f"seed_{config['world']:04d}" / "meta.json")
    scene = replace(scene, solids=_roof_off(scene), ambient=0.38, dust=0.0, smoke=[])
    if storey is not None:
        scene = replace(scene, solids=[s for s in scene.solids if s.centre[2] - s.size[2] / 2 < (storey + 1) * scene.level_height - 0.35])
    path = _track(run / "truth.csv")
    points, last = [path[0]], path[0]
    for place in path:
        if np.linalg.norm(place - last) >= 0.12:
            points.append(place)
            last = place
    trail = Parts()
    for i, place in enumerate(points):
        k = i / max(1, len(points) - 1)
        trail.ball(0.032, tuple(place), f"{0.08 + 0.9 * k:.3f} {0.30 * (1 - k) + 0.12 * k:.3f} {0.95 * (1 - k) + 0.05:.3f}")
    extra = f'\n    <model name="trail"><static>true</static><link name="all">{"".join(trail.text)}</link></model>'
    more = {}
    if (run / "operator.csv").exists():
        rows = list(csv.reader((run / "operator.csv").open(encoding="utf-8")))[1:-1]
        x, y, z, qw, _, _, qz = (float(v) for v in rows[-1][1:8])
        extra += model_sdf(((x, y, z), 2 * math.atan2(qz, qw))).replace("<pose>", "<static>true</static><pose>", 1)
        more = {MESH: black_mesh(BodyConfig()).text(), VEST: vest_mesh(BodyConfig()).text()}
    middle = np.array([scene.width / 2, scene.depth / 2 - 0.6, 0.6 + (scene.levels - 1) * scene.level_height / 2])
    span, turn = max(scene.width, scene.depth + 2) * far, math.radians(turn_deg)
    eye = middle + np.array([math.sin(turn) * 0.95 * span, -math.cos(turn) * 0.95 * span, 1.05 * span])
    save(render(scene, extra + _camera(eye, middle, (1500, 1000), 0.95), more, mode), out)


def _track(truth: Path) -> np.ndarray:
    with truth.open(encoding="utf-8") as lines:
        return np.array([[float(row[k]) for k in ("x", "y", "z")] for row in csv.DictReader(lines) if None not in row.values()])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=["drone", "flight"])
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--worlds", type=Path, default=Path("sim/worlds"))
    parser.add_argument("--mode", default="gpu-egl", choices=list(MODE_ENV))
    parser.add_argument("--turn", type=float, default=30.0, help="degrees around the building, 0 looks from the street")
    parser.add_argument("--far", type=float, default=1.0)
    parser.add_argument("--storey", type=int, help="cut the building off above this one")
    args = parser.parse_args()
    if args.what == "drone":
        drone(args.source, args.out, args.mode)
    else:
        flight(args.source, args.worlds, args.out, args.mode, args.turn, args.far, args.storey)


if __name__ == "__main__":
    main()
