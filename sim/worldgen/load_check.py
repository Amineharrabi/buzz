"""Load generated worlds in Gazebo, look around inside with a camera, and fail on any error it reports.

Runs inside the simulator container. Meshes and textures are only loaded when something renders,
so a check without a camera would miss broken ones.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.bench.render_bench import MODE_ENV
from sim.bench.snapshot import grab_image, renderer_from_log
from sim.sensors.raycast import SceneRays, camera_rays
from sim.worldgen.metadata import load_scene
from sim.worldgen.png import write_rgb
from sim.worldgen.scene import Scene

ANSI = re.compile(r"\x1b\[[0-9;]*m")
PROBLEM = re.compile(r"\[(Err|error|Wrn|warning)\]|^(Error|Warning)", re.IGNORECASE)
# Messages the simulator image prints for every world, including PX4's own.
HARMLESS = ("libOpticalFlowSystem", "libGstCameraSystem")


WIDTH, HEIGHT, HFOV, FAR, STEP = 480, 300, 1.6, 20.0, 5
MIN_AGREEMENT = 0.99  # pixels on edges may fall on either side


@dataclass(frozen=True)
class View:
    position: tuple[float, float, float]
    yaw: float


def pick_view(scene: Scene) -> View:
    """Stand in a room and face a mirror (even seeds) or glass (odd seeds), if there is one."""
    panes = [s for s in scene.solids if s.material in ("glass", "mirror")]
    panes.sort(key=lambda s: s.material != ("glass" if scene.seed % 2 else "mirror"))
    for pane in panes:
        for room in scene.rooms:
            grown = room.rect.shrink(-0.1)
            if room.level == pane.level and grown.x0 <= pane.centre[0] <= grown.x1 and grown.y0 <= pane.centre[1] <= grown.y1:
                x, y = room.rect.centre
                yaw = math.atan2(pane.centre[1] - y, pane.centre[0] - x)
                return View((x, y, pane.level * scene.level_height + 1.3), yaw)
    room = max(scene.rooms, key=lambda r: r.rect.width * r.rect.depth)
    return View((*room.rect.centre, room.level * scene.level_height + 1.3), 0.5)


def _camera(name: str, kind: str) -> str:
    return f"""<sensor name="{name}" type="{kind}"><always_on>1</always_on><update_rate>10</update_rate><topic>/check/{name}</topic>
      <camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{WIDTH}</width><height>{HEIGHT}</height>
      <format>{'R8G8B8' if kind == 'camera' else 'R_FLOAT32'}</format></image><clip><near>0.03</near><far>{FAR}</far></clip>
      <visibility_mask>{0x3FFFFFFF}</visibility_mask></camera></sensor>"""


def rig(view: View) -> str:
    pose = " ".join(f"{v:.3f}" for v in (*view.position, 0.0, 0.0, view.yaw))
    return (f'<model name="check_rig"><static>true</static><pose>{pose}</pose><link name="link">'
            f'{_camera("colour", "camera")}{_camera("depth", "depth_camera")}</link></model>')


def depth_agreement(scene: Scene, view: View, depth: np.ndarray) -> float:
    """Share of depth pixels within 3 cm of what the metadata predicts. Proves both describe the same building."""
    rays = camera_rays(WIDTH, HEIGHT, HFOV, STEP)
    c, s = math.cos(view.yaw), math.sin(view.yaw)
    turned = rays @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    expected = SceneRays(scene).cast(np.array(view.position), turned, 1.5 * FAR, skip=("glass",)).distance * rays[:, 0]
    seen = depth[STEP // 2::STEP, STEP // 2::STEP].ravel()
    far = (expected >= FAR) & ~np.isfinite(seen)
    with np.errstate(invalid="ignore"):
        return float((far | (np.abs(expected - seen) < 0.03)).mean())


def check(folder: Path, mode: str, save: Path | None) -> dict[str, object]:
    """Load one world. Returns what was seen, with a list of problems that is empty on success."""
    started = time.time()
    scene = load_scene(folder / "meta.json")
    view = pick_view(scene)
    home = Path(tempfile.mkdtemp(prefix="load_"))
    text = (folder / "world.sdf").read_text(encoding="utf-8").replace("</world>", rig(view) + "</world>")
    text = text.replace("meshes/", f"{folder}/meshes/").replace("../textures/", f"{folder.parent}/textures/")
    (home / "world.sdf").write_text(text, encoding="utf-8")
    env = {**os.environ, **MODE_ENV[mode], "HOME": str(home), "GZ_PARTITION": folder.name}
    log_path = home / "server.log"
    with log_path.open("wb") as log:
        server = subprocess.Popen(["gz", "sim", "-s", "--headless-rendering", "-r", "-v", "2", str(home / "world.sdf")],
                                  env=env, stdout=log, stderr=subprocess.STDOUT)
    problems: list[str] = []
    result: dict[str, object] = {"world": folder.name}
    try:
        width, height, rgb = _grab("/check/colour", env, server)
        _, _, depth = _grab("/check/depth", env, server)
        agreement = depth_agreement(scene, view, np.frombuffer(depth, dtype=np.float32).reshape(HEIGHT, WIDTH))
        picture = np.frombuffer(rgb, dtype=np.uint8).reshape(-1, 3)
        result |= {"brightness": round(float(picture.mean()), 1), "depth_agreement": round(agreement, 4)}
        if save is not None:
            write_rgb(save / f"{folder.name}.png", width, height, rgb)
        if agreement < MIN_AGREEMENT:
            problems.append(f"only {100 * agreement:.0f}% of the depth picture matches meta.json")
        if len(np.unique(picture)) < 3:
            problems.append("the picture is blank")
    except (RuntimeError, subprocess.SubprocessError) as error:
        problems.append(f"no pictures: {error}")
    finally:
        server.terminate()
        try:
            server.wait(10)
        except subprocess.TimeoutExpired:
            server.kill()
    lines = [ANSI.sub("", line) for line in log_path.read_text(errors="replace").splitlines()]
    problems += sorted({line.strip() for line in lines if PROBLEM.search(line) and not any(h in line for h in HARMLESS)})
    return result | {"renderer": renderer_from_log(home), "seconds": round(time.time() - started, 1), "problems": problems}


def _grab(topic: str, env: dict[str, str], server: subprocess.Popen[bytes]) -> tuple[int, int, bytes]:
    deadline = time.time() + 60
    while time.time() < deadline:
        if server.poll() is not None:
            raise RuntimeError(f"Gazebo stopped with code {server.returncode}")
        try:
            return grab_image(topic, env)
        except (subprocess.SubprocessError, json.JSONDecodeError):
            time.sleep(0.2)
    raise RuntimeError(f"nothing arrived on {topic}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("worlds", type=Path)
    parser.add_argument("--first", type=int, default=0, help="first seed")
    parser.add_argument("--count", type=int, default=24)
    parser.add_argument("--mode", choices=["cpu", "gpu-egl"], default="gpu-egl")
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--save", type=Path)
    args = parser.parse_args()
    folders = [args.worlds / f"seed_{seed:04d}" for seed in range(args.first, args.first + args.count)]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(lambda f: check(f, args.mode, args.save), folders))
    for r in results:
        print(json.dumps(r))
    bad = sum(bool(r["problems"]) for r in results)
    print(f"{len(results) - bad} of {len(results)} worlds loaded cleanly")
    return 1 if bad or not results else 0


if __name__ == "__main__":
    sys.exit(main())
