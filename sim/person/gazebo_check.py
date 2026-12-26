"""Does the operator in Gazebo follow the walk, does something of the drone's size and weight stay in the dock, and can the markers be seen?

Runs inside the simulator container, without PX4:
python3 -m sim.person.gazebo_check /buzz/sim/worlds/seed_0004 --script follow --save /run_out
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

from sim.bench.render_bench import MODE_ENV
from sim.bench.snapshot import grab_image
from sim.person.body import BodyConfig
from sim.person.gazebo import DROP_M, TOPIC, add_operator
from sim.person.walk import SCRIPTS, Walk
from sim.worldgen.png import write_rgb
from sim.worldgen.scene import Vec3

GUEST = "/truth/guest"      # a box in place of the drone
GUEST_KG = 0.075
SETTLED_S = 3.0             # by then the box has slid into the seat
STEP_S = 0.004              # the physics step of the generated worlds
MAY_MISS_M, MAY_SLIP_M = 0.002, 0.005
SEES_AHEAD_M, WIDTH, HEIGHT, HFOV = 0.6, 640, 400, 1.5  # a camera like the drone's left one, in front of the dock at the start


def extras(place: tuple[Vec3, float], body: BodyConfig = BodyConfig()) -> str:
    """The box in the dock, and a camera that looks at the markers."""
    (x, y, z), yaw = place
    w, h = body.drone_width_m, body.drone_height_m
    side, up = GUEST_KG * (w**2 + h**2) / 12, GUEST_KG * w**2 / 6
    shape = f"<geometry><box><size>{w} {w} {h}</size></box></geometry>"
    eye = (x + SEES_AHEAD_M * math.cos(yaw), y + SEES_AHEAD_M * math.sin(yaw), z + 0.05)
    return f"""
    <model name="guest"><pose>{x:.5f} {y:.5f} {z + DROP_M:.5f} 0 0 {yaw:.5f}</pose>
      <link name="body"><inertial><mass>{GUEST_KG}</mass><inertia><ixx>{side:.4e}</ixx><iyy>{side:.4e}</iyy><izz>{up:.4e}</izz></inertia></inertial>
        <collision name="hull">{shape}</collision><visual name="box">{shape}</visual></link>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher"><dimensions>3</dimensions>
        <odom_topic>{GUEST}</odom_topic><odom_covariance_topic>{GUEST}_with_covariance</odom_covariance_topic></plugin></model>
    <model name="onlooker"><static>true</static><pose>{eye[0]:.5f} {eye[1]:.5f} {eye[2]:.5f} 0 0 {yaw + math.pi:.5f}</pose><link name="eye">
      <sensor name="eye" type="camera"><always_on>1</always_on><update_rate>10</update_rate><topic>/check/markers</topic>
        <camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{WIDTH}</width><height>{HEIGHT}</height><format>L8</format></image>
          <clip><near>0.03</near><far>30</far></clip></camera></sensor></link></model>"""


def read(path: Path) -> np.ndarray:
    """Rows of time, x, y, z, qw, qx, qy, qz, as the truth recorder writes them. A row cut off at the end is left out."""
    with path.open(encoding="utf-8") as file:
        rows = [[float(v) for v in row] for row in list(csv.reader(file))[1:] if len(row) == 8 and all(row)]
    return np.array(rows).reshape(-1, 8)


def judge(walk: Walk, operator: np.ndarray, guest: np.ndarray) -> dict[str, float | bool]:
    """Compare what Gazebo did with what the walk says, and the box with the dock."""
    if len(operator) < 100 or len(guest) < 100:
        return {"operator_rows": len(operator), "guest_rows": len(guest), "passed": False}
    wanted = [walk.place(t) for t in operator[:, 0]]
    missed = np.linalg.norm(operator[:, 1:4] - [p for p, _ in wanted], axis=1)
    yaw = 2 * np.arctan2(operator[:, 7], operator[:, 4])
    turned = np.abs([math.remainder(a - b, 2 * math.pi) for a, (_, b) in zip(yaw, wanted, strict=True)])
    inside = []
    for row in guest[guest[:, 0] > SETTLED_S]:
        (x, y, z), heading = walk.place(row[0])
        dx, dy, cos, sin = row[1] - x, row[2] - y, math.cos(heading), math.sin(heading)
        inside.append((cos * dx + sin * dy, -sin * dx + cos * dy, row[3] - z, 1 - 2 * (row[5] ** 2 + row[6] ** 2)))
    seat = np.array(inside)
    slip = float(np.linalg.norm(seat[:, :3] - np.median(seat[:, :3], axis=0), axis=1).max())
    out = {
        "seconds": float(operator[-1, 0]), "operator_rows": len(operator), "walked_m": float(np.linalg.norm(np.diff(operator[:, 1:3], axis=0), axis=1).sum()),
        "operator_off_mm": 1e3 * float(missed.max()), "operator_turned_off_deg": math.degrees(float(turned.max())),
        "guest_slip_mm": 1e3 * slip, "guest_from_seat_mm": 1e3 * float(np.linalg.norm(seat[-1, :3])),
        "guest_tilt_deg": math.degrees(math.acos(min(1.0, float(seat[:, 3].min())))),
    }
    passed = missed.max() < MAY_MISS_M and slip < MAY_SLIP_M and np.abs(seat[:, 2]).max() < 0.01
    return {k: round(v, 3) for k, v in out.items()} | {"passed": bool(passed)}


def run(folder: Path, script: str, start_s: float, seconds: float, mode: str, save: Path) -> dict[str, object]:
    home = Path(tempfile.mkdtemp(prefix="person_"))
    copy = home / "worlds" / folder.name
    shutil.copytree(folder, copy)
    shutil.copytree(folder.parent / "textures", copy.parent / "textures")
    world = copy / "world.sdf"
    # The walk is needed first, because the box and the camera are placed in the dock.
    walk = add_operator(world, script, start_s=start_s)
    world.write_text(world.read_text(encoding="utf-8").replace("</world>", extras(walk.place(0.0)) + "\n  </world>"), encoding="utf-8")
    env = {**os.environ, **MODE_ENV[mode], "HOME": str(home), "GZ_PARTITION": "person-check",
           "GZ_SIM_RESOURCE_PATH": f"{copy}:{os.environ.get('GZ_SIM_RESOURCE_PATH', '')}"}
    began = time.time()
    recorders = [subprocess.Popen([sys.executable, "-m", "sim.truth.recorder", topic, str(save / name)], env=env)
                 for topic, name in ((TOPIC, "operator.csv"), (GUEST, "guest.csv"))]
    result: dict[str, object] = {"world": folder.name, "script": script}
    with (save / "gazebo.log").open("wb") as log:
        server = subprocess.Popen(["gz", "sim", "-s", "--headless-rendering", "-r", "-v", "3", "--iterations", str(round(seconds / STEP_S)), str(world)],
                                  env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            width, height, grey = _picture(env, server)
            write_rgb(save / "markers.png", width, height, bytes(v for g in grey for v in (g, g, g)))
            server.wait(10 * seconds + 60)
        except (RuntimeError, subprocess.TimeoutExpired) as error:
            result["problem"] = str(error)
        finally:
            for child in (server, *recorders):
                child.terminate()
            for child in (server, *recorders):
                child.wait(10)
    result["wall_seconds"] = round(time.time() - began, 1)
    return result | judge(walk, read(save / "operator.csv"), read(save / "guest.csv"))


def _picture(env: dict[str, str], server: subprocess.Popen[bytes]) -> tuple[int, int, bytes]:
    deadline = time.time() + 60
    while time.time() < deadline and server.poll() is None:
        try:
            return grab_image("/check/markers", env)
        except (subprocess.SubprocessError, json.JSONDecodeError):
            time.sleep(0.2)
    raise RuntimeError("no picture of the markers. The reason is in gazebo.log")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("world", type=Path)
    parser.add_argument("--script", choices=SCRIPTS, default="follow")
    parser.add_argument("--start", type=float, default=8.0)
    parser.add_argument("--seconds", type=float, default=60.0, help="simulation time")
    parser.add_argument("--mode", choices=["cpu", "gpu-egl"], default="gpu-egl")
    parser.add_argument("--save", type=Path, required=True)
    args = parser.parse_args()
    args.save.mkdir(parents=True, exist_ok=True)
    result = run(args.world, args.script, args.start, args.seconds, args.mode, args.save)
    (args.save / "person.json").write_text(json.dumps(result), encoding="utf-8")
    print(json.dumps(result))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
