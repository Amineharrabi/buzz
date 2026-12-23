"""Measure Gazebo speed with the drone's cameras on. Runs inside the simulator container.

Modes: cpu (llvmpipe through EGL), gpu-egl (Mesa d3d12 through EGL), gpu-glx (Mesa d3d12
through a virtual X server). The renderer Gazebo really used is read back from its log,
because Mesa falls back to the CPU without an error.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from sim.bench.render_world import STEREO_HZ, TOF_HZ
from sim.bench.snapshot import check_images, renderer_from_log

WORLD = "empty_room"
IMAGE_TOPICS = ("/rig/left", "/rig/right", "/rig/tof")
# All cameras of the rig announce their frames on one shared topic.
FRAMES_PER_SIM_S = 2 * STEREO_HZ + TOF_HZ
MODE_ENV: dict[str, dict[str, str]] = {
    "cpu": {"LIBGL_ALWAYS_SOFTWARE": "1", "GALLIUM_DRIVER": "llvmpipe"},
    "gpu-egl": {"GALLIUM_DRIVER": "d3d12", "MESA_LOADER_DRIVER_OVERRIDE": "d3d12", "MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA"},
    "gpu-glx": {"GALLIUM_DRIVER": "d3d12", "MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA", "DISPLAY": ":77"},
}


def _seconds(stamp: dict[str, object]) -> float:
    return int(str(stamp.get("sec", 0))) + int(str(stamp.get("nsec", 0))) * 1e-9


def world_times(env: dict[str, str]) -> tuple[float, float]:
    """Return (simulated, wall-clock) seconds from Gazebo's statistics topic."""
    out = subprocess.run(
        ["gz", "topic", "-e", "-t", f"/world/{WORLD}/stats", "-n", "1", "--json-output"],
        env=env, capture_output=True, text=True, timeout=30, check=True,
    ).stdout
    stats = json.loads(out)
    return _seconds(stats["simTime"]), _seconds(stats["realTime"])


def subscribe(topic: str, env: dict[str, str], sink: Path) -> subprocess.Popen[bytes]:
    """Append every message on a topic to a file, one JSON object per line."""
    return subprocess.Popen(["gz", "topic", "-e", "-t", topic, "--json-output"], env=env, stdout=sink.open("wb"))


def frame_times(sink: Path) -> list[float]:
    """Simulated time of every frame received so far, skipping a half-written last line."""
    times = []
    for line in sink.read_text(errors="replace").splitlines():
        try:
            times.append(_seconds(json.loads(line)["header"]["stamp"]))
        except (json.JSONDecodeError, KeyError):
            continue
    return times


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", type=Path)
    parser.add_argument("--mode", choices=sorted(MODE_ENV), required=True)
    parser.add_argument("--seconds", type=float, default=15.0)
    parser.add_argument("--save", type=Path, help="folder for one picture from each camera type")
    args = parser.parse_args()

    home = Path(tempfile.mkdtemp(prefix="bench_"))
    env = {**os.environ, **MODE_ENV[args.mode], "HOME": str(home), "GZ_PARTITION": f"bench-{args.mode}"}
    children: list[subprocess.Popen[bytes]] = []
    if args.mode == "gpu-glx":
        children.append(subprocess.Popen(["Xvfb", ":77", "-screen", "0", "640x480x24"], stderr=subprocess.DEVNULL))
        time.sleep(1)
    command = ["gz", "sim", "-s", "-r", "-v", "3", str(args.world)]
    if args.mode != "gpu-glx":
        command.insert(3, "--headless-rendering")
    log = open(home / "server.log", "wb")
    server = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
    children.append(server)
    try:
        deadline = time.time() + 60
        while True:
            if server.poll() is not None:
                raise RuntimeError(f"Gazebo exited with code {server.returncode}")
            try:
                if world_times(env)[0] > 0.5:
                    break
            except (subprocess.SubprocessError, json.JSONDecodeError, KeyError):
                pass
            if time.time() > deadline:
                raise RuntimeError("Gazebo did not start stepping within 60 s")
        # Gazebo does not render a camera nobody listens to, so subscribe to every image.
        for topic in IMAGE_TOPICS:
            children.append(subscribe(topic, env, Path(os.devnull)))
        frame_log = home / "camera_info.jsonl"
        children.append(subscribe("/rig/camera_info", env, frame_log))
        time.sleep(3)
        sim0, real0 = world_times(env)
        time.sleep(args.seconds)
        sim1, real1 = world_times(env)
        frames = [t for t in frame_times(frame_log) if sim0 <= t <= sim1]
        result = {
            "mode": args.mode,
            "renderer": renderer_from_log(home),
            "real_time_factor": round((sim1 - sim0) / (real1 - real0), 3),
            "stereo_pairs_per_wall_s": round(len(frames) / FRAMES_PER_SIM_S * STEREO_HZ / (real1 - real0), 1),
            "frames_delivered": round(len(frames) / ((sim1 - sim0) * FRAMES_PER_SIM_S), 3),
            "window_s": round(real1 - real0, 1),
            **check_images("/rig/left", "/rig/tof", env, args.save),
        }
        print(json.dumps(result))
        return 0
    except RuntimeError as error:
        tail = (home / "server.log").read_text(errors="replace")[-1500:]
        print(json.dumps({"mode": args.mode, "error": str(error), "renderer": renderer_from_log(home), "log_tail": tail}))
        return 1
    finally:
        for child in reversed(children):
            child.terminate()
        for child in children:
            try:
                child.wait(5)
            except subprocess.TimeoutExpired:
                child.kill()


if __name__ == "__main__":
    sys.exit(main())
