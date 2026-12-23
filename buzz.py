#!/usr/bin/env python3
"""Buzz command line. Needs only Python 3.11+ and Docker.

  python buzz.py build            build the containers
  python buzz.py sim              start the simulator with the drone in an empty room
  python buzz.py sim --fly        same, and fly the hover mission
  python buzz.py worlds           generate 24 damaged buildings
  python buzz.py worlds --check   same, twice, compare them, and load each one in Gazebo
  python buzz.py sim --world 7    fly in one of those buildings
  python buzz.py test unit        C++ and Python unit tests, in parallel
  python buzz.py test sim         simulated flight tests
  python buzz.py bench            camera rendering speed, CPU and GPU
  python buzz.py ci               what the pre-commit hook runs
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from datetime import datetime
from functools import cache
from pathlib import Path

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / "eval" / "runs"
WORLDS = ROOT / "sim" / "worlds"
GPU_ARGS = ["--gpus", "all", "--device", "/dev/dxg", "-v", "/usr/lib/wsl:/usr/lib/wsl:ro", "-e", "LD_LIBRARY_PATH=/usr/lib/wsl/lib"]


def clean_path(path: str) -> str:
    """Drop stray quotes. One unbalanced quote hides every later entry from Docker's helper programs."""
    return path.replace('"', "") if os.name == "nt" else path


def child_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    """Environment for child processes, with a usable PATH."""
    return {**os.environ, "PATH": clean_path(os.environ.get("PATH", "")), **(extra or {})}


def run(args: list[str], env: dict[str, str] | None = None, timeout: float | None = None) -> subprocess.CompletedProcess[str]:
    """Run a command from the repository root and capture its output."""
    return subprocess.run(args, cwd=ROOT, env=child_env(env), text=True, encoding="utf-8",
                          errors="replace", capture_output=True, timeout=timeout)


def compose(project: str, *args: str, gpu: bool = False) -> list[str]:
    files = ["-f", "compose.yaml", *(["-f", "compose.gpu.yaml"] if gpu else [])]
    return ["docker", "compose", *files, "-p", project, *args]


@cache
def has_gpu() -> bool:
    """True if containers can reach an NVIDIA card through WSL. BUZZ_GPU=0 forces CPU rendering."""
    if os.environ.get("BUZZ_GPU") == "0" or shutil.which("nvidia-smi") is None:
        return False
    return run(["docker", "run", "--rm", "--network", "none", *GPU_ARGS, "--entrypoint", "test", "buzz/sim", "-e", "/dev/dxg"]).returncode == 0


def build(quiet: bool = False) -> int:
    """Build both images at the same time. Unchanged layers come from the cache."""
    if not quiet:
        return subprocess.run(["docker", "compose", "build"], cwd=ROOT, env=child_env()).returncode
    started = time.time()
    return 0 if _report("build", run(["docker", "compose", "build"]), started) else 1


def _report(name: str, result: subprocess.CompletedProcess[str], started: float) -> bool:
    ok = result.returncode == 0
    lines = (result.stdout + result.stderr).strip().splitlines()
    print(f"{'PASS' if ok else 'FAIL'}  {name}  ({time.time() - started:.1f} s)  {lines[-1].strip() if ok and lines else ''}")
    if not ok:
        print("\n".join(lines[-60:]))
    return ok


def test_unit() -> int:
    """Run the independent unit suites side by side."""
    suites = {
        "python": ["docker", "run", "--rm", "-v", f"{ROOT}:/buzz:ro", "buzz/sim", "test"],
        "c++": ["docker", "run", "--rm", "buzz/onboard", "test"],
    }
    started = time.time()
    with ThreadPoolExecutor() as pool:
        jobs = {name: pool.submit(run, args) for name, args in suites.items()}
        results = [_report(name, job.result(), started) for name, job in jobs.items()]
    return 0 if all(results) else 1


@dataclass(frozen=True)
class Flight:
    """Settings of one hover flight. Saved with the results, so any run can be repeated."""

    name: str = "hover"
    airframe: str = "buzz_100"
    cameras: bool = False
    step_s: float = 0.004
    hold_s: float = 30.0
    bumps: int = 0
    world: int | None = None  # seed of a generated building, None for the empty room


def _generate(out_dir: Path, first: int, count: int) -> subprocess.CompletedProcess[str]:
    out_dir.mkdir(parents=True, exist_ok=True)
    return run(["docker", "run", "--rm", "--network", "none", "-v", f"{ROOT}:/buzz:ro", "-v", f"{out_dir}:/worlds", "buzz/sim",
                "worlds", "/worlds", "--first", str(first), "--count", str(count)], timeout=600)


def world_name(seed: int | None) -> str:
    """Folder of a generated building, made on first use. Empty for the test room."""
    if seed is None:
        return ""
    name = f"seed_{seed:04d}"
    if not (WORLDS / name / "world.sdf").exists():
        result = _generate(WORLDS, seed, 1)
        if result.returncode != 0:
            raise RuntimeError(result.stderr[-800:])
    return name


def worlds(first: int, count: int, check: bool) -> int:
    """Generate buildings. With check, prove they are repeatable and that Gazebo loads them."""
    started = time.time()
    if not check:
        result = _generate(WORLDS, first, count)
        print(result.stdout if result.returncode == 0 else result.stderr[-1500:])
        return result.returncode
    twin = ROOT / "build" / "worlds-twin"
    with ThreadPoolExecutor() as pool:
        made, again = pool.map(lambda folder: _generate(folder, first, count), (WORLDS, twin))
    if made.returncode or again.returncode:
        print(made.stderr[-1500:] or again.stderr[-1500:])
        return 1
    print(made.stdout, end="")
    same = (WORLDS / "index.json").read_bytes() == (twin / "index.json").read_bytes()
    print(f"{'PASS' if same else 'FAIL'}  the same seeds give the same files ({time.time() - started:.0f} s)")
    folder = RUNS / f"{datetime.now():%Y%m%d-%H%M%S}-worlds"
    folder.mkdir(parents=True)
    gpu = has_gpu()
    loaded = run(["docker", "run", "--rm", *(GPU_ARGS if gpu else []), "-v", f"{ROOT}:/buzz:ro", "-v", f"{WORLDS}:/worlds:ro", "-v", f"{folder}:/run_out",
                  "buzz/sim", "check-worlds", "/worlds", "--first", str(first), "--count", str(count), "--mode", "gpu-egl" if gpu else "cpu", "--save", "/run_out"], timeout=900)
    (folder / "result.log").write_text(loaded.stdout + loaded.stderr, encoding="utf-8")
    lines = loaded.stdout.strip().splitlines()
    print("\n".join(line for line in lines[:-1] if '"problems": []' not in line) or "      no world reported a problem")
    print(f"{'PASS' if loaded.returncode == 0 else 'FAIL'}  {lines[-1] if lines else loaded.stderr[-800:]} ({time.time() - started:.0f} s)")
    print(f"      camera views in {folder.relative_to(ROOT).as_posix()}")
    return 0 if same and loaded.returncode == 0 else 1


def _wait_for_hold(folder: Path, flight: subprocess.Popen[str], limit_s: float) -> bool:
    """Wait until the onboard log says the drone is holding. False if the flight ended first."""
    deadline = time.time() + limit_s
    events = folder / "events.jsonl"
    while time.time() < deadline and flight.poll() is None:
        if events.exists() and '"holding"' in events.read_text(encoding="utf-8"):
            return True
        time.sleep(0.3)
    return False


def _shove(flight: Flight, project: str, env: dict[str, str]) -> None:
    """Shove the drone several times, leaving room to recover in between."""
    model = flight.airframe if flight.cameras else f"{flight.airframe}_blind"
    for _ in range(flight.bumps):
        time.sleep(1.0)
        result = run(compose(project, "exec", "-T", "sim", "python3", "-m", "sim.truth.bump",
                             "--spec", f"/buzz/config/airframes/{flight.airframe}.toml", "--model", f"{model}_0",
                             "--step", str(flight.step_s), "--log", "/run_out/bumps.jsonl"), env, timeout=60)
        if result.returncode != 0:
            print(f"bump failed: {result.stderr[-400:]}")
        time.sleep(4.5)


def fly(flight: Flight) -> tuple[Path, bool]:
    """Fly one hover in its own pair of containers and judge it from simulator truth."""
    from eval.hover_report import load_bumps, load_run

    folder = RUNS / f"{datetime.now():%Y%m%d-%H%M%S}-{flight.name}"
    folder.mkdir(parents=True)
    project = f"buzz-{folder.name}"
    env = {"BUZZ_CAMERAS": "1" if flight.cameras else "0", "BUZZ_STEP_S": str(flight.step_s), "BUZZ_RECORD": "1",
           "BUZZ_AIRFRAME": flight.airframe, "BUZZ_WORLD": world_name(flight.world), "BUZZ_RUN_HOST_DIR": str(folder)}
    gpu = flight.cameras and has_gpu()
    (folder / "config.json").write_text(json.dumps(asdict(flight), indent=2), encoding="utf-8")
    try:
        up = run(compose(project, "up", "-d", "sim", gpu=gpu), env, timeout=120)
        if up.returncode != 0:
            raise RuntimeError(up.stderr[-1500:])
        with (folder / "onboard.log").open("w", encoding="utf-8") as log:
            onboard = subprocess.Popen(
                compose(project, "run", "--rm", "-T", "onboard", "hover", "-p", "event_log:=/run_out/events.jsonl",
                        "-p", f"hold_s:={flight.hold_s}", gpu=gpu),
                cwd=ROOT, env=child_env(env), stdout=log, stderr=subprocess.STDOUT, text=True)
            try:
                if (flight.bumps or flight.cameras) and _wait_for_hold(folder, onboard, 120):
                    if flight.cameras:
                        picture = run(compose(project, "exec", "-T", "sim", "python3", "-m", "sim.bench.snapshot", "--save", "/run_out"), env, timeout=60)
                        (folder / "snapshot.log").write_text(picture.stdout + picture.stderr, encoding="utf-8")
                    _shove(flight, project, env)
                # A slow simulator should fail loudly, not hang.
                onboard.wait(timeout=max(180.0, flight.hold_s * 5))
            except subprocess.TimeoutExpired:
                onboard.kill()
        time.sleep(1)  # let the recorder write its last lines
    finally:
        (folder / "sim.log").write_text(run(compose(project, "logs", "--no-color", "sim"), env).stdout, encoding="utf-8")
        run(compose(project, "down", "-v", "-t", "1"), env)
    result = load_run(folder, min_hold_s=min(30.0, flight.hold_s))
    passed, failures = result.passed, list(result.failures)
    summary = (f"held {result.hold_s} s, rms {result.rms_horizontal_m} m, max {result.max_horizontal_m} m sideways, "
               f"{result.max_vertical_m} m vertical")
    if flight.cameras and not (folder / "cameras.json").exists():
        failures.append("the cameras delivered no usable picture in flight")
        passed = False
    if flight.bumps:
        bump = load_bumps(folder)
        # A shoved drone is supposed to move, so only the bump limits apply to its position.
        failures = [f for f in failures if "sideways" not in f and "height" not in f] + bump.failures
        passed = not failures
        summary = (f"{bump.bumps_felt} bumps, max offset {bump.max_offset_m} m, max tilt {bump.max_tilt_deg} deg, "
                   f"slowest recovery {bump.slowest_recovery_s} s")
    print("\n".join([f"{'PASS' if passed else 'FAIL'}  {flight.name}: {summary}", *(f"      {f}" for f in failures),
                     f"      {folder.relative_to(ROOT).as_posix()}"]))
    return folder, passed


def fly_all(flights: list[Flight], at_once: int) -> int:
    """Fly several independent flights side by side."""
    with ThreadPoolExecutor(max_workers=at_once) as pool:
        return 0 if all(passed for _, passed in pool.map(fly, flights)) else 1


def test_sim() -> int:
    """A calm hover with cameras on, recovery from being shoved, and a hover in front of a generated building."""
    return fly_all([Flight("hover", cameras=True), Flight("hover-bumped", hold_s=28.0, bumps=3),
                    Flight("hover-building", cameras=True, world=0)], at_once=3)


def bench(modes: list[str], seconds: float) -> int:
    """Measure rendering speed one mode at a time, so the modes do not disturb each other."""
    failed = False
    for mode in modes:
        folder = RUNS / f"{datetime.now():%Y%m%d-%H%M%S}-bench-{mode}"
        folder.mkdir(parents=True)
        gpu = GPU_ARGS if mode != "cpu" else []
        result = run(["docker", "run", "--rm", *gpu, "-v", f"{ROOT}:/buzz:ro", "-v", f"{folder}:/run_out", "buzz/sim", "bench", mode, str(seconds)], timeout=240)
        (folder / "result.log").write_text(result.stdout + result.stderr, encoding="utf-8")
        lines = result.stdout.strip().splitlines()
        print("\n".join(lines if mode == "probe" else lines[-1:]) or f"{mode}: failed\n{result.stderr[-800:]}")
        failed |= result.returncode != 0
    return 1 if failed else 0


def sim(fly_mission: bool, cameras: bool, world: int | None) -> int:
    """Start the simulator in the foreground. Ctrl-C stops it."""
    if fly_mission:
        return 0 if fly(Flight(cameras=cameras, world=world))[1] else 1
    env = child_env({"BUZZ_CAMERAS": "1" if cameras else "0", "BUZZ_WORLD": world_name(world)})
    (RUNS / "last").mkdir(parents=True, exist_ok=True)
    gpu = cameras and has_gpu()
    try:
        return subprocess.run(compose("buzz", "up", "sim", "onboard", gpu=gpu), cwd=ROOT, env=env).returncode
    except KeyboardInterrupt:
        return 0
    finally:
        subprocess.run(compose("buzz", "down", "-t", "2", gpu=gpu), cwd=ROOT, env=env)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("build")
    sim_args = commands.add_parser("sim")
    sim_args.add_argument("--fly", action="store_true", help="fly the hover mission, then stop")
    sim_args.add_argument("--cameras", action="store_true", help="render the drone's cameras (slower)")
    sim_args.add_argument("--world", type=int, metavar="SEED", help="start in front of a generated building instead of the empty room")
    world_args = commands.add_parser("worlds")
    world_args.add_argument("--first", type=int, default=0, help="first seed")
    world_args.add_argument("--count", type=int, default=24)
    world_args.add_argument("--check", action="store_true", help="also compare two builds and load every world in Gazebo")
    test_args = commands.add_parser("test")
    test_args.add_argument("suite", choices=["unit", "sim"])
    bench_args = commands.add_parser("bench")
    bench_args.add_argument("modes", nargs="*", default=["cpu", "gpu-egl"], help="cpu, gpu-egl, gpu-glx or probe")
    bench_args.add_argument("--seconds", type=float, default=10.0)
    commands.add_parser("ci")
    args = parser.parse_args()
    if args.command == "build":
        return build()
    if args.command == "sim":
        return sim(args.fly, args.cameras, args.world)
    if args.command == "worlds":
        return worlds(args.first, args.count, args.check)
    if args.command == "test":
        return test_unit() if args.suite == "unit" else test_sim()
    if args.command == "bench":
        return bench(args.modes, args.seconds)
    return build(quiet=True) or test_unit()


if __name__ == "__main__":
    sys.exit(main())
