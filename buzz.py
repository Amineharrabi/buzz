#!/usr/bin/env python3
"""Buzz command line. Needs only Python 3.11+ and Docker.

  python buzz.py build            build the containers
  python buzz.py sim              start the simulator with the drone in an empty room
  python buzz.py sim --fly        same, and fly a short hover
  python buzz.py worlds           generate 24 damaged buildings
  python buzz.py worlds --check   same, twice, compare them, and load each one in Gazebo
  python buzz.py sim --world 7    fly in one of those buildings
  python buzz.py go --world 7     fly to a goal inside a building and back, on the drone's own vision
  python buzz.py scout --world 7  let the station explore a building, until the drone has to come home
  python buzz.py test unit        C++ and Python unit tests, in parallel
  python buzz.py test maps        map all buildings with made-up scans and drift, without the simulator
  python buzz.py test fast        168 whole missions with a simplified drone, without the simulator
  python buzz.py test sim         simulated flight tests
  python buzz.py test sim dock --repeat 20   how often the drone ends in the dock of somebody who stands
  python buzz.py phone            fly a mission by hand from the phone page
  python buzz.py bench            camera rendering speed, CPU and GPU
  python buzz.py ci               what the pre-commit hook runs
"""

from __future__ import annotations

import argparse
import json
import os
import secrets
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from datetime import datetime

from runner.flying import EVERYWHERE, TEST_GROUPS, Flight, Radio, docking_rate, fly, fly_all, standing_trials
from runner.host import GPU_ARGS, ROOT, RUNS, WORLDS, child_env, compose, generate_worlds, has_gpu, run, world_name

FAULTS = ["none", "recall", "link", "dropout", "battery", "vision", "blocked"]  # of eval/missions.py
OPERATORS = ["stand", "follow", "tour", "leave"]  # of sim/person/walk.py
IDENTITY = ROOT / "build" / "identity"  # of the station: its certificate and the phone's secret. Git leaves it out
AT_ONCE = 2  # test flights side by side at full speed. A third one makes vision late on a 16-thread PC, which looks like lost tracking


def build(quiet: bool = False) -> int:
    """Build both images at the same time. Unchanged layers come from the cache."""
    if not quiet:
        return subprocess.run(["docker", "compose", "--profile", "tools", "build"], cwd=ROOT, env=child_env()).returncode
    started = time.time()
    return 0 if _report("build", run(["docker", "compose", "--profile", "tools", "build"]), started) else 1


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
        "station": ["docker", "run", "--rm", "--network", "none", "-v", f"{ROOT}:/buzz:ro", "buzz/station", "-m", "pytest", "-q", "-p", "no:cacheprovider", "tests/station"],
        "fast tier": ["docker", "run", "--rm", "--network", "none", "-v", f"{ROOT}:/buzz:ro", "buzz/fast", "-m", "pytest", "-q", "-p", "no:cacheprovider", "tests/fast"],
    }
    started = time.time()
    with ThreadPoolExecutor() as pool:
        jobs = {name: pool.submit(run, args) for name, args in suites.items()}
        results = [_report(name, job.result(), started) for name, job in jobs.items()]
    return 0 if all(results) else 1


def worlds(first: int, count: int, check: bool) -> int:
    """Generate buildings. With check, prove they are repeatable and that Gazebo loads them."""
    started = time.time()
    if not check:
        result = generate_worlds(WORLDS, first, count)
        print(result.stdout if result.returncode == 0 else result.stderr[-1500:])
        return result.returncode
    twin = ROOT / "build" / "worlds-twin"
    with ThreadPoolExecutor() as pool:
        made, again = pool.map(lambda folder: generate_worlds(folder, first, count), (WORLDS, twin))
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


def test_maps(drift: float) -> int:
    """Fast tier: map the 24 test buildings from ray-cast scans, several at a time."""
    started, folder = time.time(), RUNS / f"{datetime.now():%Y%m%d-%H%M%S}-maps"
    for seed in range(24):
        world_name(seed)
    folder.mkdir(parents=True)
    cache = ROOT / "build" / "pictures"
    cache.mkdir(parents=True, exist_ok=True)
    jobs = max(2, (os.cpu_count() or 4) * 3 // 8)
    result = run(["docker", "run", "--rm", "--network", "none", "-e", "OPENBLAS_NUM_THREADS=1", "-v", f"{ROOT}:/buzz:ro", "-v", f"{cache}:/cache", "-v", f"{folder}:/run_out",
                  "buzz/station", "-m", "eval.map_trial", "--drift", str(drift), "--cache", "/cache", "--save", "/run_out", "--jobs", str(jobs)], timeout=1200)
    (folder / "result.jsonl").write_text(result.stdout, encoding="utf-8")
    maps = [json.loads(line) for line in result.stdout.splitlines()]
    bad = [m for m in maps if m["problems"]]
    for m in bad:
        print(f"FAIL  {m['world']}: {'; '.join(m['problems'])}")
    if len(maps) < 24:
        print(f"FAIL  only {len(maps)} of 24 maps\n{result.stderr[-1500:]}")
        return 1
    print(f"{'FAIL' if bad else 'PASS'}  {24 - len(bad)} of 24 buildings mapped, fast tier, {drift}% drift: {100 * sum(m['walls_right'] for m in maps) / 24:.1f}% of the walls "
          f"within 15 cm, at worst {100 * min(m['walls_right'] for m in maps):.1f}%; slowest update {max(m['insert_ms'] + m['refresh_ms'] for m in maps):.0f} ms ({time.time() - started:.0f} s)")
    print(f"      {folder.relative_to(ROOT).as_posix()}")
    return 1 if bad else 0


def test_fast(seeds: list[int], faults: list[str], repeat: int, radio: Radio, operators: list[str]) -> int:
    """Fast tier: whole missions with the real pilot and the real station on a simplified drone, several at a time."""
    started, folder = time.time(), RUNS / f"{datetime.now():%Y%m%d-%H%M%S}-missions"
    for seed in seeds:
        world_name(seed)
    folder.mkdir(parents=True)
    jobs = max(2, (os.cpu_count() or 4) // 2)
    result = run(["docker", "run", "--rm", "--network", "none", "-e", "OPENBLAS_NUM_THREADS=1", "-v", f"{ROOT}:/buzz:ro", "-v", f"{folder}:/run_out", "buzz/fast", "-m", "eval.missions",
                  "--seeds", *map(str, seeds), "--faults", *faults, "--repeat", str(repeat), *(["--operators", *operators] if operators else []), *radio.args(), "--jobs", str(jobs), "--save", "/run_out"], timeout=7200)
    if result.returncode != 0:
        print(f"FAIL  {result.stderr[-1500:]}")
        return 1
    verdict = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    for line in verdict["lines"]:
        print(f"      {line}")
    print(f"{'PASS' if verdict['passed'] else 'FAIL'}  {verdict['headline']} ({time.time() - started:.0f} s)\n      {folder.relative_to(ROOT).as_posix()}")
    return 0 if verdict["passed"] else 1


def test_sim(group: str, only: list[str], pace: float) -> int:
    """Hover and failure tests, ten trips to a goal in ten different buildings, and exploring with everything that can go wrong."""
    chosen = [flight for name, flights in TEST_GROUPS.items() if group in ("all", name) for flight in flights if not only or flight.name in only]
    if missing := set(only) - {flight.name for flight in chosen}:
        print(f"no such test flight: {', '.join(sorted(missing))}")
        return 2
    return fly_all([replace(flight, pace=pace) for flight in chosen], round(AT_ONCE / pace))


# For the summary: three buildings for each condition, chosen for the light and dust they have. Seeds are lit, dim, dark, lit in turn, and every third one is dusty.
EVALUATION = [
    *(Flight(f"eval-normal-{seed}", cameras=True, world=seed, scout=True) for seed in (0, 8, 12)),
    *(Flight(f"eval-dark-{seed}", cameras=True, world=seed, scout=True) for seed in (2, 6, 14)),
    *(Flight(f"eval-dust-{seed}", cameras=True, world=seed, scout=True) for seed in (4, 7, 16)),
    *(Flight(f"eval-link_loss-{seed}", cameras=True, world=seed, scout=True, link_lost_after_s=45.0, home_cause="link_lost") for seed in (0, 8, 12)),
    *(Flight(f"eval-moving_operator-{seed}", cameras=True, world=seed, scout=True, operator="follow", recall_after_s=60.0, home_cause="asked") for seed in (0, 4, 8)),
]


def evaluate(full: bool, pace: float) -> int:
    """The one-page summary: every condition with both sizes of drone in the fast tier, and with full, 15 flights of the full simulator first."""
    if full:
        fly_all([replace(flight, pace=pace) for flight in EVALUATION], round(AT_ONCE / pace))  # a flight that fails belongs into the summary as well
    started, folder = time.time(), RUNS / f"{datetime.now():%Y%m%d-%H%M%S}-conditions"
    for seed in range(24):
        world_name(seed)
    folder.mkdir(parents=True)
    in_fast = ["docker", "run", "--rm", "--network", "none", "-e", "OPENBLAS_NUM_THREADS=1", "-v", f"{ROOT}:/buzz:ro"]
    flown = run([*in_fast, "-v", f"{folder}:/run_out", "buzz/fast", "-m", "eval.conditions", "--save", "/run_out", "--jobs", str(max(2, (os.cpu_count() or 4) * 3 // 4))], timeout=7200)
    if flown.returncode != 0:
        print(f"FAIL  {flown.stderr[-1500:]}")
        return 1
    written = run([*in_fast, "-v", f"{ROOT / 'docs'}:/docs", "buzz/fast", "-m", "eval.summary", "--fast", f"eval/runs/{folder.name}", "--out", "/docs"], timeout=600)
    print(written.stderr[-1500:] if written.returncode else f"docs/results.md is up to date ({time.time() - started:.0f} s for the fast tier)")
    return written.returncode


def go(seeds: list[int], level: int, record: bool, truth: bool, at_once: int, pace: float) -> int:
    """Trips to a goal and back, one per building."""
    return fly_all([Flight(f"go-{seed:02d}" + (f"-up{level}" if level else ""), cameras=True, world=seed, go=True, radio=EVERYWHERE, level=level, record=record, truth=truth, alone=at_once == 1, pace=pace)
                    for seed in seeds], at_once)


def scout(seeds: list[int], recall_after_s: float | None, at_once: int, radio: Radio, operator: str = "", pace: float = 1.0) -> int:
    """Explore, one flight per building."""
    return fly_all([Flight(f"scout-{seed:02d}", cameras=True, world=seed, scout=True, recall_after_s=recall_after_s, alone=at_once == 1, radio=radio, operator=operator, pace=pace) for seed in seeds],
                   at_once, may_refuse=True)


def sim(fly_mission: bool, cameras: bool, world: int | None) -> int:
    """Start the simulator in the foreground. Ctrl-C stops it."""
    if fly_mission:
        return 0 if fly(Flight(cameras=cameras, world=world)).passed else 1
    env = child_env({"BUZZ_CAMERAS": "1" if cameras else "0", "BUZZ_WORLD": world_name(world)})
    (RUNS / "last").mkdir(parents=True, exist_ok=True)
    gpu = cameras and has_gpu()
    try:
        return subprocess.run(compose("buzz", "up", "sim", "onboard", *(["sensors"] if cameras else []), gpu=gpu), cwd=ROOT, env=env).returncode
    except KeyboardInterrupt:
        return 0
    finally:
        subprocess.run(compose("buzz", "down", "-t", "2", gpu=gpu), cwd=ROOT, env=env)


def phone(world: int, operator: str, address: str, full: bool, pace: float) -> int:
    """Fly a mission by hand, from the phone page. Without an address only this computer can open it."""
    at = f"{address or '127.0.0.1'}:8443"
    IDENTITY.mkdir(parents=True, exist_ok=True)
    if full or address:
        print(f"Open https://{at} once the simulator runs, or scan the QR code in {IDENTITY / 'phone.svg'}. First let the phone trust {IDENTITY / 'root.crt'}, see docs/phone.md", flush=True)
    if full:
        return fly_all([Flight(f"phone-{world:02d}", cameras=True, world=world, scout=True, operator=operator, phone_at=at, pace=pace)], 1, may_refuse=True)
    key = ["--address", address, "--identity", "/identity"] if address else ["--key", secrets.token_urlsafe(8)]
    command = ["docker", "run", "--rm", *(["-it"] if sys.stdin.isatty() else []), "-p", f"{at}:8443", "-v", f"{ROOT}:/buzz:ro", "-v", f"{IDENTITY}:/identity", "buzz/fast",
               "-m", "sim.fastsim.live", "--world", str(world), "--operator", operator, *key]
    try:
        return subprocess.run(command, cwd=ROOT, env=child_env()).returncode
    except KeyboardInterrupt:
        return 0


def _radio(args: argparse.Namespace) -> Radio:
    return Radio(args.radio_kbit, args.radio_delay_ms, args.radio_loss)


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
    test_args.add_argument("suite", choices=["unit", "maps", "fast", "sim"])
    test_args.add_argument("group", nargs="?", default="all", choices=["all", *TEST_GROUPS], help="only one group of flight tests")
    test_args.add_argument("--flight", nargs="+", default=[], metavar="NAME", help="for sim: only these flights, such as go-04")
    test_args.add_argument("--drift", type=float, default=1.0, help="for maps: percent of the distance flown")
    test_args.add_argument("--world", type=int, metavar="SEED", nargs="+", default=list(range(24)), help="for fast, and for sim dock --repeat: which buildings")
    test_args.add_argument("--fault", nargs="+", default=FAULTS, choices=FAULTS, help="for fast: what goes wrong")
    test_args.add_argument("--operator", nargs="+", default=[], choices=OPERATORS, help="for fast: what somebody who wears the dock does")
    test_args.add_argument("--repeat", type=int, default=1, help="for fast: so many times, with other sensor errors every time. "
                           "For sim dock: so many trials with somebody who stands, in other buildings and with other sway, to work out the docking rate")
    test_args.add_argument("--radio-kbit", type=float, default=1000.0, help="for fast: what the radio carries per second")
    test_args.add_argument("--radio-delay-ms", type=float, default=20.0, help="for fast: how long a packet takes at least")
    test_args.add_argument("--radio-loss", type=float, default=0.0, help="for fast: share of transmissions lost to interference, on top of what the walls do")
    go_args = commands.add_parser("go")
    go_args.add_argument("--world", type=int, metavar="SEED", nargs="+", default=[0])
    go_args.add_argument("--level", type=int, default=0, help="storey of the goal, 0 is the ground floor")
    go_args.add_argument("--truth", action="store_true", help="steer by simulator truth instead of vision, to make clean recordings")
    go_args.add_argument("--record", action="store_true", help="keep the camera and IMU data for tuning visual odometry")
    go_args.add_argument("--at-once", type=int, default=1, help="flights side by side. Each needs about 4 free processor threads")
    scout_args = commands.add_parser("scout")
    scout_args.add_argument("--radio-kbit", type=float, default=1000.0, help="what the radio carries per second")
    scout_args.add_argument("--radio-delay-ms", type=float, default=20.0, help="how long a packet takes at least")
    scout_args.add_argument("--radio-loss", type=float, default=0.0, help="share of transmissions lost to interference, on top of what the walls do")
    scout_args.add_argument("--world", type=int, metavar="SEED", nargs="+", default=[0])
    scout_args.add_argument("--recall-after", type=float, metavar="SECONDS", help="call the drone back this long after its first goal")
    scout_args.add_argument("--operator", default="", choices=OPERATORS, help="what somebody who wears the dock does. Without it the drone starts and lands on the ground")
    scout_args.add_argument("--at-once", type=int, default=1, help="flights side by side. Each needs about 4 free processor threads")
    eval_args = commands.add_parser("eval")
    eval_args.add_argument("--full", action="store_true", help="also fly 15 flights of the full simulator first (about 45 minutes)")
    for flights in (test_args, go_args, scout_args, eval_args):
        flights.add_argument("--pace", type=float, default=1.0, help="simulated seconds per second. 0.5 leaves every program twice the time, for a busy computer")
    phone_args = commands.add_parser("phone")
    phone_args.add_argument("--world", type=int, metavar="SEED", default=0)
    phone_args.add_argument("--operator", default="stand", choices=OPERATORS, help="what the operator does. The drone starts from their chest")
    phone_args.add_argument("--address", default="", help="of this computer on the Wi-Fi, to open the page on a real phone")
    phone_args.add_argument("--full", action="store_true", help="in the full simulator, with pictures from its cameras")
    phone_args.add_argument("--pace", type=float, default=1.0, help="for --full: simulated seconds per second")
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
        if args.suite == "fast":
            return test_fast(args.world, args.fault, args.repeat, _radio(args), args.operator)
        if args.suite == "sim" and args.repeat > 1:
            if args.group != "dock" or args.flight:
                parser.error("only the standing trials of the group dock can be repeated: test sim dock --repeat N")
            return docking_rate(standing_trials(args.repeat, args.world, args.pace), round(AT_ONCE / args.pace))
        return test_unit() if args.suite == "unit" else test_maps(args.drift) if args.suite == "maps" else test_sim(args.group, args.flight, args.pace)
    if args.command == "go":
        return go(args.world, args.level, args.record, args.truth, args.at_once, args.pace)
    if args.command == "scout":
        return scout(args.world, args.recall_after, args.at_once, _radio(args), args.operator, args.pace)
    if args.command == "phone":
        return phone(args.world, args.operator, args.address, args.full, args.pace)
    if args.command == "eval":
        return evaluate(args.full, args.pace)
    if args.command == "bench":
        return bench(args.modes, args.seconds)
    return build(quiet=True) or test_unit()


if __name__ == "__main__":
    sys.exit(main())
