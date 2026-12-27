"""Fly missions in the simulator, each in its own set of containers, and have the evaluator judge them."""

from __future__ import annotations

import json
import math
import subprocess
import threading
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from contextlib import AbstractContextManager, nullcontext
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

from runner.host import ROOT, RUNS, child_env, compose, has_gpu, run, world_name
from runner.turns import Turns

FROZEN_S = 12.0        # simulator truth is written 50 times a second, so this much silence means it has stopped
START_LIMIT_S = 75.0   # time to get into the air
PHONE_OVER_S = 10.0    # the page still shows the landing
PATIENCE_S = 1800.0    # the same if somebody with a phone decides when to start
PHONE_AT = "127.0.0.1:8443"  # for the scripted phone, which sits in the station's own container
MAX_ATTEMPTS = 3       # a frozen simulator or an overloaded computer says nothing about the drone, so the flight is repeated
WORN = ("--profile", "operator")  # of the sensors on the operator's chest, in compose.yaml


@dataclass(frozen=True)
class Radio:
    """What the radio can do. The defaults are those of sim/link/channel.py."""

    kbit: float = 1000.0
    delay_ms: float = 20.0
    loss: float = 0.0
    everywhere: bool = False   # walls do not weaken it

    def args(self) -> list[str]:
        return ["--kbit", str(self.kbit), "--delay-ms", str(self.delay_ms), "--loss", str(self.loss), *(["--everywhere"] if self.everywhere else [])]


EVERYWHERE = Radio(everywhere=True)  # for tests of flying. With a real radio the drone turns back from goals that are out of its reach


@dataclass(frozen=True)
class Flight:
    """Settings of one flight. Saved with the results, so any run can be repeated."""

    name: str = "hover"
    airframe: str = "buzz_100"
    cameras: bool = False      # with cameras it flies on its own vision, without them on simulator truth
    step_s: float = 0.004
    hold_s: float = 30.0       # for hover flights
    bumps: int = 0
    world: int | None = None   # seed of a generated building, None for the empty room
    go: bool = False           # fly to a goal inside the building and back, instead of hovering
    level: int = 0             # storey the goal is on
    fault: str = ""            # "cameras", "darkness", "battery" or "blocked"
    fault_after_m: float = 1e9
    fault_for_s: float = 1e9
    charge_after: float = 0.4  # what is left of the battery after its fault
    scout: bool = False        # the station launches the drone and sends it exploring, instead of flying to a goal
    storeys: int = 0           # so many of them it must have explored to a fair part. Only for flights that nothing cuts short
    recall_after_s: float | None = None     # after the first goal, the operator calls it back
    link_lost_after_s: float | None = None  # after takeoff, nothing gets through the radio any more
    link_lost_beyond_m: float = 0.0         # but not before it is this far from its start. Close to it, it would be home before anything can be seen
    link_lost_for_s: float = 1e9            # and then it works again, at the latest when the drone has landed: then the operator has it in their hands
    link_lost_with_fault: bool = False      # the same as soon as its fault happens. Then the drone has to cope alone
    radio: Radio = Radio()
    operator: str = ""         # what somebody who wears the dock does: "stand", "follow", "tour" or "leave", see sim/person/walk.py. Empty: nobody, and it starts on the ground
    operator_seed: int = 0
    operator_start_s: float = 60.0  # they set off at this simulator time. The drone is in the air by then
    expect_dock: bool = True   # False without a radio or cameras: then the drone cannot dock, and has to land clear of the operator where it last knew them
    must_meet: bool = False    # this flight is there to show that the drone meets somebody who walks. Without that it has proven nothing
    phone: tuple[str, ...] = ()  # what a scripted phone does, see eval/phone_client.py. The station then waits for its buttons instead of launching by itself
    phone_at: str = ""         # host:port on this computer for a real phone in somebody's hand
    home_cause: str = ""       # the reason to come home that this test is about, empty if any will do
    expect_home: bool = True   # False if the drone may land where it is
    truth: bool = False        # with cameras, but steering by simulator truth. For recordings only
    record: bool = False       # keep the camera and IMU data for vio_replay
    needs_goal: bool = True    # False if a fault is expected to interrupt the way to the goal
    pace: float = 1.0          # simulated seconds per second. Less leaves every program more time, for a computer that is busy with other things
    alone: bool = False        # no other flight at the same time, so its processor time can be held against the budget


@dataclass
class Progress:
    """Notices when a file stops growing."""

    path: Path
    size: int = -1
    since: float = field(default_factory=time.monotonic)

    def stopped(self) -> bool:
        size = self.path.stat().st_size if self.path.exists() else 0
        if size != self.size:
            self.size, self.since = size, time.monotonic()
        return size > 0 and time.monotonic() - self.since > FROZEN_S


class Containers:
    """The simulator, sensors and onboard computer of one flight."""

    def __init__(self, flight: Flight, folder: Path, world: str, dock_height_m: float = 0.0) -> None:
        self.flight, self.folder, self.dock_height_m = flight, folder, dock_height_m
        self.project = f"buzz-{folder.name}"
        self.gpu = flight.cameras and has_gpu()
        self.env = {"BUZZ_PACE": str(flight.pace), "BUZZ_CAMERAS": "1" if flight.cameras else "0", "BUZZ_STEP_S": str(flight.step_s), "BUZZ_RECORD": "1",
                    "BUZZ_STATION_ARGS": " ".join(self._station_args()), "BUZZ_RADIO_ARGS": " ".join(flight.radio.args()),
                    "BUZZ_OPERATOR": flight.operator, "BUZZ_OPERATOR_SEED": str(flight.operator_seed), "BUZZ_OPERATOR_START_S": str(flight.operator_start_s),
                    "BUZZ_PHONE_AT": flight.phone_at or "127.0.0.1:0", "BUZZ_AIRFRAME": flight.airframe, "BUZZ_WORLD": world, "BUZZ_RUN_HOST_DIR": str(folder)}

    def compose(self, *args: str) -> list[str]:
        # Always with the same files: compose recreates the simulator if its settings seem to have changed.
        return compose(self.project, *args, gpu=self.gpu)

    def start_simulator(self) -> None:
        up = run(self.compose("up", "-d", "sim"), self.env, timeout=120)
        if up.returncode != 0:
            raise RuntimeError(up.stderr[-1500:])
        if self.flight.cameras:
            self._start_sensors()
            self._start_station()

    def _station_args(self) -> list[str]:
        flight = self.flight
        by_hand = bool(flight.phone or flight.phone_at)
        args = [*(["--phone", flight.phone_at or PHONE_AT, "--identity", "/run_out/identity" if flight.phone else "/identity"] if by_hand else []),
                *(["--scout"] if flight.scout and not by_hand else []), *(["--chest", "5700", "--dock-height", str(self.dock_height_m)] if flight.operator else [])]
        return args + (["--recall-after", str(flight.recall_after_s)] if flight.recall_after_s is not None else [])

    def cut_link(self, cut: bool = True) -> None:
        """Nothing gets from the station to the drone any more, nor back. See sim/link/relay.py."""
        if cut:
            (self.folder / "radio_cut").touch()
        else:
            (self.folder / "radio_cut").unlink(missing_ok=True)

    def _start_sensors(self) -> None:
        flight = self.flight
        args = ["--fault-log", "/run_out/faults.jsonl", "--battery-log", "/run_out/battery.csv"]
        if flight.fault:
            args += ["--fault", flight.fault, "--fault-after", str(flight.fault_after_m), "--fault-for", str(flight.fault_for_s), "--charge-after", str(flight.charge_after)]
        if flight.truth:
            args += ["--truth"]
        if flight.record:
            args += ["--record", "/run_out/recording"]
        started = run(self.compose("run", "-d", "-T", "--no-deps", "--name", f"{self.project}-gateway", "sensors", *args), self.env, timeout=120)
        if started.returncode != 0:
            raise RuntimeError(started.stderr[-1500:])

    def _start_station(self) -> None:
        worn = ["chest"] if self.flight.operator else []
        started = run(self.compose("up", "-d", "--no-deps", "--no-recreate", "relay", "station", *worn), self.env, timeout=120)
        if started.returncode != 0:
            raise RuntimeError(started.stderr[-1500:])

    def start_phone(self) -> subprocess.Popen[str] | None:
        """It ends by itself when the station does."""
        if not self.flight.phone:
            return None
        args = self.compose("exec", "-T", "station", "python3", "-m", "eval.phone_client", "/run_out", *self.flight.phone)
        with (self.folder / "phone.log").open("w", encoding="utf-8") as log:
            return subprocess.Popen(args, cwd=ROOT, env=child_env(self.env), stdout=log, stderr=subprocess.STDOUT, text=True)

    def finish_map(self) -> None:
        """The station saves its map when it is told to stop."""
        if self.flight.cameras:
            run(self.compose("stop", "-t", "20", "station"), self.env, timeout=60)
            run(["docker", "run", "--rm", "--network", "none", "-v", f"{ROOT}:/buzz:ro", "-v", f"{self.folder}:/run_out", "buzz/station",
                 "-m", "eval.same_map", "/run_out"], timeout=120)

    def start_onboard(self, mission: str) -> subprocess.Popen[str]:
        mode = "fly-blind" if not self.flight.cameras else "fly-truth" if self.flight.truth else "fly"
        args = self.compose("run", "--rm", "-T", "--no-deps", "onboard", mode, "-p", f"mission:={mission}",
                            "-p", "event_log:=/run_out/events.jsonl", "-p", "track_log:=/run_out/track.csv", "-p", f"dock_height_m:={float(self.dock_height_m)}")
        with (self.folder / "onboard.log").open("w", encoding="utf-8") as log:
            return subprocess.Popen(args, cwd=ROOT, env=child_env(self.env), stdout=log, stderr=subprocess.STDOUT, text=True)

    def in_simulator(self, *args: str) -> subprocess.CompletedProcess[str]:
        return run(self.compose("exec", "-T", "sim", *args), self.env, timeout=60)

    def stop(self) -> None:
        """Save the logs, then remove everything this flight started."""
        (self.folder / "sim.log").write_text(run(self.compose("logs", "--no-color", "sim"), self.env).stdout, encoding="utf-8")
        if self.flight.cameras:
            gateway = run(["docker", "logs", f"{self.project}-gateway"])
            (self.folder / "sensors.log").write_text(gateway.stdout + gateway.stderr, encoding="utf-8")
            (self.folder / "station.log").write_text(run(self.compose("logs", "--no-color", "station"), self.env).stdout, encoding="utf-8")
        if self.flight.operator:
            (self.folder / "chest.log").write_text(run(self.compose(*WORN, "logs", "--no-color", "chest"), self.env).stdout, encoding="utf-8")
        # Compose leaves a service alone whose profile is not named, and then also the network, of which Docker has only about thirty.
        run(self.compose(*WORN, "down", "-v", "-t", "1", "--remove-orphans"), self.env)
        leftovers = run(["docker", "ps", "-aq", "--filter", f"name={self.project}"]).stdout.split()
        if leftovers:
            run(["docker", "rm", "-f", *leftovers])


def _from_start_m(truth: Path) -> float:
    """How far the drone is from where it started, level."""
    try:
        with truth.open("rb") as log:
            log.readline()
            first = log.readline().split(b",")
            log.seek(max(0, truth.stat().st_size - 400))
            last = log.read().splitlines()[-2].split(b",")
        return math.dist([float(v) for v in first[1:3]], [float(v) for v in last[1:3]])
    except (OSError, ValueError, IndexError):
        return 0.0


def _wait(done: Callable[[], bool], simulator: Progress, limit_s: float, pace: float) -> str:
    """Wait for something, for so much simulated time at most. Returns "done", "frozen" if the simulator stopped, or "late"."""
    deadline = time.monotonic() + limit_s / pace
    while time.monotonic() < deadline:
        if done():
            return "done"
        if simulator.stopped():
            return "frozen"
        time.sleep(0.3)
    return "late"


def _shove(containers: Containers) -> None:
    """Shove the drone several times, leaving room to recover in between."""
    flight = containers.flight
    model = flight.airframe if flight.cameras else f"{flight.airframe}_blind"
    for _ in range(flight.bumps):
        time.sleep(1.0 / flight.pace)
        result = containers.in_simulator("python3", "-m", "sim.truth.bump", "--spec", f"/buzz/config/airframes/{flight.airframe}.toml",
                                         "--model", f"{model}_0", "--step", str(flight.step_s), "--log", "/run_out/bumps.jsonl")
        if result.returncode != 0:
            print(f"bump failed: {result.stderr[-400:]}")
        time.sleep(4.5 / flight.pace)


def _take_picture(containers: Containers) -> None:
    result = containers.in_simulator("python3", "-m", "sim.bench.snapshot", "--save", "/run_out")
    (containers.folder / "snapshot.log").write_text(result.stdout + result.stderr, encoding="utf-8")


def _explain_freeze(containers: Containers) -> None:
    """What every thread of the simulator was waiting for, to find the cause of a freeze later."""
    threads = containers.in_simulator("ps", "-eLo", "pid,tid,stat,wchan:32,pcpu,comm")
    (containers.folder / "frozen.log").write_text(threads.stdout + threads.stderr, encoding="utf-8")


def _follow(containers: Containers, onboard: subprocess.Popen[str], aloft: Callable[[], None]) -> str:
    """Watch one flight to its end, and call aloft when the drone is in the air. Returns the same words as _wait."""
    flight, folder = containers.flight, containers.folder
    simulator = Progress(folder / "truth.csv")
    events = folder / "events.jsonl"

    def reached(*phases: str) -> bool:
        text = events.read_text(encoding="utf-8") if events.exists() else ""
        return onboard.poll() is not None or any(f'"phase":"{phase}"' in text for phase in phases)

    def up() -> bool:
        """Called back during takeoff, it turns round without ever hovering."""
        return reached("idle", "returning", "following")

    def landed() -> bool:
        """The onboard software goes on for a while after that, to send what the station does not have yet."""
        return reached("done", "aborted")

    state = _wait(up, simulator, PATIENCE_S if flight.phone_at else START_LIMIT_S, flight.pace)
    if state != "done":
        return state
    aloft()
    if flight.cameras and not flight.go and not flight.scout:
        _take_picture(containers)
    _shove(containers)
    if flight.link_lost_after_s is not None:
        state = _wait(landed, simulator, flight.link_lost_after_s, flight.pace)
        if state == "late":
            _wait(lambda: landed() or _from_start_m(folder / "truth.csv") >= flight.link_lost_beyond_m, simulator, _time_limit(flight), flight.pace)
            containers.cut_link()
            _wait(landed, simulator, min(flight.link_lost_for_s, _time_limit(flight)), flight.pace)
            containers.cut_link(False)
    if flight.link_lost_with_fault:
        _wait(lambda: landed() or (folder / "faults.jsonl").exists(), simulator, _time_limit(flight), flight.pace)
        if not landed():
            containers.cut_link()
            _wait(landed, simulator, _time_limit(flight), flight.pace)
            containers.cut_link(False)
    return _wait(lambda: onboard.poll() is not None, simulator, _time_limit(flight), flight.pace)


def _time_limit(flight: Flight) -> float:
    if flight.scout:
        return 900.0  # the battery lasts 8 minutes, and the simulator may run slower than real time
    return 240.0 if flight.go else max(180.0, flight.hold_s * 3)


_starting = threading.Lock()


def _idle_ms(folder: Path) -> float | None:
    """How long the work of sim/sensors/load_probe.py takes on this computer with nothing else to do: what the fastest hundredth took in the best flight ever."""
    note = RUNS / "idle_ms.txt"
    with _starting:
        times = [float(note.read_text(encoding="utf-8"))] if note.exists() else []
        if (folder / "load.csv").exists():
            rows = [line.split(",") for line in (folder / "load.csv").read_text(encoding="utf-8").splitlines()[1:-1]]
            work = sorted(float(row[1]) for row in rows if len(row) == 3)
            times += [work[len(work) // 100]] if len(work) >= 100 else []
        if times:
            note.write_text(str(min(times)), encoding="utf-8")
        return min(times, default=None)


class Refused(Exception):
    """There is nothing to fly: in this building the operator cannot do what they should. That says nothing about the drone."""


def _attempt(flight: Flight, aloft: Callable[[], None]) -> tuple[Path, str]:
    """Fly once. Returns the folder with the logs, and how it ended. Raises Refused before anything has been started."""
    with _starting:  # folder names carry the time in seconds
        while (folder := RUNS / f"{datetime.now():%Y%m%d-%H%M%S}-{flight.name}").exists():
            time.sleep(0.2)
        folder.mkdir(parents=True)
    world = world_name(flight.world)
    config = folder / "config.json"
    config.write_text(json.dumps(asdict(flight), indent=2), encoding="utf-8")
    plan = _judge("plan", folder, world)
    config.write_text(json.dumps({**asdict(flight), **plan}, indent=2), encoding="utf-8")
    if "refused" in plan:
        raise Refused(plan["refused"])
    containers = Containers(flight, folder, world, plan.get("dock_height_m", 0.0))
    state = "late"
    try:
        containers.start_simulator()
        onboard = containers.start_onboard(plan["mission"])
        phone = containers.start_phone()
        try:
            state = _follow(containers, onboard, aloft)
            if state == "frozen":
                _explain_freeze(containers)
        finally:
            if onboard.poll() is None:
                onboard.kill()
        if phone:
            _wait(lambda: phone.poll() is not None, Progress(folder / "truth.csv"), PHONE_OVER_S, flight.pace)
        time.sleep(1)  # let the recorder write its last lines
        containers.finish_map()
    finally:
        containers.stop()
    config.write_text(json.dumps({**asdict(flight), **plan, "idle_ms": _idle_ms(folder)}, indent=2), encoding="utf-8")
    return folder, state


def _judge(what: str, folder: Path, world: str) -> dict[str, Any]:
    """Ask the evaluator, which runs in the simulator container because it needs NumPy."""
    meta = [f"/buzz/sim/worlds/{world}/meta.json"] if world else []
    path = "/run_out/config.json" if what == "plan" else "/run_out"
    result = run(["docker", "run", "--rm", "--network", "none", "-v", f"{ROOT}:/buzz:ro", "-v", f"{folder}:/run_out",
                  "buzz/sim", "python3", "-m", "eval.judge", what, path, *meta], timeout=120)
    if result.returncode != 0:
        raise RuntimeError(result.stderr[-1500:])
    return json.loads(result.stdout.strip().splitlines()[-1])


def void_reason(state: str, verdict: dict[str, Any]) -> str:
    """Why this flight says nothing about the drone, or empty if it does."""
    if state == "frozen":
        return "the simulator froze"
    if verdict.get("overloaded"):
        return f"the computer was too busy, {verdict['overloaded']}"
    return ""


Turn = Callable[[], AbstractContextManager[Callable[[], None]]]


@dataclass(frozen=True)
class Flown:
    """What became of a flight."""

    name: str
    passed: bool
    folder: Path | None = None  # with the logs of the last attempt
    void: str = ""              # why it says nothing about the drone, although it was flown as often as allowed
    refused: str = ""           # why it was not flown at all


def fly(flight: Flight, turn: Turn = lambda: nullcontext(lambda: None)) -> Flown:
    """Fly one mission and judge it from simulator truth. Only void flights are repeated, whether they went well or not. Each attempt waits for its own turn."""
    for attempt in range(1, MAX_ATTEMPTS + 1):
        try:
            with turn() as aloft:
                folder, state = _attempt(flight, aloft)
        except Refused as reason:
            print(f"NOT FLOWN  {flight.name}: {reason}", flush=True)
            return Flown(flight.name, False, refused=str(reason))
        verdict = _judge("flight", folder, world_name(flight.world))
        void = void_reason(state, verdict)
        if not void:
            break
        print(f"VOID  {flight.name}: {void} (attempt {attempt} of {MAX_ATTEMPTS}), see {folder.relative_to(ROOT).as_posix()}", flush=True)
    passed, lines = bool(verdict["passed"]) and state == "done" and not void, list(verdict["lines"])
    if void:
        lines.append(f"void every time: {void}")
    elif state != "done":
        lines.append("the flight took too long")
    print("\n".join([f"{'PASS' if passed else 'FAIL'}  {flight.name}: {lines[0]}", *(f"      {line}" for line in lines[1:]),
                     f"      {folder.relative_to(ROOT).as_posix()}"]), flush=True)
    return Flown(flight.name, passed, folder, void)


def fly_each(flights: list[Flight], at_once: int) -> list[Flown]:
    """Fly several independent flights in the given order. Those that need the computer alone go first.

    Up to at_once of them fly side by side, but only while other programs leave enough of the processor.
    """
    flown, turns = [fly(flight) for flight in flights if flight.alone], Turns(pace=max((flight.pace for flight in flights), default=1.0))

    with ThreadPoolExecutor(max_workers=at_once) as pool:
        flown += pool.map(lambda flight: fly(flight, turns.turn), [flight for flight in flights if not flight.alone])
    return flown


def fly_all(flights: list[Flight], at_once: int, may_refuse: bool = False) -> int:
    """All of them have to pass. may_refuse: buildings in which the operator cannot walk are only named, as long as there is one left that says something."""
    flown = fly_each(flights, at_once)
    if refused := [f.name for f in flown if f.refused]:
        print(f"not flown: {len(refused)} of {len(flown)} ({', '.join(refused)})", flush=True)
    counted = [f for f in flown if not (may_refuse and f.refused)]
    return 0 if counted and all(f.passed for f in counted) else 1


def standing_trials(count: int, worlds: list[int], pace: float = 1.0) -> list[Flight]:
    """Somebody stands, and the radio and the cameras work: the trials in which the drone has to dock nine times out of ten.

    Every building has its own sway, sensor errors and way home, and so has every new round through the buildings.
    """
    return [Flight(f"stand-{worlds[k % len(worlds)]:02d}-{k // len(worlds)}", cameras=True, world=worlds[k % len(worlds)], scout=True, operator="stand",
                   operator_seed=k // len(worlds), recall_after_s=40.0, pace=pace) for k in range(count)]


def docking_rate(flights: list[Flight], at_once: int) -> int:
    """Fly standing trials and work out how many of them end in the dock. A single one may fail."""
    flown = fly_each(flights, at_once)
    RUNS.mkdir(parents=True, exist_ok=True)
    trials = [{"name": f.name, "folder": f.folder.name if f.folder else "", "void": f.void, "refused": f.refused} for f in flown]
    result = run(["docker", "run", "--rm", "--network", "none", "-v", f"{ROOT}:/buzz:ro", "-v", f"{RUNS}:/runs:ro", "buzz/sim",
                  "python3", "-m", "eval.judge", "rate", "/runs", "--trials", json.dumps(trials)], timeout=120)
    if result.returncode != 0:
        raise RuntimeError(result.stderr[-1500:])
    verdict = json.loads(result.stdout.strip().splitlines()[-1])
    print("\n".join([f"{'PASS' if verdict['passed'] else 'FAIL'}  {verdict['lines'][0]}", *(f"      {line}" for line in verdict["lines"][1:])]), flush=True)
    return 0 if verdict["passed"] else 1


GO_SEEDS = (0, 1, 3, 4, 5, 7, 8, 9, 10, 11)
UPSTAIRS_SEEDS = (10, 22)  # goals upstairs that the drone reaches without knowing where the stairs are. For the others see docs/decisions.md D45
BUDGET_SEED = 1  # the building where the onboard software has the most to do

TEST_GROUPS: dict[str, list[Flight]] = {
    "hover": [Flight("hover", cameras=True, hold_s=60.0, world=0, alone=True), Flight("hover-bumped", hold_s=28.0, bumps=3)],
    "fail": [Flight("cameras-fail", cameras=True, world=0, go=True, radio=EVERYWHERE, fault="cameras", fault_after_m=4.0, needs_goal=False),
             Flight("darkness", cameras=True, world=0, go=True, radio=EVERYWHERE, fault="darkness", fault_after_m=4.0, needs_goal=False, expect_home=False),
             Flight("dark-rooms", cameras=True, world=2, go=True, radio=EVERYWHERE)],
    "go": [Flight(f"go-{seed:02d}", cameras=True, world=seed, go=True, radio=EVERYWHERE, alone=seed == BUDGET_SEED) for seed in GO_SEEDS],
    "scout": [Flight("scout-00", cameras=True, world=0, scout=True, home_cause="battery", storeys=1, alone=True),
              Flight("scout-upstairs", cameras=True, world=17, scout=True, storeys=2, radio=EVERYWHERE),
              Flight("scout-recall", cameras=True, world=3, scout=True, recall_after_s=40.0, home_cause="asked"),
              Flight("scout-dropout", cameras=True, world=8, scout=True, link_lost_after_s=30.0, link_lost_beyond_m=5.0, link_lost_for_s=14.0),
              Flight("scout-link", cameras=True, world=8, scout=True, link_lost_after_s=45.0, home_cause="link_lost"),
              Flight("scout-battery", cameras=True, world=12, scout=True, fault="battery", fault_after_m=5.0, home_cause="battery"),
              Flight("scout-blind", cameras=True, world=15, scout=True, fault="cameras", fault_after_m=5.0, home_cause="vision"),
              Flight("scout-blocked", cameras=True, world=8, scout=True, fault="blocked", fault_after_m=2.5, link_lost_with_fault=True, home_cause="link_lost")],
    # Near the operator the drone also looks for markers, so one of these has the computer alone and shows what that costs.
    "dock": [Flight("dock-stand", cameras=True, world=0, scout=True, operator="stand", recall_after_s=40.0, home_cause="asked", alone=True),
             # The station gives the first goal at about 17 s, so the drone turns back at 77 s. The operator walks from 80 to 91 s, towards it and past it.
             Flight("dock-walking", cameras=True, world=12, scout=True, operator="follow", operator_start_s=80.0, recall_after_s=60.0, home_cause="asked", must_meet=True),
             # These have long stopped somewhere else when the drone comes home, one in the building and one down the street.
             # Building 4 is so much work to draw that vision falls behind if a second flight runs beside this one.
             Flight("dock-follow", cameras=True, world=4, scout=True, operator="follow", recall_after_s=60.0, home_cause="asked", alone=True),
             Flight("dock-leave", cameras=True, world=8, scout=True, operator="leave", recall_after_s=60.0, home_cause="asked"),
             Flight("dock-link", cameras=True, world=10, scout=True, operator="follow", link_lost_after_s=60.0, home_cause="link_lost", expect_dock=False)],
    # Somebody looks at the pictures all the time, so the first one also shows what they cost the drone.
    "phone": [Flight("phone-buttons", cameras=True, world=0, scout=True, operator="stand", home_cause="asked", alone=True,
                     phone=("launch", "wait 10", "scout", "wait 25", "thermal", "wait 20", "camera", "wait 10", "recall")),
              Flight("phone-peek", cameras=True, world=8, scout=True, operator="stand", home_cause="asked", phone=("thermal", "peek")),
              # Called back while it is still lifting out of the dock.
              Flight("phone-recall", cameras=True, world=3, scout=True, operator="stand", home_cause="asked", phone=("launch", "wait 10", "recall"))],
    "up": [Flight(f"go-{seed:02d}-up1", cameras=True, world=seed, go=True, radio=EVERYWHERE, level=1) for seed in UPSTAIRS_SEEDS],
}
