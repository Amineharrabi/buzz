"""One whole mission in the fast tier: launch, scout, come home, with something going wrong on the way if wanted.

The pilot is the drone's own C++ code and the station its own Python code. Replaced are the flight controller, visual
odometry, the cameras and the radio. So this tests decisions, not control or perception.
"""

from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np
from buzz_fast import Boxes, Pilot

from sim.airframes.spec import Airframe
from sim.fastsim.drone import LOST, FastDrone
from sim.sensors.battery import Battery
from sim.sensors.corruption import DepthModel, corrupt_ranges
from sim.worldgen.scene import Scene, rotation
from sim.worldgen.rubble import RubbleFinder
from station.commander import Commander, Kind, Request
from station.mapping.mapper import Mapper
from station.mapping.scan import Camera, Scan, pixel_rays

STEP_S = 0.05
SEE_EVERY = 3              # steps
STATION_EVERY = 2
HEARTBEAT_S = 0.5
BATTERY_S = 0.5
TOUCH_APART_S = 2.0        # contacts closer together count as one
LIMIT_S = 600.0            # more than the battery can last
FLOOR_REACH_M = 3.5        # of the sensors that look down
DARK_REACH_M = 2.0         # of the flow sensor with only its own light
WIDTH, HEIGHT = 112, 86    # of the depth picture, as in the full simulator
FAULTS = ("", "recall", "link", "battery", "vision", "blocked")


@dataclass(frozen=True)
class Plan:
    """What happens in this mission besides scouting."""

    fault: str = ""
    after_m: float = 12.0        # once the drone has flown this far
    charge: float = 1.0          # at the start
    charge_after: float = 0.45   # when the battery fails
    noise_seed: int = 0


@dataclass
class Outcome:
    world: int
    plan: Plan
    phase: str = ""
    cause: str = ""
    reason: str = ""
    station: str = ""            # why the station stopped scouting
    seconds: float = 0.0
    flown_m: float = 0.0
    missed_home_m: float = 0.0   # where it landed, in truth
    charge_left: float = 0.0
    lowest_margin: float = 0.0   # charge left when it was on the ground again, minus the reserve
    touches: int = 0
    seen_share: float = 0.0      # of the floor the drone could have reached
    seen_storeys: list[float] = field(default_factory=list)  # the same for each storey
    goals: int = 0
    fault_s: float = -1.0
    rejoined_s: float = -1.0
    drift_m: float = 0.0         # of its position, at the end
    jumps: int = 0               # of its position, when vision came back
    placed_off_m: float = 0.0    # the same after correcting it on its own map
    wall_s: float = 0.0
    think_ms: float = 0.0        # slowest decision of the station
    notes: list[str] = field(default_factory=list)

    @property
    def returned(self) -> bool:
        return self.phase == "done" and self.missed_home_m < 1.0

    def as_dict(self) -> dict[str, Any]:
        return {**asdict(self), "returned": self.returned}


@dataclass(frozen=True)
class _Position:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class _Status:
    phase: str
    goal_result: str
    home_cause: str
    request_id: int
    accepted: bool
    seconds_left: float
    way_home_m: float
    position: _Position


class Mission:
    def __init__(self, scene: Scene, frame: Airframe, plan: Plan) -> None:
        self.scene, self.plan = scene, plan
        self.rng = np.random.default_rng([scene.seed, plan.noise_seed])
        solids = [*scene.solids, scene.ground()]
        kinds = {"glass": 1, "mirror": 2}
        self.boxes = Boxes(np.array([s.centre for s in solids]), np.array([s.size for s in solids]) / 2, np.array([rotation(s.rpy) for s in solids]),
                           [kinds.get(s.material, 0) for s in solids])
        self.pilot = Pilot(WIDTH, HEIGHT, Camera().hfov, DepthModel().max_range, 1 / STEP_S)
        start = np.array(scene.start)
        self.floor_z = float(start[2]) - self._below(start + [0, 0, 0.5]) + 0.5
        start[2] = self.floor_z + 0.03
        self.drone = FastDrone(start.copy(), scene.start_yaw, scene.dust > 0, scene.ambient < 0.15, self.rng)
        self.start = start
        self.battery = Battery(frame, plan.charge, self.rng)
        self.hover_rad_s, self.reserve = frame.hover_speed_rad_s, 1 - frame.power.usable_fraction
        self.commander = Commander(Mapper())
        self.camera = Camera(width=WIDTH, height=HEIGHT)
        pixels = pixel_rays(self.camera)
        self.length = np.linalg.norm(pixels, axis=1)
        self.rays = pixels / self.length[:, None]
        self.link_up, self.request_id, self.accepted, self.beat_s = True, 0, False, -1.0
        self.trail: list[np.ndarray] = []
        self.rubble = RubbleFinder(scene) if plan.fault == "blocked" else None
        self.touched_s = -math.inf
        self.now = 0.0
        self.out = Outcome(scene.seed, plan)
        self.think_s = 0.0

    def run(self) -> Outcome:
        started = time.perf_counter()
        self.commander.start_scouting()
        now, step = 0.0, 0
        while now < LIMIT_S:
            now, step = step * STEP_S + 1.0, step + 1
            self._go_wrong(now)
            if step % STATION_EVERY == 0:
                self._station(now)
            self._fly(now)
            if step % SEE_EVERY == 0:
                self._see(now)
            if self.pilot.phase in ("done", "aborted") or self.battery.charge <= 0.0:
                break
        self._judge(now)
        self.out.wall_s = round(time.perf_counter() - started, 1)
        return self.out

    def _fly(self, now: float) -> None:
        self.now = now
        d = self.drone
        below = self._below(d.position)
        on_ground = below <= d.model.rest_m + 0.01
        reach = DARK_REACH_M if d.dark and self.pilot.lamp < 0.1 else FLOOR_REACH_M
        flow_works = below <= reach
        d.change_trust(STEP_S)
        reference = self.pilot.update(now, tuple(d.believed), tuple(d.believed_velocity), d.believed_yaw, d.trust, flow_works, on_ground)
        before = d.velocity
        if self.pilot.flying or (self.pilot.landing and not on_ground):
            wanted = d.steer(STEP_S, reference, self.pilot.landing, False)
            d.move(STEP_S, self._free_step(wanted), flow_works)
        rising = max(0.2, 1 + float(d.velocity[2] - before[2]) / STEP_S / 9.81)
        turning = self.hover_rad_s * math.sqrt(rising) if self.pilot.flying or not on_ground else 0.0
        self.battery.step(STEP_S, [turning] * 4, self.pilot.lamp)
        if round(now / STEP_S) % round(BATTERY_S / STEP_S) == 0:
            shown = self.battery.reading()
            self.pilot.see_battery(now, shown.voltage * shown.current, shown.charge)
        if not self.trail or np.linalg.norm(d.position - self.trail[-1]) > 0.1:
            self.trail.append(d.position.copy())

    def _free_step(self, wanted: np.ndarray) -> np.ndarray:
        """The part of a step that no wall stops. The guards slide along whatever they touch."""
        d, hull = self.drone, self.drone.model.hull_m
        if self._fits(d.position + wanted, hull):
            return wanted
        step = np.zeros(3)
        for k in np.argsort(-np.abs(wanted)):
            part = step.copy()
            part[k] = wanted[k]
            if self._fits(d.position + part, hull):
                step = part
            else:
                d.velocity[k] = 0.0
        if not self.pilot.landing and self.pilot.phase not in ("arming", "climbing"):
            if self.now - self.touched_s > TOUCH_APART_S:
                self.out.touches += 1
                self.out.notes.append(f"touch at {self.now:.0f} s, {self.pilot.phase}")
            self.touched_s = self.now
        return step

    def _fits(self, place: np.ndarray, hull: float) -> bool:
        flat = self.pilot.landing or self.pilot.phase in ("arming", "climbing")
        room = self.boxes.distance(tuple(place))
        # After it has nearly landed, the drone may be closer to something than it can fly. It can always move away from that.
        return room >= (0.025 if flat else hull) or room > self.boxes.distance(tuple(self.drone.position))

    def _below(self, place: np.ndarray) -> float:
        return float(self.boxes.ranges(tuple(place), np.array([[0.0, 0.0, -1.0]]), 20.0, 0.2)[0])

    def _see(self, now: float) -> None:
        d = self.drone
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        eye, look, model = d.position + turn @ np.array(self.camera.mount), self.rays @ turn.T, DepthModel()
        true = self.boxes.ranges(tuple(eye), look, model.max_range, model.glass_angle)
        depth = corrupt_ranges(self.scene, eye, look, true, model, self.rng) / self.length
        flying = self.pilot.flying and self.pilot.phase not in ("arming", "done")
        scan = self.pilot.see(now, depth.astype(np.float32).reshape(HEIGHT, WIDTH), tuple(d.believed), d.believed_yaw, flying, d.trust)
        if scan and self.link_up:
            half = d.believed_yaw / 2
            self.commander.take(Scan(scan[0], now, tuple(d.believed), (math.cos(half), 0.0, 0.0, math.sin(half)),
                                           np.frombuffer(scan[1], dtype=np.uint8).reshape(HEIGHT // 2, WIDTH // 2), *scan[2:]))

    def _station(self, now: float) -> None:
        if not self.link_up:
            return
        if now - self.beat_s >= HEARTBEAT_S:
            self.beat_s = now
            self.pilot.hear_station(now)
        p, b = self.pilot, self.drone.believed
        status = _Status(p.phase, p.goal_result, p.home_cause, self.request_id, self.accepted, p.seconds_left, p.way_home_m, _Position(*b.tolist()))
        started = time.perf_counter()
        request = self.commander.step(now, status)
        self.think_s = max(self.think_s, time.perf_counter() - started)
        if request:
            self._carry_out(request)

    def _carry_out(self, request: Request) -> None:
        p, kind = self.pilot, request.kind
        if kind is Kind.GO_TO:
            assert request.goal
            self.accepted = p.fly_to(request.goal, request.yaw)
        elif kind is not Kind.HEARTBEAT:
            self.accepted = {Kind.LAUNCH: p.launch, Kind.GO_HOME: p.go_home, Kind.LAND: p.land, Kind.RESUME: p.resume}[kind]()
        self.request_id = request.id

    def placed_off(self) -> float:
        """How far the drone is from where it thinks it is on its own map."""
        d = self.drone
        return float(np.linalg.norm(self._as_believed(d.position) - self.pilot.placed(tuple(d.believed))))

    def _go_wrong(self, now: float) -> None:
        plan = self.plan
        if not plan.fault or self.out.fault_s >= 0 or self.drone.flown_m < plan.after_m or self.pilot.phase not in ("idle", "going"):
            return
        if plan.fault == "blocked" and not self._block_the_way():
            return
        self.out.fault_s = round(now, 1)
        if plan.fault == "recall":
            self.commander.recall()
        elif plan.fault == "link":
            self.link_up = False
        elif plan.fault == "battery":
            self.battery.charge = min(self.battery.charge, plan.charge_after)
        elif plan.fault == "vision":
            self.drone.vision_dead, self.drone.trust = True, LOST
        elif plan.fault == "blocked":
            self.commander.recall()

    def _block_the_way(self) -> bool:
        """Drop rubble into a narrow place on the way back, if there is another way home. Then the drone is recalled."""
        assert self.rubble
        found = self.rubble.find(self.trail, self.start)
        if found is None:
            return False
        self.boxes.add(tuple(found.centre), tuple(found.size / 2))
        self.out.notes.append(f"rubble at {found.centre.round(1).tolist()}")
        return True

    def _judge(self, now: float) -> None:
        out, d, p = self.out, self.drone, self.pilot
        out.phase, out.cause, out.reason = p.phase, p.home_cause, p.reason
        out.station, out.goals = self.commander.outcome, self.commander.goals
        out.seconds, out.flown_m = round(now, 1), round(d.flown_m, 1)
        out.missed_home_m = round(float(np.linalg.norm(d.position - self.start)), 2)
        out.charge_left = round(self.battery.charge, 3)
        out.lowest_margin = round(self.battery.charge - self.reserve, 3)
        out.drift_m = round(float(np.linalg.norm(self._as_believed(d.position) - d.believed)), 2)
        out.jumps = d.jumps
        out.placed_off_m = round(self.placed_off(), 2)
        out.think_ms = round(1e3 * self.think_s, 1)
        self.commander.mapper.refresh()

    def _as_believed(self, place: np.ndarray) -> np.ndarray:
        c, s = math.cos(-self.scene.start_yaw), math.sin(-self.scene.start_yaw)
        x, y, z = place - self.start
        return np.array([c * x - s * y, s * x + c * y, z])
