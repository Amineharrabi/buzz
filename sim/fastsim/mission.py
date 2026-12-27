"""One whole mission in the fast tier: launch, scout, come home, with something going wrong on the way if wanted.

The pilot is the drone's own C++ code and the station its own Python code, and so are both ends of the radio link. Replaced are the
flight controller, visual odometry and the cameras. So this tests decisions, not control or perception.
"""

from __future__ import annotations

import math
import time
from dataclasses import asdict, dataclass, field, replace
from typing import Any

import link_pb2
import numpy as np
from buzz_fast import Boxes, Pilot

from sim.airframes.spec import Airframe
from sim.fastsim.airwaves import Airwaves
from sim.fastsim.drone import LOST, DroneModel, FastDrone, Reference
from sim.link.channel import ChannelConfig
from sim.person.chest import pack
from sim.sensors.battery import Battery
from sim.sensors.corruption import DepthModel, corrupt_ranges
from sim.sensors.thermal import ThermalCamera, one_surface, to_runs
from sim.worldgen.rubble import RubbleFinder
from sim.worldgen.scene import Scene, Solid, rotation
from station.commander import Commander, Kind, Request
from station.exploring.scout import Scout, ScoutConfig
from station.link import to_scan
from station.mapping.mapper import Mapper, MapperConfig
from station.mapping.scan import Camera, Scan, pixel_rays
from station.watching.watcher import Watcher

STEP_S = 0.05
SEE_EVERY = 3              # steps
STATION_EVERY = 2
STATUS_S = 0.5
REFRESH_S = 0.5            # of the floor plans
BATTERY_S = 0.5
TOUCH_APART_S = 2.0        # contacts closer together count as one
LIMIT_S = 600.0            # more than the battery can last
FLOOR_REACH_M = 3.5        # of the sensors that look down
DARK_REACH_M = 2.0         # of the flow sensor with only its own light
WIDTH, HEIGHT = 112, 86    # of the depth picture, as in the full simulator
FAULTS = ("", "recall", "link", "dropout", "battery", "vision", "blocked")


@dataclass(frozen=True)
class Plan:
    """What happens in this mission besides scouting."""

    fault: str = ""
    after_m: float = 12.0        # once the drone has flown this far
    charge: float = 1.0          # at the start
    charge_after: float = 0.45   # when the battery fails
    dropout_s: float = 13.0      # it turns back after 8. Longer, and it is home before it can carry on
    radio: bool = True           # with walls in its way. Otherwise it reaches everywhere
    kbit: float = 1000.0         # what the radio carries per second
    delay_s: float = 0.02        # how long a packet takes at least
    loss: float = 0.0            # share of transmissions lost to interference
    person: str = ""             # what the operator does, see sim/person/walk.py. Without one the drone starts on the floor
    air: float | None = None     # pushes the drone towards their chest, as a share of its weight. None: drawn from 0 to 5%
    light: str = ""              # one of LIGHT instead of the building's own light and dust, to compare the same building under other conditions
    noise_seed: int = 0


LIGHT = {"clear": (0.35, 0.0), "dark": (0.012, 0.0), "dusty": (0.35, 0.2)}  # brightness and dust, as in sim/worldgen/params.py


def in_light(scene: Scene, light: str) -> Scene:
    """The same building in other light or air. Its own if light is empty."""
    if not light:
        return scene
    ambient, dust = LIGHT[light]
    return replace(scene, ambient=ambient, dust=dust, smoke=scene.smoke if dust else [], rooms=[replace(r, lamp=0.0 if light == "dark" else max(r.lamp, 0.5)) for r in scene.rooms])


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
    called_back: bool = False    # the radio came back after a dropout, and found the drone on its way home because of that
    carried_on: bool = False     # and it turned round again
    drift_m: float = 0.0         # of its position, at the end
    jumps: int = 0               # of its position, when vision came back
    placed_off_m: float = 0.0    # the same after correcting it on its own map
    wall_s: float = 0.0
    think_ms: float = 0.0        # slowest decision of the station
    silent_s: float = 0.0        # the station heard nothing, all gaps together
    longest_s: float = 0.0       # and the longest gap
    recall_s: float = -1.0       # from the operator's RECALL until the drone heard it
    obeyed_s: float = -1.0       # and until it was on its way home, whatever for
    scans: int = 0
    scans_missing: int = 0       # on the map, in the end
    cells_different: int = 0     # from the map without any trouble on the radio. Only worked out after a dropout
    kbit_s: float = 0.0          # both ways together, on average in flight
    # Only with an operator. How the drone met them and docked is worked out in eval/dock_report.py.
    air: float = 0.0             # what pushed it towards their chest, as a share of its weight
    dock_reason: str = ""        # why it last broke off a docking
    operator_off_m: float = 0.0  # where the drone was told that they are, against the truth, in 95% of the time
    notes: list[str] = field(default_factory=list)

    @property
    def returned(self) -> bool:
        """To the place where it took off. With an operator it is eval/missions.py that says so."""
        return self.phase == "done" and self.missed_home_m < 1.0

    def as_dict(self) -> dict[str, Any]:
        return {**asdict(self), "returned": self.returned}


class Mission:
    def __init__(self, scene: Scene, frame: Airframe, plan: Plan) -> None:
        self.scene = scene = in_light(scene, plan.light)
        self.plan, self.frame = plan, frame
        self.rng = np.random.default_rng([scene.seed, plan.noise_seed])
        solids = [*scene.solids, scene.ground()]
        kinds = {"glass": 1, "mirror": 2}
        self.boxes = Boxes(np.array([s.centre for s in solids]), np.array([s.size for s in solids]) / 2, np.array([rotation(s.rpy) for s in solids]),
                           [kinds.get(s.material, 0) for s in solids])
        self.pilot = Pilot(WIDTH, HEIGHT, Camera().hfov, DepthModel().max_range, 1 / STEP_S, self._dock_height(), frame.geometry.outer_width_m,
                           frame.power.battery_wh * 3600, frame.hover_power_w + 1.6)  # and what the first guess has on top
        self.start, self.start_yaw = self._start()
        self.drone = FastDrone(self.start.copy(), self.start_yaw, scene.dust > 0, scene.ambient < 0.15, self.rng, DroneModel(hull_m=frame.geometry.outer_width_m / 2 + 0.005))
        self.battery = Battery(frame, plan.charge, self.rng)
        self.hover_rad_s, self.reserve = frame.hover_speed_rad_s, 1 - frame.power.usable_fraction
        wider = (frame.geometry.outer_width_m - 0.10) / 2  # than the drone that the station's settings are for
        self.commander = Commander(Mapper(MapperConfig.from_dock(self._dock_height())), Scout(ScoutConfig(clearance_m=ScoutConfig.clearance_m + wider)))
        self.camera = Camera(width=WIDTH, height=HEIGHT)
        pixels = pixel_rays(self.camera)
        self.length = np.linalg.norm(pixels, axis=1)
        self.rays = pixels / self.length[:, None]
        self.thermal, self.watcher = ThermalCamera(scene), Watcher(self.commander)
        small = pixel_rays(self.commander.mapper.camera)
        self.scan_rays = small / np.linalg.norm(small, axis=1)[:, None]
        self.air = Airwaves.around(scene, np.random.default_rng([scene.seed, plan.noise_seed, 1]),
                                   ChannelConfig(plan.kbit * 1000, plan.delay_s, loss=plan.loss), everywhere=not plan.radio)
        self.request_id, self.accepted = 0, False
        self.told, self.told_s = "", -math.inf  # the drone's last status
        self.recalled_s: float | None = None
        self.trail: list[np.ndarray] = []
        self.rubble = RubbleFinder(scene) if plan.fault == "blocked" else None
        self.touched_s = self.drawn_s = -math.inf
        self.now = 0.0
        self.out = Outcome(scene.seed, plan)
        self.think_s = 0.0

    def _dock_height(self) -> float:
        return 0.0

    def _start(self) -> tuple[np.ndarray, float]:
        """On the floor below the dock."""
        start = np.array(self.scene.start)
        start[2] += 0.5 - self._below(start + [0, 0, 0.5]) + 0.03
        return start, self.scene.start_yaw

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
            self._radio(now)
            if step % SEE_EVERY == 0:
                self._see(now)
            if self.pilot.phase in ("done", "aborted") or self.battery.charge <= 0.0:
                break
        self._judge(now)
        self._catch_up(now)
        self.out.wall_s = round(time.perf_counter() - started, 1)
        return self.out

    def _fly(self, now: float) -> None:
        self.now = now
        d = self.drone
        below = self._below(d.position)
        on_ground = self._on_ground(below)
        reach = DARK_REACH_M if d.dark and self.pilot.lamp < 0.1 else FLOOR_REACH_M
        flow_works = below <= reach
        d.change_trust(STEP_S)
        reference = self.pilot.update(now, tuple(d.believed), tuple(d.believed_velocity), d.believed_yaw, d.trust, flow_works, on_ground)
        before = d.velocity
        if self.pilot.flying or (self.pilot.landing and not on_ground):
            self._travel(reference, flow_works)
        rising = max(0.2, 1 + float(d.velocity[2] - before[2]) / STEP_S / 9.81)
        turning = self.hover_rad_s * math.sqrt(rising) if self.pilot.flying or not on_ground else 0.0
        self.battery.step(STEP_S, [turning] * 4, self.pilot.lamp)
        if round(now / STEP_S) % round(BATTERY_S / STEP_S) == 0:
            shown = self.battery.reading()
            self.pilot.see_battery(now, shown.voltage * shown.current, shown.charge)
        if not self.trail or np.linalg.norm(d.position - self.trail[-1]) > 0.1:
            self.trail.append(d.position.copy())

    def _on_ground(self, below: float) -> bool:
        return below <= self.drone.model.rest_m + 0.01

    def _travel(self, reference: Reference, flow_works: bool) -> None:
        self.drone.move(STEP_S, self._free_step(self.drone.steer(STEP_S, reference, self.pilot.landing, False)), flow_works)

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
            self._touch()
        return step

    def _touch(self) -> None:
        if self.now - self.touched_s > TOUCH_APART_S:
            self.out.touches += 1
            self.out.notes.append(f"touch at {self.now:.0f} s, {self.pilot.phase}")
        self.touched_s = self.now

    def _fits(self, place: np.ndarray, hull: float) -> bool:
        flat = self.pilot.landing or self.pilot.phase in ("arming", "climbing")
        room = self._room(place)
        # After it has nearly landed, the drone may be closer to something than it can fly. It can always move away from that.
        return room >= (0.025 if flat else hull) or room > self._room(self.drone.position)

    def _room(self, place: np.ndarray) -> float:
        return self.boxes.distance(tuple(place))

    def _below(self, place: np.ndarray) -> float:
        return float(self._ranges(place, np.array([[0.0, 0.0, -1.0]]), 20.0, 0.2)[0])

    def _ranges(self, eye: np.ndarray, look: np.ndarray, most: float, glass_angle: float) -> np.ndarray:
        return self.boxes.ranges(tuple(eye), look, most, glass_angle)

    def _see(self, now: float) -> None:
        d = self.drone
        c, s = math.cos(d.yaw), math.sin(d.yaw)
        turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        eye, look, model = d.position + turn @ np.array(self.camera.mount), self.rays @ turn.T, DepthModel()
        true = self._ranges(eye, look, model.max_range, model.glass_angle)
        depth = corrupt_ranges(self.scene, eye, look, true, model, self.rng) / self.length
        self._seen(depth.astype(np.float32).reshape(HEIGHT, WIDTH))
        flying = self.pilot.flying and self.pilot.phase not in ("arming", "done")
        scan = self.pilot.see(now, depth.astype(np.float32).reshape(HEIGHT, WIDTH), tuple(d.believed), d.believed_yaw, flying, d.trust)
        if scan:
            half = d.believed_yaw / 2
            message = link_pb2.Scan(seq=scan[0], time_s=now, packed=pack(np.frombuffer(scan[1], dtype=np.uint8).reshape(HEIGHT // 2, WIDTH // 2)), drift_m=scan[2])
            message.position.x, message.position.y, message.position.z = d.believed.tolist()
            message.attitude.w, message.attitude.z = math.cos(half), math.sin(half)
            message.own_map.x, message.own_map.y, message.own_map.z = scan[3]
            warm = self.thermal.warm_pixels(d.position, turn, self.scan_rays).reshape(HEIGHT // 2, WIDTH // 2)
            message.warm = to_runs(np.where(one_surface(depth.reshape(HEIGHT, WIDTH)), warm, 0.0))
            self.air.take(message)

    def _seen(self, depth: np.ndarray) -> None:
        """For whoever wants to show the picture to somebody."""

    def _took(self, scan: Scan) -> None:
        """The scan has just gone on the map. The rest is as in station/serve.py."""
        self.watcher.take(scan)
        if self.now - self.drawn_s >= REFRESH_S:
            self.drawn_s = self.now
            self.commander.mapper.refresh()

    def _radio(self, now: float) -> None:
        if self.recalled_s is not None and self.out.obeyed_s < 0 and self.pilot.home_cause != "none":
            self.out.obeyed_s = round(now - self.recalled_s, 2)
        self._tell(now)
        for scan in self.air.exchange(now, self.drone.position, self._hear):
            taken = to_scan(scan, self.commander.mapper.camera)
            self.commander.take(taken)
            self._took(taken)

    def _tell(self, now: float) -> None:
        """The drone's status, at once if something changed, as in link_node.cpp."""
        p, b = self.pilot, self.drone.believed
        news = f"{p.phase} {p.goal_result} {p.home_cause} {p.dock_phase} {self.request_id}"
        if news == self.told and now - self.told_s < STATUS_S:
            return
        self.told, self.told_s = news, now
        status = link_pb2.Status(time_s=now, phase=p.phase, goal_result=p.goal_result, home_cause=p.home_cause, request_id=self.request_id,
                                 accepted=self.accepted, seconds_left=p.seconds_left, way_home_m=p.way_home_m, next_step=p.next_step, yaw=self.drone.believed_yaw,
                                 charge=self.battery.charge, reason=p.reason, dock_phase=p.dock_phase)
        status.position.x, status.position.y, status.position.z = b.tolist()
        self.air.tell(status)

    def _hear(self, request: Request | None, operator: Any = None) -> None:
        """What pilot_node.cpp does with every packet from the station."""
        self.pilot.hear_station(self.now)
        if request is None or request.id <= self.request_id:
            return
        if request.kind is Kind.GO_HOME and self.recalled_s is not None and self.out.recall_s < 0:
            self.out.recall_s = round(self.now - self.recalled_s, 2)
        self._carry_out(request)

    def _station(self, now: float) -> Request | None:
        started = time.perf_counter()
        request = self.commander.step(now, self.air.end.status(now))
        self.think_s = max(self.think_s, time.perf_counter() - started)
        if request:
            self.air.end.ask(request)
        return request

    def _carry_out(self, request: Request) -> None:
        p, kind = self.pilot, request.kind
        if kind is Kind.GO_TO:
            assert request.goal
            self.accepted = p.fly_to(request.goal, request.yaw)
        elif kind is not Kind.HEARTBEAT:
            self.accepted = {Kind.LAUNCH: p.launch, Kind.GO_HOME: p.go_home, Kind.LAND: p.land, Kind.RESUME: p.resume}[kind]()
        self.request_id = request.id

    def _catch_up(self, now: float) -> None:
        """The drone is on the ground and keeps offering what the station does not have yet, as link_node.cpp does.

        A dropout goes on until it is over. A link that failed for good works again once the operator has the drone in their hands.
        """
        until = now + self.air.outbox.goodbye_s
        while self.air.missing and now < until:
            now += STEP_S
            if self.plan.fault == "link" or now > self.out.fault_s + self.plan.dropout_s:
                self.air.cut = False
            self._radio(now)
        self.out.scans, self.out.scans_missing = len(self.air.taken), self.air.missing
        self.commander.mapper.refresh()

    def placed_off(self) -> float:
        """How far the drone is from where it thinks it is on its own map."""
        d = self.drone
        return float(np.linalg.norm(self._as_believed(d.position) - self.pilot.placed(tuple(d.believed))))

    def _go_wrong(self, now: float) -> None:
        plan = self.plan
        if plan.fault == "dropout" and self.out.fault_s >= 0 and now > self.out.fault_s + plan.dropout_s:
            self.out.called_back |= self.air.cut and self.pilot.flying and self.pilot.home_cause == "link_lost"
            self.air.cut = False
        self.out.carried_on |= self.out.called_back and self.pilot.home_cause == "none"
        if not plan.fault or self.out.fault_s >= 0 or self.drone.flown_m < plan.after_m or self.pilot.phase not in ("idle", "going"):
            return
        if plan.fault == "blocked" and not self._block_the_way():
            return
        self.out.fault_s = round(now, 1)
        if plan.fault == "recall":
            self._recall(now)
        elif plan.fault in ("link", "dropout"):
            self.air.cut = True
        elif plan.fault == "battery":
            self.battery.charge = min(self.battery.charge, plan.charge_after)
        elif plan.fault == "vision":
            self.drone.vision_dead, self.drone.trust = True, LOST
        elif plan.fault == "blocked":
            self._recall(now)

    def _recall(self, now: float) -> None:
        self.recalled_s = now
        self.commander.recall()

    def _block_the_way(self) -> bool:
        """Drop rubble into a narrow place on the way back, if there is another way home. Then the drone is recalled."""
        assert self.rubble
        found = self.rubble.find(self.trail, self.start)
        if found is None:
            return False
        self.boxes.add(tuple(found.centre), tuple(found.size / 2))
        self.thermal.put_in_the_way(Solid("rubble", "box", tuple(found.centre), tuple(found.size), "concrete"))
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
        self.air.note(now)
        air, counts = self.air, (self.air.relay.up.counts, self.air.relay.down.counts)
        out.silent_s, out.longest_s = round(air.silent_s, 1), round(air.longest_s, 1)
        out.kbit_s = round(sum(c.bytes_on_air for c in counts) * 8 / 1000 / now, 1)

    def _as_believed(self, place: np.ndarray) -> np.ndarray:
        c, s = math.cos(-self.start_yaw), math.sin(-self.start_yaw)
        x, y, z = place - self.start
        return np.array([c * x - s * y, s * x + c * y, z])
