"""A mission with an operator who wears the dock, walks about, and gets the drone back onto their chest."""

from __future__ import annotations

import math
from collections import deque
from typing import Any

import numpy as np

from sim.airframes.spec import GRAVITY, Airframe
from sim.fastsim.closeup import CloseConfig, CloseUp
from sim.fastsim.drone import Reference
from sim.fastsim.mission import STEP_S, Mission, Plan
from sim.fastsim.wearer import FastOperator, Seen
from sim.person.body import BodyConfig
from sim.worldgen.building import DOCK_HEIGHT
from sim.worldgen.scene import Scene
from station.commander import MEETING, Request
from station.companion import Companion

PICTURE_EVERY = 20         # steps, for the depth picture from the chest
MARKERS_EVERY = 2
SETTLE_S = 0.5             # once the motors have stopped, the drone has come to rest wherever it is after so long


class Together(Mission):
    def __init__(self, scene: Scene, frame: Airframe, plan: Plan) -> None:
        self.wearer = FastOperator(scene, plan.person, plan.noise_seed, np.random.default_rng([scene.seed, plan.noise_seed, 2]),
                                   config=BodyConfig.for_drone(frame.geometry.outer_width_m))
        super().__init__(scene, frame, plan)
        close, rng = CloseConfig(), np.random.default_rng([scene.seed, plan.noise_seed, 4])
        drawn = float(rng.uniform(0.0, close.most_push_of_air))
        self.out.air = round(drawn if plan.air is None else plan.air, 4)
        self.close = CloseUp(frame, self.wearer.config, self.out.air, rng, close)
        self.companion = Companion()
        self.steps = 0
        self.pictures: deque[tuple[int, float, Seen, np.ndarray, float]] = deque()  # of markers, until the drone knows about them
        self.off: list[float] = []
        self.known_s = 0.0                                      # when the drone last heard of the operator before it landed
        self.over = False                                       # it has landed. A radio that works again after that is no help any more
        # The truth for the judge, as the full simulator writes it into truth.csv, operator.csv and events.jsonl.
        self.rows: list[tuple[float, ...]] = []                # time, the drone's place and heading, the dock's place and heading
        self.events: list[tuple[float, str, str]] = []         # time, what the drone was doing, and the part of the docking
        self.struck: np.ndarray | None = None                  # where the drone would be now if the operator had not been in the way

    def _dock_height(self) -> float:
        return DOCK_HEIGHT

    def _start(self) -> tuple[np.ndarray, float]:
        return np.array(self.wearer.pose.position), self.wearer.pose.yaw

    # The world, with somebody in it.

    def _ranges(self, eye: np.ndarray, look: np.ndarray, most: float, glass_angle: float) -> np.ndarray:
        return np.minimum(super()._ranges(eye, look, most, glass_angle), self.wearer.ranges(eye, look, most, glass_angle))

    def _room(self, place: np.ndarray) -> float:
        """The dock itself is left out: whatever happens there is up to CloseUp."""
        return min(super()._room(place), self.wearer.room(place))

    @property
    def _rides(self) -> bool:
        """It has not taken off yet."""
        return not self.pilot.flying and self.drone.flown_m == 0

    def _on_ground(self, below: float) -> bool:
        """PX4 takes a while to notice a landing. In the dock the motors have long stopped by then, so the drone has to notice it by itself."""
        return self._rides or (self.pilot.phase != "docking" and super()._on_ground(below))

    # One step.

    def _fly(self, now: float) -> None:
        self.steps += 1
        if self.pilot.home_cause != "none":
            self.wearer.set_off(now)
        pose = self.wearer.move(now)
        self.air.relay.station_at = np.array(pose.position)
        if self._rides:
            self._carry(np.array(pose.position), pose.yaw)
        super()._fly(now)
        if self.pilot.docked:
            self._creep_on(now, None, True)
        self.wearer.move(now + STEP_S)
        if not self.rows or self.rows[-1][0] < now + STEP_S - 1e-6:  # everything but the short steps
            self._note(now + STEP_S)
        self._look_for_markers(now)
        building = self.boxes if self.steps % PICTURE_EVERY == 0 else None
        self.companion.take(self.wearer.chest(now, self.drone.position, building), self.commander.mapper)

    def _carry(self, place: np.ndarray, yaw: float) -> None:
        """In the dock it moves with the operator, and knows it."""
        d = self.drone
        d.believed = self._as_believed(place)
        d.believed_yaw = math.remainder(yaw - self.start_yaw, 2 * math.pi)
        d.position, d.yaw = place.copy(), yaw

    def _travel(self, reference: Reference, flow_works: bool) -> None:
        if not self.close.near(self.wearer.seat(self.drone.position)):
            self.close.leave()
            super()._travel(reference, flow_works)
            return
        self._creep_on(self.now, reference, flow_works)

    def _creep_on(self, now: float, reference: Reference | None, flow_works: bool, seconds: float = STEP_S) -> None:
        for k in range(1, round(seconds / self.close.config.step_s) + 1):
            self._creep(now + k * self.close.config.step_s, reference, flow_works)

    def _creep(self, time_s: float, reference: Reference | None, flow_works: bool) -> None:
        """One of the short steps close to the dock. Without a reference the motors stand still."""
        d, dt, before = self.drone, self.close.config.step_s, self.wearer.seat(self.drone.position)
        dock = np.array(self.wearer.pose.position)
        if reference is None:
            d.velocity = d.velocity - [0.0, 0.0, GRAVITY * dt]
        else:
            self.close.fly(d, reference, before, self.wearer.pose.yaw, self.pilot.landing)
        pose = self.wearer.move(time_s)
        wanted = self.wearer.seat(d.position + d.velocity * dt)
        there = self.wearer.seat(d.position + self._free_step(d.velocity * dt))
        at, hit = self.close.contact(there, before)
        if np.any(at != there):
            speed = (np.array(pose.position) - dock) / dt
            d.velocity = np.array([speed[0], speed[1], max(0.0, float(d.velocity[2]))])  # whatever it touches takes it along
        self.close.move(d, self.wearer.place(at) - d.position, flow_works)
        if hit:
            self.struck = self.wearer.place(wanted)
        self._note(time_s)

    def _free_step(self, wanted: np.ndarray) -> np.ndarray:
        there = self.drone.position + wanted
        step = super()._free_step(wanted)
        if np.any(step != wanted) and self.wearer.room(there) < self.drone.model.hull_m:
            self.struck = there
        return step

    def _note(self, time_s: float) -> None:
        """For the judge. If the operator stopped the drone, he gets to see where it would be without them: inside their body."""
        pose, news = self.wearer.pose, (self.pilot.phase, self.pilot.dock_phase if self.pilot.phase == "docking" or self.pilot.docked else "")
        place, self.struck = self.drone.position if self.struck is None else self.struck, None
        self.rows.append((time_s, *place, self.drone.yaw, *pose.position, pose.yaw))
        if not self.events or self.events[-1][1:] != news:
            self.events.append((time_s, *news))

    def _look_for_markers(self, now: float) -> None:
        """The picture shows the drone and the dock as they are at the end of this step, which the pilot hears about in the next one."""
        d, late = self.drone, self.wearer.sight.late_steps
        if self.steps % MARKERS_EVERY == 0 and self.pilot.phase in ("following", "docking"):
            seen = self.wearer.markers(d.position, d.yaw, self.close.lean(d.yaw))
            self.pictures += [(self.steps + late, now + STEP_S, each, d.believed.copy(), d.believed_yaw) for each in seen]
        while self.pictures and self.pictures[0][0] <= self.steps:
            _, taken_s, (number, place, facing), believed, yaw = self.pictures.popleft()
            self.pilot.see_marker(taken_s, number, place, facing, tuple(believed), yaw)

    # Both ends of the radio.

    def _station(self, now: float) -> Request | None:
        mapper, status = self.commander.mapper, self.air.end.status(now)
        if status is not None:
            self.companion.hear_drone(status, mapper)
        if (home := self.companion.home()) is not None:
            self.commander.home = home
        end = self.air.end
        end.urgent_operator = status is not None and status.phase in MEETING
        end.operator = self.companion.for_drone(mapper, status.next_step if status else 0)
        return super()._station(now)

    def _hear(self, request: Request | None, operator: Any = None) -> None:
        if operator is not None:
            p, v = operator.position, operator.velocity
            self.pilot.see_operator(operator.time_s, (p.x, p.y, p.z), operator.yaw, (v.x, v.y, v.z), operator.sigma_m, operator.standing)
            for i, step in enumerate(operator.steps):
                self.pilot.see_step(operator.first_step + i, (step.x, step.y, step.z))
            d = self.drone  # seen from the drone, because only that decides whether it finds them
            told = FastTurn(d.yaw - d.believed_yaw).of(np.array([p.x, p.y, p.z]) - d.believed)
            self.known_s = self.known_s if self.over else self.now
            self.off.append(float(np.linalg.norm(told - (np.array(self.wearer.pose.position) - d.position))))
        super()._hear(request, operator)

    def _judge(self, now: float) -> None:
        if self.pilot.docked:
            self._creep_on(now + STEP_S, None, True, SETTLE_S)
        super()._judge(now)
        out, self.over = self.out, True
        out.missed_home_m = round(float(np.linalg.norm(self.wearer.seat(self.drone.position)[:2])), 2)
        out.dock_reason = self.pilot.dock_reason
        out.operator_off_m = round(float(np.percentile(self.off, 95)), 2) if self.off else 0.0


class FastTurn:
    """Around the z axis."""

    def __init__(self, angle: float) -> None:
        self.cos, self.sin = math.cos(angle), math.sin(angle)

    def of(self, v: np.ndarray) -> np.ndarray:
        return np.array([self.cos * v[0] - self.sin * v[1], self.sin * v[0] + self.cos * v[1], v[2]])


def mission(scene: Scene, frame: Airframe, plan: Plan) -> Mission:
    return Together(scene, frame, plan) if plan.person else Mission(scene, frame, plan)
