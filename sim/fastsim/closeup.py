"""The drone within reach of the dock, in steps of 5 ms: how it flies there, the air that pushes it towards the chest, the ledge that carries it and
the guides that push it to the middle.

One step of the rest of the fast tier is 50 ms, and a drone falls through the guides in that time. The numbers and the rules of contact are those of
onboard/buzz_core/test/test_docking.cpp, so both tests of docking fly the same drone. Everything here is in the dock's frame unless it says otherwise.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim.airframes.spec import GRAVITY, Airframe
from sim.fastsim.drone import FastDrone, Reference
from sim.person.body import BodyConfig


@dataclass(frozen=True)
class CloseConfig:
    step_s: float = 0.005
    reach_m: float = 0.4            # from the dock in every direction. The ledge ends after 0.13 m, and a step of 50 ms is at most 0.075 m long
    # How the autopilot flies. Its gains come from the airframe, and these are what the full simulator showed.
    lag_s: float = 0.5              # it follows a setpoint that moves this late
    most_speed: float = 1.5         # m/s
    most_climb: float = 0.7
    most_push: float = 4.0          # m/s^2
    tilt_s: float = 0.1             # until it has tilted
    spin_s: float = 0.03            # and until the propellers turn faster
    turn_s: float = 0.2
    sink_speed: float = 0.4         # while landing
    gust: float = 0.018             # m/s^2. Gives the wobble of the full simulator: 3 mm in half of the time and 7 mm in 95%
    gust_up: float = 1.5            # so much more of it upwards and downwards
    gust_s: float = 0.3
    # What it believes about itself. In the rest of the fast tier every step has an error of its own. That is fine over a metre, but so close to the dock
    # it would look as if the dock had jumped. Really the error goes on the same way for a while.
    slide_s: float = 1.0
    slide_still: float = 0.0007     # m/s, on the spot
    still_speed: float = 0.03       # m/s. Slower than this is hovering
    speed_noise: float = 0.01       # m/s, of the speed it believes
    # The air between the drone and the chest (docs/docking_numbers.md, our estimate).
    air_m: float = 0.07             # it is felt this close to the board
    most_push_of_air: float = 0.05  # of the weight. Drawn for every mission from 0 up to this


class CloseUp:
    """What there is to remember from one short step to the next."""

    def __init__(self, frame: Airframe, body: BodyConfig, air: float, rng: np.random.Generator, config: CloseConfig = CloseConfig()) -> None:
        self.config, self.body, self.control, self.air, self.rng = config, body, frame.control, air, rng
        self.half = body.drone_width_m / 2
        self.slack = (body.seat_m - body.drone_width_m) / 2       # beside a drone in the seat
        self.open = (body.guides_open_m - body.seat_m) / 2        # so much further the guides reach at the top
        self.thrust, self.gust = np.zeros(3), np.zeros(3)         # accelerations in the world, m/s^2
        self.slide = np.zeros(3)                                  # m/s, in the frame of the drone's position
        self.in_guides = True                                     # it starts in the seat

    def near(self, at: np.ndarray) -> bool:
        return bool(np.abs(at).max() < self.config.reach_m)

    def leave(self) -> None:
        """Out of reach. The next time it comes from outside."""
        self.thrust, self.in_guides = np.zeros(3), False

    def fly(self, drone: FastDrone, reference: Reference, at: np.ndarray, facing: float, landing: bool) -> None:
        """Change the drone's speed and heading for one short step. facing: the way the chest looks, in the world."""
        c, p, dt = self.config, self.control, self.config.step_s
        want, along = np.array(reference[0]), np.array(reference[1])
        speed = np.append(p.position_p * (want - drone.believed)[:2] + (1 - c.lag_s * p.position_p) * along[:2], p.height_p * (want - drone.believed)[2])
        if landing:
            speed = np.array([0.0, 0.0, -c.sink_speed])
        speed[:2] *= min(1.0, c.most_speed / max(1e-9, math.hypot(speed[0], speed[1])))
        speed[2] = min(c.most_climb, max(-c.most_climb, speed[2]))
        slip = speed - drone.believed_velocity
        push = np.append(p.velocity_p * slip[:2], min(c.most_push, max(-c.most_push, p.climb_rate_p * slip[2])))
        push[:2] *= min(1.0, c.most_push / max(1e-9, math.hypot(push[0], push[1])))
        turned = drone.yaw - drone.believed_yaw
        cos, sin = math.cos(turned), math.sin(turned)
        push[:2] = cos * push[0] - sin * push[1], sin * push[0] + cos * push[1]
        self.thrust = self.thrust + (push - self.thrust) * [dt / c.tilt_s, dt / c.tilt_s, dt / c.spin_s]
        keep = math.exp(-dt / c.gust_s)
        self.gust = keep * self.gust + math.sqrt(1 - keep**2) * c.gust * self.rng.normal(0, [1.0, 1.0, c.gust_up])
        drone.velocity = drone.velocity + (self.thrust + self.gust) * dt
        if at[0] - self.half - self.body.board_x < c.air_m and abs(at[1]) < self.body.torso_m[1] / 2:
            drone.velocity = drone.velocity - self.air * GRAVITY * dt * np.array([math.cos(facing), math.sin(facing), 0.0])
        turn = min(1.0, max(-1.0, math.remainder(reference[2] - drone.believed_yaw, 2 * math.pi))) * dt / c.turn_s
        drone.yaw, drone.believed_yaw = drone.yaw + turn, math.remainder(drone.believed_yaw + turn, 2 * math.pi)

    def move(self, drone: FastDrone, step: np.ndarray, flow_works: bool) -> None:
        """Take the step, and believe something a little different."""
        c, dt = self.config, self.config.step_s
        keep = math.exp(-dt / c.slide_s)
        size = c.slide_still * math.sqrt(0.5) + drone.drift(flow_works) * math.sqrt(max(0.0, float(np.linalg.norm(drone.velocity)) - c.still_speed))
        self.slide = keep * self.slide + math.sqrt(1 - keep**2) * size * self.rng.normal(size=3)
        drone.move(dt, step, flow_works, self.slide * dt)
        drone.believed_velocity = drone.believed_velocity + self.slide + self.rng.normal(0, c.speed_noise, 3)

    def lean(self, yaw: float) -> float:
        """How far the nose points down, in radians, because the drone tilts to where it is pushed."""
        return float(self.thrust[0] * math.cos(yaw) + self.thrust[1] * math.sin(yaw)) / GRAVITY

    def contact(self, at: np.ndarray, before: np.ndarray) -> tuple[np.ndarray, bool]:
        """Where the dock lets the drone be that wants to go from before to at, and whether it hit the ledge or a guide from outside."""
        body, top, at, hit = self.body, self.body.guides_high_m, at.copy(), False
        if abs(at[1]) < body.board_wide_m / 2 + self.half and -body.drone_height_m < at[2] < body.board_top_m:
            at[0] = max(at[0], body.board_x + self.half)
        if at[2] >= top:
            self.in_guides = False
        reach = body.guides_open_m / 2 + self.half
        if not self.in_guides and abs(at[1]) < reach and at[0] < reach and -body.drone_height_m - body.ledge_thick_m < at[2] < top:
            if before[2] < top:
                at, hit = before.copy(), True                     # from the side, or from below
            elif max(abs(at[1]), abs(at[0])) < self.slack + self.open:
                self.in_guides = True
            else:
                at[2] = top                                       # it stands on the rim
        if self.in_guides:
            room = self.slack + self.open * min(1.0, max(0.0, at[2] / top))
            at = np.array([min(room, max(-room, at[0])), min(room, max(-room, at[1])), max(0.0, at[2])])
        return at, hit
