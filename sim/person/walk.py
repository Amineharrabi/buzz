"""Where the operator's dock is at any time: standing, walking into the building, from room to room, or away.

The whole walk is worked out once and kept as a table, so the same scene, script and seed always give the same walk, and every
part of the simulation can ask for any time in any order.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from sim.person.route import Ground, Need, NoWay, Obstacles, even
from sim.worldgen.scene import Rect, Scene, Vec3

SCRIPTS = ("stand", "follow", "tour", "leave")
DT = 0.01               # seconds between the rows of the table
FINE = 0.02             # metres between the points of a way when its speed is worked out
DOOR_ROOM = 0.5         # metres either side of the door's middle that count as the way in
Place = tuple[float, float]


@dataclass(frozen=True)
class WalkConfig:
    """How a person moves. Amplitudes are from peak to peak unless the comment says otherwise."""

    # The body. Lengths in metres.
    radius_m: float = 0.30              # a person is 0.6 m wide with shoulders, arms and gear (assumed)
    height_m: float = 1.80
    step_over_m: float = 0.25           # higher things are walked around
    behind_m: float = 0.24              # the body's axis is this far behind the dock: 12 cm to the chest and half a chest, see BodyConfig
    ledge_reach_m: tuple[float, float] = (0.09, 0.09)   # the dock sticks out this far to the front and to each side
    ledge_band_m: tuple[float, float] = (-0.08, 0.18)   # and takes up these heights, from the dock pose. The board with the markers ends at 0.175
    wanted_room_m: float = 0.5          # walks this far from walls where it can (assumed)

    # Walking. 0.3 to 1.0 m/s is careful movement, 1.3 m/s a clear corridor (research for M6).
    speed_m_s: float = 1.0
    accel_m_s2: float = 0.8             # (assumed) about one second to get going
    turn_rate_rad_s: float = 1.5        # (assumed) half a turn on the spot in two seconds
    ease_s: float = 0.3                 # (assumed) nobody starts or stops in an instant
    start_s: float = 20.0               # stands this long before setting off
    stops_s: tuple[float, float] = (12.0, 25.0)   # how long a stop of the tour lasts (assumed)
    tour_s: float = 300.0               # after this the tour ends where it is. The drone cannot fly longer
    leave_m: float = 10.0               # how far along the street "leave" goes
    ahead_m: float = 1.5                # free space in front of the chest where the operator stops, so that the drone can come to the dock

    # Movement of the body's centre at each speed: Orendurff 2004, measured at 0.7 and 1.6 m/s, straight in between.
    # Below 0.7 m/s the sideways sway is held, and fades out below 0.3 m/s (assumed).
    sideways_m: tuple[tuple[float, float], ...] = ((0.0, 0.0), (0.3, 0.070), (0.7, 0.070), (1.6, 0.039))
    upwards_m: tuple[tuple[float, float], ...] = ((0.0, 0.0), (0.7, 0.027), (1.6, 0.048))
    steps_hz: tuple[tuple[float, float], ...] = ((0.7, 1.6), (1.6, 2.0))   # sideways at half of that

    # Standing. Estimated from force plate and breastbone accelerometer data (research for M6), not measured for this purpose.
    sway_rms_m: tuple[float, float] = (0.010, 0.006)      # forwards and sideways
    sway_yaw_rms_rad: float = math.radians(0.5)           # (assumed)
    sway_band_hz: tuple[float, float, float] = (0.05, 0.33, 1.0)   # half of the power lies below the middle one
    sway_scale: float = 1.0                               # 0.5 to 1.6 is the range to test
    breath_m: float = 0.003                               # the chest moves forwards. 0.012 at worst
    breath_hz: float = 0.25
    calm_s: float = 0.0                 # so long there is no sway at all. Only for Gazebo, see mover.py
    calm_ends_s: float = 2.0            # and then it comes up over this time (assumed)


@dataclass(frozen=True)
class DockPose:
    """The truth, in the world: the centre of a drone in the dock, and the direction the chest faces."""

    time_s: float
    position: Vec3
    yaw: float
    velocity: Vec3
    standing: bool  # the script says so. Sway goes on


class Wobble:
    """Slow, smooth, endless movement with a given strength: many sine waves with random beats."""

    WAVES = 6  # in each half of the band

    def __init__(self, rms: float, band_hz: tuple[float, float, float], rng: np.random.Generator) -> None:
        low, middle, high = band_hz
        share = (np.arange(self.WAVES) + rng.random(self.WAVES)) / self.WAVES
        beats = np.concatenate([low + (middle - low) * share, middle + (high - middle) * share[::-1]])
        self.size = rms * math.sqrt(1 / self.WAVES)
        self.waves = [(2 * math.pi * f, p) for f, p in zip(beats.tolist(), rng.uniform(0, 2 * math.pi, len(beats)).tolist(), strict=True)]

    def at(self, time_s: float) -> float:
        return self.size * sum(math.sin(beat * time_s + phase) for beat, phase in self.waves)


class Track:
    """The body's axis over time, put together from standing, turning and walking. Rows are x, y, yaw."""

    def __init__(self, start: Place, yaw: float, config: WalkConfig) -> None:
        self.config = config
        self.rows = [np.array([[*start, yaw]])]

    @property
    def last(self) -> np.ndarray:
        return self.rows[-1][-1]

    @property
    def seconds(self) -> float:
        return DT * sum(len(r) for r in self.rows)

    def stand(self, seconds: float) -> None:
        self.rows.append(np.repeat(self.last[None], max(1, round(seconds / DT)), axis=0))

    def turn(self, yaw: float) -> None:
        """Turn on the spot, the short way round."""
        by = math.remainder(yaw - self.last[2], 2 * math.pi)
        steps = math.ceil(abs(by) / self.config.turn_rate_rad_s / DT)
        if steps:
            rows = np.repeat(self.last[None], steps, axis=0)
            rows[:, 2] += by * np.arange(1, steps + 1) / steps
            self.rows.append(rows)

    def walk(self, way: np.ndarray) -> None:
        """Turn towards the way and follow it, slower where it bends."""
        c, path = self.config, even(way, FINE)
        step = np.diff(path, axis=0)
        length = np.linalg.norm(step, axis=1)
        heading = np.unwrap(np.arctan2(step[:, 1], step[:, 0]))
        heading = _soften(heading, round(0.2 / FINE))
        self.turn(float(heading[0]))
        bend = np.abs(np.gradient(heading)) / length if len(heading) > 1 else np.zeros(1)
        fastest = np.minimum(c.speed_m_s, c.turn_rate_rad_s / np.maximum(bend, 1e-6))
        speed = np.concatenate([[0.0], np.minimum(fastest[:-1], fastest[1:]), [0.0]])
        for i in range(1, len(speed)):
            speed[i] = min(speed[i], math.sqrt(speed[i - 1] ** 2 + 2 * c.accel_m_s2 * length[i - 1]))
        for i in range(len(speed) - 2, -1, -1):
            speed[i] = min(speed[i], math.sqrt(speed[i + 1] ** 2 + 2 * c.accel_m_s2 * length[i]))
        when = np.concatenate([[0.0], np.cumsum(2 * length / (speed[:-1] + speed[1:]))])
        at = np.arange(DT, when[-1] + DT, DT)
        turned = self.last[2] + heading - heading[0]
        middle = (when[:-1] + when[1:]) / 2
        self.rows.append(np.stack([np.interp(at, when, path[:, 0]), np.interp(at, when, path[:, 1]), np.interp(at, middle, turned)], axis=1))

    def table(self) -> np.ndarray:
        """All rows, with every start, stop and corner eased."""
        return np.stack([_soften(column, round(self.config.ease_s / DT), times=2) for column in np.vstack(self.rows).T], axis=1)


def _soften(values: np.ndarray, width: int, times: int = 1) -> np.ndarray:
    """Moving average that holds the first and the last value."""
    width = max(1, width) | 1
    for _ in range(times):
        padded = np.pad(values, width // 2, mode="edge")
        total = np.concatenate([[0.0], np.cumsum(padded - values[0])])
        values = values[0] + (total[width:] - total[:-width]) / width
    return values


class Rooms:
    """The ground floor as somebody sees it who wants to stand and walk in it."""

    def __init__(self, scene: Scene, config: WalkConfig) -> None:
        self.scene, self.config = scene, config
        x, y, height = scene.start
        self.start: Place = (x - config.behind_m * math.cos(scene.start_yaw), y - config.behind_m * math.sin(scene.start_yaw))
        solids = scene.solids
        self.body = Obstacles(solids, config.step_over_m, config.height_m)
        self.ledge = Obstacles(solids, height + config.ledge_band_m[0], height + config.ledge_band_m[1])
        self.house = Rect(0.0, 0.0, scene.width, scene.depth)
        reach = config.leave_m + 2.0
        around = Rect(min(-1.0, x - reach), y - 8.0, max(scene.width + 1.0, x + reach), scene.depth + 0.5)
        self.ground = Ground(self.body, around, Need(config.radius_m + 0.02, config.wanted_room_m))
        porch = Rect(x - DOOR_ROOM, y - 1.0, x + DOOR_ROOM, 0.1)
        self.indoors = self.ground.inside(self.house) | self.ground.inside(porch)
        self.outdoors = self.ground.inside(Rect(around.x0, around.y0, around.x1, 0.0))
        self.ways: dict[tuple[Place, Place], np.ndarray] = {}

    def free_ahead(self, axis: Place, yaws: np.ndarray, far: float) -> np.ndarray:
        """How far it is clear in front of the dock at each heading. A drone needs that much to get there."""
        along = np.arange(0.0, far + 0.05, 0.1)
        look = np.stack([np.cos(yaws), np.sin(yaws)], axis=1)
        points = np.array(axis) + look[:, None, :] * (self.config.behind_m + along)[None, :, None]
        clear = self.ledge.room(points.reshape(-1, 2)).reshape(len(yaws), -1) >= 0.2
        return np.where(clear.all(axis=1), far, along[np.argmin(clear, axis=1)])

    def facing(self, axis: Place, yaw: float) -> float:
        """The heading closest to yaw with room for the drone in front. If there is none, the one with the most room."""
        turns = np.array(sorted(np.linspace(-math.pi, math.pi, 25), key=abs))
        ahead = self.free_ahead(axis, yaw + turns, self.config.ahead_m)
        return yaw + float(turns[int(np.argmax(ahead))])

    def places(self) -> list[Place]:
        """One good place to stop in every room on the ground floor that can be reached through the front door."""
        reached, found = self.ground.reached(self.start, self.indoors), []
        for room in (r for r in self.scene.rooms if r.level == 0):
            i, j = np.nonzero(reached & self.ground.inside(room.rect.shrink(self.config.radius_m)))
            if not i.size:
                continue
            spots = np.stack([self.ground.x[i], self.ground.y[j]], axis=1)
            score = np.linalg.norm(spots - room.rect.centre, axis=1) - 2 * self.ground.room[i, j]
            for k in np.argsort(score, kind="stable")[::max(1, len(score) // 40)]:
                spot = (float(spots[k, 0]), float(spots[k, 1]))
                if self.free_ahead(spot, np.linspace(0, 2 * math.pi, 24, endpoint=False), self.config.ahead_m).max() >= self.config.ahead_m:
                    found.append(spot)
                    break
        return found

    def way(self, start: Place, end: Place, outside: bool = False) -> np.ndarray:
        if (start, end) not in self.ways:
            self.ways[start, end] = self.ground.way(start, end, self.outdoors if outside else self.indoors)
        return self.ways[start, end]

    def along_the_street(self, rng: np.random.Generator) -> np.ndarray:
        """Away from the door to one side, whichever comes up, or the other if that is blocked."""
        first = 1 if rng.random() < 0.5 else -1
        reached = self.ground.reached(self.start, self.outdoors)
        for side in (first, -first):
            goal = self.start[0] + side * self.config.leave_m
            i, j = np.nonzero(reached & (np.abs(self.ground.x - goal) < 0.5)[:, None] & (self.ground.room >= self.config.wanted_room_m))
            if i.size:
                k = int(np.argmin(np.hypot(self.ground.x[i] - goal, self.ground.y[j] - self.start[1])))
                return self.way(self.start, (float(self.ground.x[i[k]]), float(self.ground.y[j[k]])), outside=True)
        raise NoWay(f"the street is blocked within {self.config.leave_m:g} m on both sides")


class Walk:
    """One walk through one building."""

    def __init__(self, scene: Scene, script: str, seed: int, config: WalkConfig = WalkConfig(), rooms: Rooms | None = None) -> None:
        if script not in SCRIPTS:
            raise ValueError(f"unknown script {script!r}, there are {', '.join(SCRIPTS)}")
        self.script, self.config, self.height = script, config, scene.start[2]
        self.rooms = rooms or Rooms(scene, config)
        rng = np.random.default_rng([scene.seed, seed, SCRIPTS.index(script)])
        self.stops: list[Place] = []  # where it stands, after the start
        track = Track(self.rooms.start, scene.start_yaw, config)
        try:
            self._follow_script(track, rng)
            self._keep(track.table())
        except NoWay as error:
            raise NoWay(f"building {scene.seed}: the operator cannot {script}: {error}") from None
        c = config
        self.sway = [Wobble(c.sway_scale * rms, c.sway_band_hz, rng) for rms in (*c.sway_rms_m, c.sway_yaw_rms_rad)]
        self.held_s, self.late_s = max(0.0, c.start_s - 1.0), 0.0   # where the script can be stopped, and how much later than planned it goes on

    def wait(self) -> None:
        """Stay at the start, swaying, until told to set off."""
        self.late_s = math.inf

    def set_off(self, time_s: float) -> None:
        """Walk from this moment on, and not at the time that was planned."""
        self.late_s = time_s - self.config.start_s

    def _script_time(self, time_s: float) -> float:
        """How far the script has got. It says to stand still until held_s and a little longer, so nothing jumps while it is stopped there."""
        released = time_s - self.late_s
        return released if released >= self.held_s else min(time_s, self.held_s)

    def _follow_script(self, track: Track, rng: np.random.Generator) -> None:
        c = self.config
        track.stand(c.start_s if self.script != "stand" else 1.0)
        if self.script == "leave":
            track.walk(self.rooms.along_the_street(rng))
            self._stop(track)
        elif self.script in ("follow", "tour"):
            places = self.rooms.places()
            needed = 2 if self.script == "tour" else 1
            if len(places) < needed:
                raise NoWay(f"rooms on the ground floor that can be reached and have room for the drone: {len(places)}, needed: {needed}")
            order = [places[k] for k in rng.permutation(len(places))]
            here = self.rooms.start
            for place in order[:1] if self.script == "follow" else order * math.ceil(c.tour_s / c.stops_s[0]):
                track.walk(self.rooms.way(here, place))
                self._stop(track)
                here = place
                track.stand(float(rng.uniform(*c.stops_s)))
                if track.seconds > c.tour_s:
                    break
        track.stand(2.0)

    def _stop(self, track: Track) -> None:
        x, y, yaw = track.last
        track.turn(self.rooms.facing((x, y), yaw))
        self.stops.append((float(x), float(y)))

    def _keep(self, rows: np.ndarray) -> None:
        """Check the finished walk against the building, and store what every moment needs."""
        self._check(rows[::5])
        c, rate = self.config, np.gradient(rows, DT, axis=0)
        speed = np.hypot(rate[:, 0], rate[:, 1])
        beat = np.interp(speed, *zip(*c.steps_hz, strict=True))
        sideways, upwards = (np.interp(speed, *zip(*size, strict=True)) / 2 for size in (c.sideways_m, c.upwards_m))
        self.track, self.rate = rows.tolist(), rate.tolist()
        self.gait = np.stack([2 * math.pi * DT * np.cumsum(beat), sideways, upwards], axis=1).tolist()
        self.still = ((speed < 1e-3) & (np.abs(rate[:, 2]) < 1e-3)).tolist()

    def _check(self, rows: np.ndarray) -> None:
        c = self.config
        if self.rooms.body.room(rows[:, :2]).min() < c.radius_m - 1e-6:
            raise NoWay("the way is too narrow for a person")
        look = np.stack([np.cos(rows[:, 2]), np.sin(rows[:, 2])], axis=1)
        side = np.stack([-look[:, 1], look[:, 0]], axis=1)
        for across in (-1, 0, 1):
            tip = rows[:, :2] + look * (c.behind_m + c.ledge_reach_m[0]) + side * across * c.ledge_reach_m[1]
            if self.rooms.ledge.room(tip).min() <= 0.0:
                raise NoWay("the dock would hit something on the way")

    @property
    def ends_s(self) -> float:
        """From here on nothing but sway happens."""
        return DT * (len(self.track) - 1) + self.late_s

    def place(self, time_s: float) -> tuple[Vec3, float]:
        """Position and heading of the dock at any time. Smooth, and quick enough to be asked in every step of a simulation."""
        c, time_s = self.config, max(0.0, time_s)
        row = self._script_time(time_s) / DT
        i = min(int(row), len(self.track) - 2)
        f = min(1.0, row - i)
        x, y, yaw = (_between(p, q, u * DT, v * DT, f)
                     for p, q, u, v in zip(self.track[i], self.track[i + 1], self.rate[i], self.rate[i + 1], strict=True))
        beat, sideways, upwards = (p + (q - p) * f for p, q in zip(self.gait[i], self.gait[i + 1], strict=True))
        awake = _ease((time_s - c.calm_s) / c.calm_ends_s) if c.calm_s > 0 else 1.0
        sway_x, sway_y, sway_yaw = (awake * wave.at(time_s) for wave in self.sway)
        ahead = c.behind_m + sway_x + awake * c.breath_m / 2 * math.sin(2 * math.pi * c.breath_hz * time_s)
        left = sway_y + sideways * math.sin(beat / 2)
        cos, sin = math.cos(yaw), math.sin(yaw)
        heading = math.remainder(yaw + sway_yaw, 2 * math.pi)
        return (x + cos * ahead - sin * left, y + sin * ahead + cos * left, self.height + upwards * math.sin(beat)), heading

    def at(self, time_s: float) -> DockPose:
        position, yaw = self.place(time_s)
        before, after = max(0.0, time_s - 1e-3), max(0.0, time_s) + 1e-3
        a, b = self.place(before)[0], self.place(after)[0]
        velocity = tuple((q - p) / (after - before) for p, q in zip(a, b, strict=True))
        return DockPose(time_s, position, yaw, velocity, self.still[min(int(self._script_time(max(0.0, time_s)) / DT), len(self.still) - 1)])  # type: ignore[arg-type]


def _ease(share: float) -> float:
    """From 0 to 1 without a jump in the speed."""
    x = min(1.0, max(0.0, share))
    return x * x * (3 - 2 * x)


def _between(p: float, q: float, u: float, v: float, f: float) -> float:
    """From p to q with the slopes u and v at the ends, so that the speed has no steps either."""
    return p + f * (u + f * (3 * (q - p) - 2 * u - v + f * (2 * (p - q) + u + v)))


def possible_scripts(scene: Scene, seed: int = 0, config: WalkConfig = WalkConfig()) -> list[str]:
    """The scripts that work in a building."""
    rooms, out = Rooms(scene, config), []
    for script in SCRIPTS:
        try:
            Walk(scene, script, seed, config, rooms)
        except NoWay:
            continue
        out.append(script)
    return out
