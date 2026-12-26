"""Judge a flight through a building from simulator truth: collisions, goals reached, drift, and health of vision."""

from __future__ import annotations

import csv
import json
import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from sim.worldgen.scene import Scene, Solid
from sim.worldgen.voxels import distance_to, half_extent

HULL = np.array([0.10, 0.10, 0.035])  # outer size of the 10 cm airframe
# How far off a goal and a landing may be: so much, or within the 2% drift target after a long way.
GOAL_M, HOME_M, DRIFT_SHARE = 0.3, 0.5, 0.02
MIN_DISTANCE_FOR_DRIFT_M = 3.0
HALF_VIEW_RAD = 0.92            # half the width of the depth camera's picture
MAX_UNSEEN_SHARE = 0.15         # of the distance flown
NO_POSITION = "no position left to hold on"  # what navigator.cpp says when it lands for that reason


@dataclass(frozen=True)
class Drift:
    travelled_m: float
    max_m: float
    end_m: float
    percent: float          # largest error as a share of the distance flown
    end_yaw_deg: float


@dataclass(frozen=True)
class FlightResult:
    passed: bool
    failures: list[str]
    goals: int
    goals_reached: int
    goal_errors_m: list[float]
    closest_m: float
    closest_to: str
    landed_from_start_m: float
    drift: Drift
    flight_s: float
    unseen_percent: float   # share of the distance flown towards somewhere the depth camera was not pointing
    worst_trust: str


def yaw_of(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def _matrices(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
                     np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
                     np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def _hull_points(hull: np.ndarray) -> np.ndarray:
    """A 5 mm grid through the drone, so that not even a thin wire fits between the points."""
    axes = [np.linspace(-side / 2, side / 2, round(side / 0.005) + 1) for side in hull]
    return np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)


def closest_approach(solids: Sequence[Solid], position: np.ndarray, q: np.ndarray, size: np.ndarray = HULL) -> tuple[float, str]:
    """Smallest gap between the drone's hull and anything solid, and what it was. Zero means contact."""
    hull, turn = _hull_points(size), _matrices(q)
    radius = float(np.linalg.norm(size / 2))
    best, name = math.inf, ""
    for solid in solids:
        box = np.linalg.norm(np.maximum(np.abs(position - np.array(solid.centre)) - half_extent(solid), 0), axis=1)
        near = np.flatnonzero(box < min(best, 1.0) + radius)
        if near.size == 0:
            continue
        # The gap is at least the distance from the centre minus the hull radius, so most moments need no closer look.
        centre = distance_to(solid, position[near])
        for i in near[np.argsort(centre)]:
            if float(distance_to(solid, position[i:i + 1])[0]) - radius >= best:
                break
            d = float(distance_to(solid, position[i] + hull @ turn[i].T).min())
            if d < best:
                best, name = d, solid.kind
    return best, name


def measure_drift(truth_t: np.ndarray, truth_p: np.ndarray, truth_yaw: np.ndarray, est_t: np.ndarray, est_p: np.ndarray, est_yaw: np.ndarray) -> Drift:
    """Line both tracks up at their first common moment only, then see how far they part."""
    keep = (est_t >= truth_t[0]) & (est_t <= truth_t[-1])
    est_t, est_p, est_yaw = est_t[keep], est_p[keep], est_yaw[keep]
    true_p = np.stack([np.interp(est_t, truth_t, truth_p[:, k]) for k in range(3)], -1)
    true_yaw = np.interp(est_t, truth_t, np.unwrap(truth_yaw))
    turn = est_yaw[0] - true_yaw[0]
    c, s = math.cos(turn), math.sin(turn)
    aligned = (true_p - true_p[0]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]).T + est_p[0]
    error = np.linalg.norm(est_p - aligned, axis=1)
    travelled = float(np.linalg.norm(np.diff(true_p[::5], axis=0), axis=1).sum())  # half-second steps, so hover jitter does not count
    yaw_error = math.degrees(math.remainder(est_yaw[-1] - true_yaw[-1] - turn, 2 * math.pi))
    percent = 100 * float(error.max()) / travelled if travelled >= MIN_DISTANCE_FOR_DRIFT_M else math.nan
    return Drift(round(travelled, 2), round(float(error.max()), 4), round(float(error[-1]), 4), round(percent, 2), round(yaw_error, 2))


def unseen_share(t: np.ndarray, p: np.ndarray, yaw: np.ndarray) -> float:
    """Share of the level distance flown outside the depth camera's view. A drone that cannot turn scores high."""
    steps = np.arange(t[0], t[-1], 0.5)
    if steps.size < 2:
        return 0.0
    x, y, heading = np.interp(steps, t, p[:, 0]), np.interp(steps, t, p[:, 1]), np.interp(steps, t, np.unwrap(yaw))
    dx, dy = np.diff(x), np.diff(y)
    far = np.hypot(dx, dy)
    off = np.abs(np.angle(np.exp(1j * (np.arctan2(dy, dx) - heading[:-1]))))
    moving = far > 0.05  # slower than 0.1 m/s is hovering
    return float(far[moving & (off > HALF_VIEW_RAD)].sum() / max(far[moving].sum(), 1e-9)) if moving.any() else 0.0


def read_track(path: Path) -> tuple[dict[str, np.ndarray], list[str]]:
    """The onboard log: numeric columns, and the trust column on its own."""
    with path.open(encoding="utf-8") as file:
        rows = [r for r in csv.DictReader(file) if None not in r.values() and None not in r]
    numbers = {k: np.array([float(r[k]) for r in rows]) for k in (rows[0] if rows else {}) if k != "trust"}
    return numbers, [r["trust"] for r in rows]


def read_truth(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    with path.open(encoding="utf-8") as file:
        rows = [[float(v) for v in r] for r in list(csv.reader(file))[1:] if len(r) == 8]
    data = np.array(rows)
    return data[:, 0], data[:, 1:4], data[:, 4:8]


def landed_home(from_start_m: float, travelled_m: float) -> bool:
    """Close enough to the start, given how far the drone flew."""
    return from_start_m <= max(HOME_M, DRIFT_SHARE * travelled_m)


def close_to_goal(error_m: float, way_m: float) -> bool:
    """Close enough to a goal, given how far the drone had flown by then."""
    return error_m <= max(GOAL_M, DRIFT_SHARE * way_m)


def way_flown(t: np.ndarray, p: np.ndarray, start_s: float, end_s: float) -> float:
    """In half-second steps, so hovering does not count."""
    steps = np.arange(start_s, end_s, 0.5)
    places = np.stack([np.interp(steps, t, p[:, k]) for k in range(3)], -1)
    return float(np.linalg.norm(np.diff(places, axis=0), axis=1).sum())


@dataclass(frozen=True)
class Home:
    """Where the drone has to come down, and with which last words it may do so although it did not get what it came for."""

    place: tuple[float, float] | None = None    # in the world, None: where it started
    called: str = "the start"
    within_m: float | None = None               # None: the usual limit, which allows for drift
    excuses: tuple[str, ...] = field(default=())


def judge(folder: Path, scene: Scene | None, goals: list[tuple[float, float, float]], expect_home: bool = True, may_back_out: bool = False, home: Home = Home()) -> FlightResult:
    """Goals are in the drone's frame. They must be reached for real, not only in the drone's opinion."""
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text(encoding="utf-8").splitlines() if line]
    t, p, q = read_truth(folder / "truth.csv")
    track, trust = read_track(folder / "track.csv")
    est_p = np.stack([track["x"], track["y"], track["z"]], -1)
    failures: list[str] = []
    phases = [str(e["phase"]) for e in events]
    reasons = [str(e["reason"]) for e in events if e["reason"]]
    # With nothing left to navigate by, landing on the spot is the right thing to do. Any other early end is a failure.
    landed_blind = not expect_home and phases[-1] == "aborted" and reasons[-1:] == [NO_POSITION]
    excused = phases[-1] == "aborted" and reasons[-1:] != [] and reasons[-1] in home.excuses
    if phases[-1] != "done" and not landed_blind and not excused:
        failures.append(f"the flight ended as {phases[-1]}: {reasons[-1] if reasons else 'no reason logged'}")
    took_off = next((float(e["time_s"]) for e in events if e["phase"] == "climbing"), t[-1])
    airborne = next((float(e["time_s"]) for e in events if e["phase"] == "idle"), t[-1])
    landing = next((float(e["time_s"]) for e in events if e["phase"] == "landing"), t[-1])

    yaw0 = float(yaw_of(q[:1])[0])
    c, s = math.cos(yaw0), math.sin(yaw0)
    reached_at = [float(e["time_s"]) for before, e in zip(events, events[1:]) if e["goal"] == "reached" and before["goal"] != "reached"]
    errors, off = [], []
    for goal, when in zip(goals, reached_at):
        want = p[0] + np.array([c * goal[0] - s * goal[1], s * goal[0] + c * goal[1], goal[2]])
        here = np.array([np.interp(when, t, p[:, k]) for k in range(3)])
        errors.append(round(float(np.linalg.norm(here - want)), 3))
        if not close_to_goal(errors[-1], way_flown(t, p, took_off, when)):
            off.append(errors[-1])
    if len(reached_at) < len(goals):
        failures.append(f"reached only {len(reached_at)} of {len(goals)} goals")
    if off:
        failures.append(f"stopped {max(off):.2f} m from a goal")

    flying = (t >= airborne) & (t <= landing)
    closest, what = closest_approach(scene.solids, p[flying][::2], q[flying][::2]) if scene and flying.any() else (math.inf, "")
    if closest <= 0.001:
        failures.append(f"touched a {what}")
    unseen = unseen_share(t[flying], p[flying], yaw_of(q[flying])) if flying.any() else 0.0
    if unseen > MAX_UNSEEN_SHARE and not may_back_out:
        failures.append(f"flew {100 * unseen:.0f}% of the way without looking there")
    in_air = track["time_s"] >= took_off
    drift = measure_drift(t, p, yaw_of(q), track["time_s"][in_air], est_p[in_air], track["yaw"][in_air])
    from_start = float(np.linalg.norm(p[-1, :2] - (p[0, :2] if home.place is None else np.array(home.place))))
    if expect_home and not (landed_home(from_start, drift.travelled_m) if home.within_m is None else from_start <= home.within_m):
        failures.append(f"landed {from_start:.2f} m from {home.called}")
    seen = {x for x, airborne_now in zip(trust, track["time_s"] >= airborne) if airborne_now}
    worst = next((x for x in ("lost", "shaky", "good") if x in seen), "none")
    result = FlightResult(not failures, failures, len(goals), len(reached_at), errors, round(closest, 3), what, round(from_start, 3),
                          drift, round(landing - took_off, 1), round(100 * unseen, 1), worst)
    (folder / "result.json").write_text(json.dumps(asdict(result), indent=2), encoding="utf-8")
    return result


def detection_delay(folder: Path) -> float:
    """Seconds from the moment the cameras failed until the pilot stopped trusting vision. NaN if it never did."""
    fault = json.loads((folder / "faults.jsonl").read_text(encoding="utf-8").splitlines()[0])
    track, trust = read_track(folder / "track.csv")
    noticed = [when for when, x in zip(track["time_s"], trust) if when >= fault["time_s"] and x != "good"]
    return round(noticed[0] - float(fault["time_s"]), 2) if noticed else math.nan
