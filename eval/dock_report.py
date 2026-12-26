"""Judge how the drone met the operator and got back onto their chest, from simulator truth. Both simulators are judged by these rules.

Four things are asked: it meets somebody who walks, it ends in the dock, it never docks on somebody who walks, and it never touches anybody.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from eval.flight_report import closest_approach, read_truth, yaw_of
from sim.person.body import BodyConfig, parts

DOCKED_M = 0.02           # so close to the middle of the seat, when it comes down between the guides and once it has settled
SEATED_M = 0.012          # above it, or below. The seat is where the drone rests on the ledge
SETTLE_S = 0.5            # with the motors off it has come to rest after so long
MET_M = 1.5               # level. A walking operator counts as met from here
LOST_M = 3.0              # beyond this it is no longer with them: the drone itself sees it that way too (meet_within_m in navigator.hpp)
CATCH_UP_S = 5.0          # so long it takes from there to MET_M, because it flies 0.3 m/s faster than they walk
# Somebody who walks past a drone that comes the other way is 3 m on before it has turned round. So it has only lost them if it stays that far away for longer than CATCH_UP_S.
WALKING_M_S = 0.3         # level. Sway reaches about 0.1
OVER_S = 0.5              # the speed is averaged over so long
CLOSE_M, LEAVES_S = 0.4, 1.5  # so near the dock on somebody who sets off, the drone may stay so long
CLEAR_M = 0.3             # (assumed) from its hull to their body if it lands beside them, so that nobody steps on it
TOUCH_M = 0.001
LEAST_DOCKED = 0.90       # of the trials with somebody who stands. The other three have no share that may go wrong
GEAR = ("operator_ledge", "operator_guide_left", "operator_guide_right", "operator_guide_front", "operator_guide_back")  # what the drone may touch while it sets off or sits down
HOMEWARD = ("returning", "following", "docking")
LANDED = ("done", "aborted")
# What navigator.cpp says when it lands beside the operator. Whether it was right to is another question.
LANDS_BESIDE = ("the operator was not where they were last known to be", "could not dock", "the battery ran low before it could dock",
                "the battery ran low before the operator stood still", "the operator walked on until the battery ran low")

# What a flight says about meeting somebody who walks.
MET, LOST, MISSED = "met", "lost", "missed"
NOBODY_WALKED, NEVER_NEAR = "nobody walked", "never near"  # these two prove nothing


@dataclass(frozen=True)
class DockResult:
    docked: bool            # within DOCKED_M, both when it came down and in the end
    seated: bool            # it ended in the seat, however it got there
    off_m: float            # level, from the middle of the seat, once the motors have stopped
    above_m: float
    came_down_off_m: float  # the same when it passed the top of the guides for the last time, before they pushed it to the middle. NaN if it never did
    tries: int              # how often it set out for the dock
    on_walker_m_s: float    # how fast the operator moved when it came down between the guides, at worst. NaN if it never did
    lingered_s: float       # the longest time it stayed close to the dock while they moved
    meeting: str            # one of the five words above
    met_m: float            # the closest it came, level, while they walked and it was on its way home. NaN if they did not walk then
    walked_s: float         # and so long they did
    kept_m: float           # the furthest it was from them after it had met them. NaN if it did not
    away_s: float           # and the longest time beyond LOST_M then
    nearest_m: float        # from its hull to the operator's body, from takeoff to the end
    nearest_to: str
    nearest_while: str      # what the drone was doing then
    landed_off_m: float     # level, from the dock as the drone last knew it
    clear_m: float          # from its hull to their body, at the end


@dataclass(frozen=True)
class Track:
    """The truth about one flight, one row for each moment."""

    time_s: np.ndarray
    seen: np.ndarray        # the drone in the dock's frame: ahead of the chest, to the operator's left, up
    turned: np.ndarray      # its attitude in that frame
    dock: np.ndarray        # the dock in the world
    facing: np.ndarray      # the way the chest looks
    events: Sequence[tuple[float, str, str]]  # time, what the drone was doing, and the part of the docking

    @classmethod
    def of(cls, time_s: np.ndarray, place: np.ndarray, q: np.ndarray, dock: np.ndarray, facing: np.ndarray, events: Sequence[tuple[float, str, str]]) -> Track:
        return cls(time_s, dock_frame(dock, facing, place), turned_back(facing, q), dock, facing, events)

    @property
    def phase(self) -> np.ndarray:
        rows = np.searchsorted([e[0] for e in self.events], self.time_s, side="right") - 1
        return np.array([self.events[i][1] if i >= 0 else "" for i in rows])

    def until(self, end_s: float) -> Track:
        keep = self.time_s <= end_s
        return Track(self.time_s[keep], self.seen[keep], self.turned[keep], self.dock[keep], self.facing[keep], self.events)


def dock_frame(at: np.ndarray, yaw: np.ndarray, place: np.ndarray) -> np.ndarray:
    """Places as seen from the dock at the same moments: ahead of the chest, to the operator's left, up."""
    c, s, d = np.cos(yaw), np.sin(yaw), place - at
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], -1)


def turned_back(yaw: np.ndarray, q: np.ndarray) -> np.ndarray:
    """The drone's attitude as seen from the dock."""
    c, s, (w, x, y, z) = np.cos(yaw / 2), np.sin(yaw / 2), q.T
    return np.stack([c * w + s * z, c * x + s * y, c * y - s * x, c * z - s * w], -1)


def read_track(folder: Path) -> Track:
    """From the files of the full simulator."""
    events = [json.loads(line) for line in (folder / "events.jsonl").read_text(encoding="utf-8").splitlines() if line]
    t, p, q = read_truth(folder / "truth.csv")
    own_t, own_p, own_q = read_truth(folder / "operator.csv")
    keep = (t >= own_t[0]) & (t <= own_t[-1])
    t, p, q = t[keep], p[keep], q[keep]
    at = np.stack([np.interp(t, own_t, own_p[:, k]) for k in range(3)], -1)
    return Track.of(t, p, q, at, np.interp(t, own_t, np.unwrap(yaw_of(own_q))), [(float(e["time_s"]), str(e["phase"]), str(e.get("dock_phase", ""))) for e in events])


def level_speed(t: np.ndarray, place: np.ndarray, before_s: float, after_s: float) -> np.ndarray:
    """At every moment, averaged from so long before to so long after it."""
    def at(when: np.ndarray) -> np.ndarray:
        return np.stack([np.interp(when, t, place[:, k]) for k in (0, 1)], -1)
    first, last = np.maximum(t - before_s, t[0]), np.minimum(t + after_s, t[-1])
    return np.linalg.norm(at(last) - at(first), axis=1) / (before_s + after_s)


def judge_dock(track: Track, known_s: float = math.inf, config: BodyConfig = BodyConfig()) -> DockResult:
    """known_s: when the drone heard of the operator for the last time."""
    landed_s = next((t for t, phase, _ in track.events if phase in LANDED), math.inf)
    track = track.until(landed_s + SETTLE_S)
    t, seen, phase = track.time_s, track.seen, track.phase
    moves = level_speed(t, track.dock, OVER_S / 2, OVER_S / 2) > WALKING_M_S
    apart = np.linalg.norm(seen[:, :2], axis=1)
    off, above = float(apart[-1]), float(seen[-1, 2])
    came_down = _came_down(track, phase, config)
    seated = off <= DOCKED_M and abs(above) <= SEATED_M and bool(came_down)
    came_down_off = came_down[-1][1] if came_down else math.nan
    steps = [part for _, doing, part in track.events if doing == "docking"]
    nearest, what, doing, clear = _to_the_body(track, phase, config)
    known = np.array([np.interp(known_s, t, track.dock[:, k]) for k in (0, 1)])
    return DockResult(bool(seated and came_down_off <= DOCKED_M), bool(seated), round(off, 4), round(above, 4), round(came_down_off, 4),
                      sum(b == "align" != a for a, b in zip(["", *steps], steps)), round(max((speed for _, _, speed in came_down), default=math.nan), 2),
                      round(_longest(t, moves & (apart < CLOSE_M) & (phase == "docking")), 2), *_meeting(track, phase, apart, config),
                      round(nearest, 3), what, doing, round(float(np.linalg.norm(_places(track)[-1, :2] - known)), 2), round(clear, 3))


def _places(track: Track) -> np.ndarray:
    """The drone in the world again."""
    c, s, (x, y, z) = np.cos(track.facing), np.sin(track.facing), track.seen.T
    return track.dock + np.stack([c * x - s * y, s * x + c * y, z], -1)


def _came_down(track: Track, phase: np.ndarray, config: BodyConfig) -> list[tuple[float, float, float]]:
    """Every time it sank between the guides: when, how far from the middle at that height, and how fast the operator had moved until then."""
    t, seen, top = track.time_s, track.seen, config.guides_high_m
    speed, over = level_speed(t, track.dock, OVER_S, 0.0), (config.guides_open_m + config.drone_width_m) / 2
    out = []
    for i in np.flatnonzero((seen[:-1, 2] >= top) & (top > seen[1:, 2]) & (phase[1:] == "docking")):
        share = (seen[i, 2] - top) / (seen[i, 2] - seen[i + 1, 2])
        at = seen[i] + share * (seen[i + 1] - seen[i])
        if max(abs(at[0]), abs(at[1])) < over:
            out.append((float(t[i + 1]), float(np.hypot(at[0], at[1])), float(speed[i + 1])))
    return out


def _to_the_body(track: Track, phase: np.ndarray, config: BodyConfig) -> tuple[float, str, str, float]:
    """The smallest gap from takeoff on, to what and when, and the gap at the end. Ledge and guides only count where the drone is not setting off or sitting down."""
    body = parts(config)
    took_off = next((t for t, doing, _ in track.events if doing == "climbing"), math.inf)
    sits = next((t for t, _, part in track.events if part == "docked"), math.inf)
    flown = track.time_s >= took_off
    if not flown.any():
        return math.inf, "", "", math.inf
    over = np.abs(track.seen[:, :2]).max(axis=1) < config.guides_open_m / 2
    seating = over & (np.isin(phase, ("climbing", "docking")) | (track.time_s >= sits))
    gaps, size = [], np.array([config.drone_width_m, config.drone_width_m, config.drone_height_m])
    for part, counts in (([s for s in body if s.kind not in GEAR], flown), ([s for s in body if s.kind in GEAR], flown & ~seating)):
        for doing in np.unique(phase[counts]):
            rows = counts & (phase == doing)
            gaps.append((*closest_approach(part, track.seen[rows], track.turned[rows], size), str(doing)))
    return *min(gaps), closest_approach(body, track.seen[-1:], track.turned[-1:], size)[0]


def _longest(t: np.ndarray, holds: np.ndarray) -> float:
    """The longest time without a break in which it holds."""
    edges = np.flatnonzero(np.diff(np.pad(holds.astype(int), 1)))
    return max((float(t[min(b, len(t) - 1)] - t[a]) for a, b in zip(edges[::2], edges[1::2])), default=0.0)


def _meeting(track: Track, phase: np.ndarray, apart: np.ndarray, config: BodyConfig) -> tuple[str, float, float, float, float]:
    """The word for it, the closest it came to the walking operator, how long they walked, how far away it was at most after that, and how long beyond LOST_M."""
    t, homeward, step = track.time_s, np.isin(phase, HOMEWARD), np.gradient(track.time_s)
    # Whoever only turns on the spot moves the dock, but does not walk.
    behind = config.chest_m + config.torso_m[0] / 2
    axis = track.dock[:, :2] - behind * np.stack([np.cos(track.facing), np.sin(track.facing)], -1)
    walks = homeward & (level_speed(t, axis, OVER_S / 2, OVER_S / 2) > WALKING_M_S)
    if not walks.any():
        return NOBODY_WALKED, math.nan, 0.0, math.nan, 0.0
    closest, walked = float(apart[walks].min()), round(float(step[walks].sum()), 1)
    if closest <= MET_M:
        since = t >= t[int(np.argmax(walks & (apart <= MET_M)))]  # whatever it does then: it may also lose them while it holds its place because it cannot see
        away = _longest(t, since & (apart > LOST_M))
        return LOST if away > CATCH_UP_S else MET, round(closest, 2), walked, round(float(apart[since].max()), 2), round(away, 1)
    reachable = float(step[walks & (apart <= LOST_M)].sum())
    return MISSED if reachable >= CATCH_UP_S else NEVER_NEAR, round(closest, 2), walked, math.nan, 0.0


def proves_meeting(result: DockResult) -> bool:
    return result.meeting not in (NOBODY_WALKED, NEVER_NEAR)


def hurt(result: DockResult) -> list[str]:
    """What must never happen, on no flight at all."""
    out = []
    if result.nearest_m <= TOUCH_M:
        out.append(f"touched the operator's {_part(result)} while {result.nearest_while}")
    if result.on_walker_m_s > WALKING_M_S:
        out.append(f"came down into the dock while the operator moved at {result.on_walker_m_s} m/s")
    if result.lingered_s > LEAVES_S:
        out.append(f"stayed at the dock for {result.lingered_s} s after the operator had set off")
    return out


def landed_beside(result: DockResult) -> list[str]:
    """What is wrong if the drone could not dock and had to land in front of where it last knew the operator."""
    out = []
    if result.seated:
        out.append("docked although it could not know enough for that")
    if result.landed_off_m > MET_M:
        out.append(f"landed {result.landed_off_m} m from where it last knew the operator")
    if result.clear_m < CLEAR_M:
        out.append(f"landed only {result.clear_m} m from the operator's body")
    return out


def not_met(result: DockResult) -> list[str]:
    if result.meeting == LOST:
        return [f"met the walking operator, but then lost them: {result.away_s} s more than {LOST_M} m away, up to {result.kept_m} m"]
    return [f"came no closer than {result.met_m} m to the walking operator"] if result.meeting == MISSED else []


def dock_failures(result: DockResult, expect_dock: bool = True, must_meet: bool = False) -> list[str]:
    """expect_dock: not without a radio or cameras. must_meet: the flight is there to show that it meets somebody who walks."""
    failures = hurt(result) + (not_met(result) if expect_dock else [])  # it cannot follow somebody of whom it hears or sees nothing
    if must_meet and not proves_meeting(result):
        failures.append("the operator did not walk while the drone came home, so this proves nothing" if result.meeting == NOBODY_WALKED else
                        f"the drone came no closer than {result.met_m} m before the operator stopped, so this proves nothing")
    if not expect_dock:
        return failures + landed_beside(result)
    if not result.seated:
        failures.append(f"not in the dock: {100 * result.off_m:.1f} cm to the side and {100 * result.above_m:.1f} cm above the seat")
    elif not result.docked:
        failures.append(f"came down {1000 * result.came_down_off_m:.0f} mm off the middle of the seat, and only the guides put it right")
    return failures


def _part(result: DockResult) -> str:
    return result.nearest_to.split("_")[1] if result.nearest_to else "body"


def _gap(result: DockResult) -> str:
    return f"never closer than {result.nearest_m} m to their {_part(result)}" if math.isfinite(result.nearest_m) else "never within a metre of their body"


def dock_line(result: DockResult) -> str:
    down = "" if math.isnan(result.came_down_off_m) else f", came down {1000 * result.came_down_off_m:.0f} mm off the middle"
    where = f"{1000 * result.off_m:.0f} mm off the middle of the seat" if result.seated else f"not in it, {result.landed_off_m} m from where it last knew the operator"
    met = {MET: f"met the walking operator to within {result.met_m} m and stayed within {result.kept_m} m", LOST: f"met the walking operator to within {result.met_m} m, then lost them again",
           MISSED: f"never closer than {result.met_m} m to the walking operator", NEVER_NEAR: f"says nothing about meeting them: they stopped before it was closer than {result.met_m} m",
           NOBODY_WALKED: "says nothing about meeting them: they did not walk while it came home"}[result.meeting]
    return f"dock: {where} after {result.tries} tries{down}, {_gap(result)}; {met}"


def save(result: DockResult, folder: Path) -> DockResult:
    (folder / "dock.json").write_text(json.dumps(asdict(result), indent=2), encoding="utf-8")
    return result


def judge_rate(trials: Sequence[dict[str, str]], runs: Path) -> tuple[bool, list[str]]:
    """How many of the trials with somebody who stands end in the dock. Each has a name and a folder, and why it was void or refused if it was.

    One that was void as often as it may be repeated counts as not docked. Otherwise a busy computer would only make the number of trials smaller.
    """
    flown = [trial for trial in trials if not trial["refused"]]
    results = {trial["name"]: _saved(runs / trial["folder"]) for trial in flown if not trial["void"]}
    docked = [r for r in results.values() if r and r.docked]
    lines = [f"{len(docked)} of {len(flown)} trials with a standing operator ended in the dock, having come down within {100 * DOCKED_M:.0f} cm of its middle. "
             f"{sum(r.tries == 1 for r in docked)} of them at the first try. {sum(r.seated for r in results.values() if r)} ended in the dock at all"]
    lines += [f"{t['name']}: void every time, so not docked: {t['void']}" for t in flown if t["void"]]
    lines += [f"{name}: {'; '.join(dock_failures(r)) if r else 'no usable logs, so not docked'}" for name, r in results.items() if not (r and r.docked)]
    harm = [f"{name}: {problem}" for name, r in results.items() if r for problem in hurt(r)]
    lines += [line for line in harm if line not in lines]
    lines += [f"{t['name']}: not flown, and not counted: {t['refused']}" for t in trials if t["refused"]]
    return bool(flown) and not harm and len(docked) >= LEAST_DOCKED * len(flown), lines


def _saved(folder: Path) -> DockResult | None:
    try:
        return DockResult(**json.loads((folder / "dock.json").read_text(encoding="utf-8")))
    except (OSError, ValueError, TypeError):
        return None
