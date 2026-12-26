"""One page of results with a chart, from the flights of `python buzz.py eval`.

  python -m eval.summary --fast eval/runs/<time>-conditions --runs eval/runs --out docs

Writes docs/results.md and docs/results/conditions.svg. The two tiers of simulation are never mixed: the chart shows the fast one, a table the full one.
"""

from __future__ import annotations

import argparse
import csv
import json
import statistics
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from eval.conditions import AIRFRAMES, CONDITIONS
from eval.coverage import explored
from eval.missions import came_home
from sim.worldgen.metadata import load_scene
from station.mapping.layout import load_layout

RESERVE = 0.20
COLOURS = {"10 cm": "#257de0", "15 cm": "#f47230"}  # the first two of a palette that stays apart for colour-blind readers
INK, SOFT, GRID = "#191919", "#666666", "#e7e7e7"


@dataclass(frozen=True)
class Flown:
    """What counts about one flight, whichever tier it comes from."""

    condition: str
    size: str
    world: int
    home: bool            # landed where it started, or in or beside the dock
    explored: float       # share of the floor it could have reached
    minutes: float
    left: float           # battery at the end, above the reserve
    touches: int
    docked: bool | None = None  # only with an operator


def from_fast(row: dict[str, Any]) -> Flown:
    dock = row.get("dock")
    return Flown(row["condition"], row["size"], row["world"], came_home(row), row["seen_share"], row["seconds"] / 60, row["charge_left"] - RESERVE,
                 row["touches"] + int(bool(dock) and dock["nearest_m"] <= 0), dock["docked"] if dock else None)


def from_full(folder: Path, worlds: Path, condition: str) -> Flown:
    config, result = (json.loads((folder / name).read_text(encoding="utf-8")) for name in ("config.json", "result.json"))
    with (folder / "battery.csv").open(encoding="utf-8") as lines:
        charge = min(float(row["charge"]) for row in csv.DictReader(lines) if row["charge"])
    last = json.loads((folder / "events.jsonl").read_text(encoding="utf-8").splitlines()[-1])
    dock = json.loads((folder / "dock.json").read_text(encoding="utf-8")) if config.get("operator") else None
    share, _ = explored(load_scene(worlds / f"seed_{config['world']:04d}" / "meta.json"), load_layout(folder / "map.npz"))
    home = dock["seated"] if dock else last["phase"] == "done" and result["landed_from_start_m"] < 1.0
    return Flown(condition, "10 cm", config["world"], bool(home), share, result["flight_s"] / 60, charge - RESERVE, int(result["closest_m"] <= 0), dock["docked"] if dock else None)


def newest_full(runs: Path, worlds: Path) -> list[Flown]:
    """The newest flight of every evaluation in the full simulator. Their names are eval-<condition>-<building>."""
    newest = {folder.name.split("-", 2)[2]: folder for folder in sorted(runs.glob("*-eval-*")) if (folder / "result.json").exists()}
    out = []
    for name, folder in sorted(newest.items()):
        condition = name.removeprefix("eval-").rsplit("-", 1)[0].replace("_", " ")
        if condition in CONDITIONS:
            out.append(from_full(folder, worlds, condition))
    return out


def _share(values: Iterable[bool]) -> float:
    found = list(values)
    return sum(found) / len(found)


def _quartiles(values: list[float]) -> tuple[float, float, float]:
    if len(values) < 2:
        return values[0], values[0], values[0]
    low, middle, high = statistics.quantiles(values, n=4, method="inclusive")
    return low, middle, high


Panel = tuple[str, Callable[[Flown], float], float, str]  # title, value, end of the axis, unit
PANELS: list[Panel] = [
    ("Explored, % of the floor", lambda f: 100 * f.explored, 100, "%"),
    ("Flight time, minutes", lambda f: f.minutes, 10, ""),
    ("Battery left above the 20% reserve, %", lambda f: 100 * f.left, 80, "%"),
]


def chart(flown: list[Flown]) -> str:
    """Three panels side by side, one row for each condition: the middle half of the buildings as a line, the median as a dot."""
    left, wide, gap, top, row = 128, 236, 34, 74, 46
    width, height = left + 3 * wide + 2 * gap + 24, top + row * len(CONDITIONS) + 40
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" font-family="system-ui, sans-serif" font-size="12">',
           f'<rect width="{width}" height="{height}" fill="#ffffff"/>']
    for i, size in enumerate(AIRFRAMES):
        x = left + i * 96
        out += [f'<circle cx="{x + 5}" cy="18" r="5" fill="{COLOURS[size]}"/>', f'<text x="{x + 16}" y="22" fill="{INK}">{size} drone</text>']
    out.append(f'<text x="{left + 206}" y="22" fill="{SOFT}">dot: median of 24 buildings, line: the middle half of them</text>')
    bottom = top + row * len(CONDITIONS)
    for p, (title, value, most, unit) in enumerate(PANELS):
        x0 = left + p * (wide + gap)
        out.append(f'<text x="{x0}" y="{top - 24}" fill="{INK}" font-weight="600">{title}</text>')
        for tick in range(5):
            x = x0 + wide * tick / 4
            out += [f'<line x1="{x:.1f}" y1="{top - 8}" x2="{x:.1f}" y2="{bottom}" stroke="{GRID}"/>',
                    f'<text x="{x:.1f}" y="{bottom + 18}" fill="{SOFT}" text-anchor="middle">{most * tick / 4:g}</text>']
        for c, condition in enumerate(CONDITIONS):
            for s, size in enumerate(AIRFRAMES):
                values = [value(f) for f in flown if f.condition == condition and f.size == size]
                if not values:
                    continue
                y = top + row * c + 13 + 18 * s
                low, middle, high = (x0 + wide * min(max(v, 0), most) / most for v in _quartiles(values))
                out += [f'<line x1="{low:.1f}" y1="{y}" x2="{high:.1f}" y2="{y}" stroke="{COLOURS[size]}" stroke-width="2" stroke-linecap="round"/>',
                        f'<circle cx="{middle:.1f}" cy="{y}" r="5" fill="{COLOURS[size]}" stroke="#ffffff" stroke-width="2"/>',
                        f'<text x="{max(high, middle) + 9:.1f}" y="{y + 4}" fill="{INK}">{statistics.median(values):.{1 if most <= 10 else 0}f}{unit}</text>']
    out += [f'<text x="{left - 14}" y="{top + row * c + 26}" fill="{INK}" text-anchor="end">{condition}</text>' for c, condition in enumerate(CONDITIONS)]
    return "\n".join([*out, "</svg>"]) + "\n"


def table(flown: list[Flown], sizes: Iterable[str]) -> list[str]:
    lines = ["| Condition | Drone | Flights | Came home | Explored | Time | Battery left | Reserve kept | Touched something |", "|---|---|---|---|---|---|---|---|---|"]
    for condition in CONDITIONS:
        for size in sizes:
            some = [f for f in flown if f.condition == condition and f.size == size]
            if not some:
                continue
            docked = [f.docked for f in some if f.docked is not None]
            home = f"{sum(f.home for f in some)} of {len(some)}" + (f", {sum(docked)} docked within 2 cm" if docked else "")
            lines.append(f"| {condition} | {size} | {len(some)} | {home} | {100 * statistics.mean(f.explored for f in some):.0f}% | {statistics.mean(f.minutes for f in some):.1f} min | "
                         f"{100 * (statistics.mean(f.left for f in some) + RESERVE):.0f}% | {sum(f.left >= 0 for f in some)} of {len(some)} | {sum(f.touches > 0 for f in some)} of {len(some)} |")
    return lines


def _of(flown: list[Flown], size: str, condition: str | None = None) -> list[Flown]:
    return [f for f in flown if f.size == size and condition in (None, f.condition)]


def page(fast: list[Flown], full: list[Flown], refused: int) -> str:
    small, big = _of(fast, "10 cm"), _of(fast, "15 cm")
    seen = {size: 100 * statistics.mean(f.explored for f in _of(fast, size, "normal")) for size in AIRFRAMES}
    lines = ["# Results", "", "Written by `python buzz.py eval`. Everything here is simulated, no drone has been built.", "",
             f"- **Coming home:** the 10 cm drone came home in {sum(f.home for f in small)} of {len(small)} missions of the fast simulation ({100 * _share(f.home for f in small):.0f}%), "
             f"the 15 cm drone in {sum(f.home for f in big)} of {len(big)} ({100 * _share(f.home for f in big):.0f}%).",
             f"- **Exploring:** with good light and a working radio the 10 cm drone saw {seen['10 cm']:.0f}% of the floor it could reach, the 15 cm drone {seen['15 cm']:.0f}%.",
             f"- **Battery:** the last 20% were touched in {sum(f.left < 0 for f in fast)} of {len(fast)} missions.", "",
             "## Fast simulation, 24 buildings per row", "", "![What the drone explores, how long it flies and what battery is left](results/conditions.svg)", "",
             "The real pilot and station software, on a simplified drone. Its position errors were fitted to flights of the full simulator. Every building was flown under every condition.", "",
             *table(fast, AIRFRAMES), ""]
    if refused:
        lines += [f"In {refused} missions the building has no way for the walking operator, so they were not flown.", ""]
    lines += ["## Full simulation, 10 cm drone", ""]
    lines += ["PX4, Gazebo and rendered cameras with real visual odometry. Few flights, because each one takes minutes.", "", *table(full, ["10 cm"]), ""] if full else ["Not flown yet: `python buzz.py eval --full`.", ""]
    lines += ["## How to read this", "",
              "- *Explored* counts floor that the drone could have reached. The station chooses the goals, so exploring ends where the radio does.",
              "- *Link loss*: the radio fails for good after 15 m of flight. The drone comes home by itself, so it explores less.",
              "- *Moving operator*: they walk into the building while the drone is away, and it is called back after 15 m. *Came home* then means in or beside the dock on their chest.",
              "- *Touched something* counts any contact of the guards with the building or the operator's body.", ""]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--fast", type=Path, required=True, help="folder with conditions.jsonl")
    parser.add_argument("--runs", type=Path, default=Path("eval/runs"))
    parser.add_argument("--worlds", type=Path, default=Path("sim/worlds"))
    parser.add_argument("--out", type=Path, default=Path("docs"))
    args = parser.parse_args()
    rows = [json.loads(line) for line in (args.fast / "conditions.jsonl").read_text(encoding="utf-8").splitlines()]
    fast = [from_fast(row) for row in rows if "refused" not in row]
    (args.out / "results").mkdir(parents=True, exist_ok=True)
    (args.out / "results" / "conditions.svg").write_text(chart(fast), encoding="utf-8", newline="\n")
    (args.out / "results.md").write_text(page(fast, newest_full(args.runs, args.worlds), len(rows) - len(fast)), encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
