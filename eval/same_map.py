"""Did the station end up with the map it would have drawn without any trouble on the radio?

  python -m eval.same_map eval/runs/20261224-040921-scout-08

Draws the map again from everything the drone recorded on board, link.bin, and compares it with the station's, map.npz.
Runs in the station's container. Writes and prints {"scans": ..., "arrived": ..., "cells_different": ...}.
"""

from __future__ import annotations

import argparse
import json
from collections.abc import Iterable
from pathlib import Path
from typing import Any

import numpy as np

from station.link import from_file, to_scan
from station.mapping.layout import Layout, load_layout
from station.mapping.mapper import Mapper, MapperConfig


def cells_different(a: Layout, b: Layout) -> int:
    """Over all storeys. A storey that only one of them has counts in full."""
    left, right = sorted(a.storeys, key=lambda s: s.floor_z), sorted(b.storeys, key=lambda s: s.floor_z)
    if [s.floor_z for s in left] != [s.floor_z for s in right]:
        return int(sum(np.count_nonzero(s.cells) for s in [*left, *right]))
    return sum(int(np.count_nonzero(x.cells != y.cells)) for x, y in zip(left, right, strict=True))


def draw(scans: Iterable[Any], config: MapperConfig | None = None) -> Mapper:
    """The map of all these scans, in the order they were taken."""
    mapper = Mapper(config)
    for scan in scans:
        mapper.add(to_scan(scan, mapper.camera))
    mapper.refresh()
    return mapper


def compare(run: Path) -> dict[str, int]:
    settings = run / "config.json"
    flown = json.loads(settings.read_text(encoding="utf-8")) if settings.exists() else {}
    config = MapperConfig.from_dock(flown["dock_height_m"] if flown.get("operator") else 0.0)
    mapper = draw((m.scan for m in from_file(run / "link.bin") if m.WhichOneof("what") == "scan"), config)
    arrived = json.loads((run / "station_usage.json").read_text(encoding="utf-8"))["scans"]
    return {"scans": mapper.scans, "arrived": arrived, "cells_different": cells_different(mapper.layout, load_layout(run / "map.npz"))}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    run = parser.parse_args().run
    result = json.dumps(compare(run))
    (run / "same_map.json").write_text(result, encoding="utf-8")
    print(result)


if __name__ == "__main__":
    main()
