"""The station: receives the drone's scans, keeps the map up to date, and saves it.

  python -m station.serve --drone 192.168.1.10:5600 --save folder
"""

from __future__ import annotations

import argparse
import json
import resource
import signal
import socket
import threading
import time
from pathlib import Path
from types import FrameType

from station.link import BrokenStream, from_socket, to_scan
from station.mapping.layout import save_layout
from station.mapping.mapper import Mapper

REFRESH_S = 0.5


class Station:
    """Everything the station knows about this flight. Scans it already has are skipped, so a reconnect does no harm."""

    def __init__(self, save: Path | None = None) -> None:
        self.mapper, self.save = Mapper(), save
        self.next_scan = 0
        self.log = (save / "station.jsonl").open("w", encoding="utf-8") if save else None
        self.refreshed_s = 0.0
        self.started_s = time.monotonic()

    def take(self, message: object) -> None:
        kind = message.WhichOneof("what")  # type: ignore[attr-defined]
        if kind != "scan" or message.scan.seq < self.next_scan:  # type: ignore[attr-defined]
            return
        scan = to_scan(message.scan, self.mapper.camera)  # type: ignore[attr-defined]
        self.next_scan = scan.seq + 1
        started = time.perf_counter()
        cells = self.mapper.add(scan)
        added = time.perf_counter()
        redrawn = time.monotonic() - self.refreshed_s >= REFRESH_S
        if redrawn:
            self.mapper.refresh()
            self.refreshed_s = time.monotonic()
        self._note(scan.seq, scan.time_s, cells, added - started, time.perf_counter() - added if redrawn else 0.0)

    def _note(self, seq: int, time_s: float, cells: int, add_s: float, refresh_s: float) -> None:
        if not self.log:
            return
        c, aligner = self.mapper.correction, self.mapper.aligner
        self.log.write(json.dumps({"seq": seq, "time_s": round(time_s, 3), "cells": cells, "add_ms": round(1e3 * add_s, 1),
                                   "refresh_ms": round(1e3 * refresh_s, 1), "version": self.mapper.layout.version,
                                   "yaw": round(c.yaw, 5), "shift": [round(v, 4) for v in c.shift],
                                   "matched": round(aligner.matched, 3) if aligner else 0.0}) + "\n")
        self.log.flush()

    def finish(self) -> None:
        self.mapper.refresh()
        if self.save:
            save_layout(self.mapper.layout, self.save / "map.npz")
            used = resource.getrusage(resource.RUSAGE_SELF)
            (self.save / "station_usage.json").write_text(json.dumps({
                "seconds": round(time.monotonic() - self.started_s, 1), "cpu_s": round(used.ru_utime + used.ru_stime, 1),
                "peak_mb": round(used.ru_maxrss / 1024), "scans": self.mapper.scans}), encoding="utf-8")


def listen(station: Station, host: str, port: int, stop: threading.Event) -> None:
    """Stay connected to the drone, or keep trying."""
    while not stop.is_set():
        try:
            with socket.create_connection((host, port), timeout=2.0) as connection:
                connection.settimeout(1.0)
                for message in from_socket(connection):
                    station.take(message)
                    if stop.is_set():
                        return
        except (OSError, BrokenStream):
            pass
        stop.wait(0.5)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--drone", default="127.0.0.1:5600", help="host:port")
    parser.add_argument("--save", type=Path)
    args = parser.parse_args()
    host, port = args.drone.rsplit(":", 1)
    stop, station = threading.Event(), Station(args.save)

    def quit_(_signal: int, _frame: FrameType | None) -> None:
        stop.set()

    signal.signal(signal.SIGTERM, quit_)
    signal.signal(signal.SIGINT, quit_)
    listen(station, host, int(port), stop)
    station.finish()


if __name__ == "__main__":
    main()
