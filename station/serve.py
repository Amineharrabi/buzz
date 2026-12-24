"""The station: receives the drone's scans, keeps the map up to date, sends the drone exploring, and saves the map.

  python -m station.serve --drone 192.168.1.10:5600 --save folder [--scout]
"""

from __future__ import annotations

import argparse
import json
import queue
import resource
import signal
import socket
import threading
import time
from pathlib import Path
from types import FrameType
from typing import Any

from station.commander import Commander, Request
from station.link import HEARTBEAT, BrokenStream, from_socket, pack, to_scan
from station.mapping.layout import save_layout
from station.mapping.mapper import Mapper

REFRESH_S = 0.5
THINK_S = 0.1
HEARTBEAT_S = 0.5


class Station:
    """Everything the station knows about this flight. Scans it already has are skipped, so a reconnect does no harm."""

    def __init__(self, save: Path | None = None, recall_after_s: float | None = None) -> None:
        self.commander, self.save = Commander(Mapper()), save
        self.next_scan = 0
        self.status: Any = None
        self.log = (save / "station.jsonl").open("w", encoding="utf-8") if save else None
        self.requests = (save / "requests.jsonl").open("w", encoding="utf-8") if save else None
        self.refreshed_s = 0.0
        self.started_s = time.monotonic()
        self.recall_after_s, self.left_s = recall_after_s, None

    @property
    def mapper(self) -> Mapper:
        return self.commander.mapper

    def take(self, message: Any) -> None:
        kind = message.WhichOneof("what")
        if kind == "status":
            self.status = message.status
        elif kind == "scan" and message.scan.seq >= self.next_scan:
            self._take_scan(message.scan)

    def _take_scan(self, message: Any) -> None:
        scan = to_scan(message, self.mapper.camera)
        self.next_scan = scan.seq + 1
        started = time.perf_counter()
        cells = self.commander.take(scan)
        added = time.perf_counter()
        redrawn = time.monotonic() - self.refreshed_s >= REFRESH_S
        if redrawn:
            self.mapper.refresh()
            self.refreshed_s = time.monotonic()
        self._note(scan.seq, scan.time_s, cells, added - started, time.perf_counter() - added if redrawn else 0.0)

    def think(self, now_s: float) -> Request | None:
        """What to ask the drone for now, if anything."""
        self._recall_in_time(now_s)
        started = time.perf_counter()
        request = self.commander.step(now_s, self.status)
        if request and self.requests:
            view = self.commander.scout.goal
            self.requests.write(json.dumps({
                "time_s": round(self.status.time_s, 2), "id": request.id, "kind": request.kind.name.lower(), "goal": request.goal, "yaw": request.yaw,
                "gain_m3": round(view.gain_m3, 1) if view and request.goal else None, "think_ms": round(1e3 * (time.perf_counter() - started), 1),
                "outcome": self.commander.outcome}) + "\n")
            self.requests.flush()
        return request

    def _recall_in_time(self, now_s: float) -> None:
        """For tests: the operator changes their mind some time after the first goal."""
        if self.recall_after_s is None or not self.commander.goals:
            return
        self.left_s = self.left_s or now_s
        if now_s - self.left_s >= self.recall_after_s:
            self.recall_after_s = None
            self.commander.recall()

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
                "peak_mb": round(used.ru_maxrss / 1024), "scans": self.mapper.scans, "goals": self.commander.goals,
                "outcome": self.commander.outcome}), encoding="utf-8")


def _receive(connection: socket.socket, inbox: queue.Queue[Any], gone: threading.Event) -> None:
    try:
        for message in from_socket(connection):
            inbox.put(message)
    except (OSError, BrokenStream):
        pass
    gone.set()


def talk(station: Station, connection: socket.socket, stop: threading.Event) -> None:
    """Until the drone is gone. Receiving has its own thread, so a slow map update never delays the reading."""
    inbox: queue.Queue[Any] = queue.Queue()
    gone = threading.Event()
    threading.Thread(target=_receive, args=(connection, inbox, gone), daemon=True).start()

    def send(message: bytes) -> None:
        try:
            if not gone.is_set():
                connection.sendall(message)
        except OSError:
            gone.set()  # what has already arrived still counts

    beat_s = thought_s = 0.0
    while not stop.is_set() and not (gone.is_set() and inbox.empty()):
        try:
            station.take(inbox.get(timeout=0.05))
        except queue.Empty:
            pass
        now = time.monotonic()
        if now - beat_s >= HEARTBEAT_S:
            beat_s = now
            send(HEARTBEAT)
        if now - thought_s >= THINK_S and inbox.qsize() < 5 and not gone.is_set():  # first catch up, then decide
            thought_s = now
            if request := station.think(now):
                send(pack(request))


def listen(station: Station, host: str, port: int, stop: threading.Event) -> None:
    """Stay connected to the drone, or keep trying."""
    while not stop.is_set():
        try:
            with socket.create_connection((host, port), timeout=2.0) as connection:
                connection.settimeout(3.0)
                talk(station, connection, stop)
                connection.shutdown(socket.SHUT_RDWR)
        except (OSError, BrokenStream):
            pass
        station.status = None  # whatever it said last may no longer be true
        stop.wait(0.5)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--drone", default="127.0.0.1:5600", help="host:port")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--scout", action="store_true", help="launch and explore as soon as the drone is there")
    parser.add_argument("--recall-after", type=float, help="seconds after the first goal, for tests")
    args = parser.parse_args()
    host, port = args.drone.rsplit(":", 1)
    stop, station = threading.Event(), Station(args.save, args.recall_after)
    if args.scout:
        station.commander.start_scouting()

    def quit_(_signal: int, _frame: FrameType | None) -> None:
        stop.set()

    signal.signal(signal.SIGTERM, quit_)
    signal.signal(signal.SIGINT, quit_)
    listen(station, host, int(port), stop)
    station.finish()


if __name__ == "__main__":
    main()
