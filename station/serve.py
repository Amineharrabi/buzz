"""The station: receives the drone's scans, keeps the map up to date, sends the drone exploring, and saves the map.

  python -m station.serve --drone 192.168.1.10:5600 --save folder [--scout]
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import resource
import secrets
import select
import signal
import socket
import threading
import time
from pathlib import Path
from types import FrameType
from typing import Any

from station.commander import Commander, Request
from station.link import BrokenStream, to_scan
from station.mapping.layout import save_layout
from station.mapping.mapper import Mapper
from station.radio import RadioEnd

REFRESH_S = 0.5
THINK_S = 0.1
PACE = float(os.environ.get("BUZZ_PACE") or 1)  # a simulation that runs slower than life slows the station's clock down as well
BEHIND = 5           # scans that wait for their turn. With more, the map is too old to choose a goal by
POLL_S = 0.01
LARGEST = 65_535


def clock() -> float:
    """Seconds, from any start."""
    return time.monotonic() * PACE


class Station:
    """Everything the station knows about this flight."""

    def __init__(self, save: Path | None = None, recall_after_s: float | None = None) -> None:
        self.commander, self.save = Commander(Mapper(), first_id=int(time.time())), save
        self.drone = 0  # the number of its start, see station/radio.py
        self.status: Any = None
        self.unreadable = 0
        self.log = (save / "station.jsonl").open("w", encoding="utf-8") if save else None
        self.requests = (save / "requests.jsonl").open("w", encoding="utf-8") if save else None
        self.refreshed_s = 0.0
        self.started_s = clock()
        self.recall_after_s, self.left_s = recall_after_s, None

    @property
    def mapper(self) -> Mapper:
        return self.commander.mapper

    def take_scan(self, message: Any, drone: int = 0) -> None:
        """Scans have to come in order, see station/radio.py."""
        if drone != self.drone:
            self._new_flight(drone)
        try:
            scan = to_scan(message, self.mapper.camera)
        except BrokenStream:
            self.unreadable += 1  # one picture less
            return
        started = time.perf_counter()
        cells = self.commander.take(scan)
        added = time.perf_counter()
        redrawn = clock() - self.refreshed_s >= REFRESH_S
        if redrawn:
            self.mapper.refresh()
            self.refreshed_s = clock()
        self._note(scan.seq, scan.time_s, cells, added - started, time.perf_counter() - added if redrawn else 0.0)

    def _new_flight(self, drone: int) -> None:
        """The drone has started again somewhere, with a frame of its own. That needs a new map."""
        if self.mapper.scans:
            self.mapper.refresh()
            if self.save:
                save_layout(self.mapper.layout, self.save / f"map-{self.drone:08x}.npz")
            self.commander.forget_the_map()
        self.drone = drone

    def think(self, now_s: float, behind: bool = False) -> Request | None:
        """What to ask the drone for now, if anything."""
        self._recall_in_time(now_s)
        started = time.perf_counter()
        request = self.commander.step(now_s, self.status, behind)
        if request and self.requests:
            view = self.commander.scout.goal
            self.requests.write(json.dumps({
                "time_s": round(self.status.time_s, 2) if self.status else None, "id": request.id, "kind": request.kind.name.lower(), "goal": request.goal, "yaw": request.yaw,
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

    def finish(self, longest_silence_s: float = 0.0) -> None:
        self.mapper.refresh()
        if self.save:
            save_layout(self.mapper.layout, self.save / "map.npz")
            used = resource.getrusage(resource.RUSAGE_SELF)
            (self.save / "station_usage.json").write_text(json.dumps({
                "seconds": round(clock() - self.started_s, 1), "cpu_s": round(used.ru_utime + used.ru_stime, 1),
                "peak_mb": round(used.ru_maxrss / 1024), "scans": self.mapper.scans, "goals": self.commander.goals, "unreadable": self.unreadable,
                "longest_silence_s": round(longest_silence_s, 1),
                "outcome": self.commander.outcome}), encoding="utf-8")


class Link:
    """Moves packets between the network and the RadioEnd, on its own thread, so a slow map update never delays an answer."""

    def __init__(self, host: str, port: int) -> None:
        self.end, self.lock = RadioEnd(secrets.randbits(32) | 1), threading.Lock()
        self.scans: queue.Queue[tuple[Any, int]] = queue.Queue()  # each with the number of the drone's start
        self.address, self.found, self.stop = (host, port), False, threading.Event()
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def status(self) -> Any:
        with self.lock:
            return self.end.status(clock())

    def ask(self, request: Request) -> None:
        with self.lock:
            self.end.ask(request)

    def close(self) -> None:
        self.stop.set()
        self.thread.join()
        self.socket.close()

    def _run(self) -> None:
        while not self.stop.is_set():
            ready, _, _ = select.select([self.socket], [], [], POLL_S)
            now = clock()
            with self.lock:
                if ready:
                    self._take_in(now)
                packet = self.end.packet(now)
            if packet:
                self._send(packet)

    def _send(self, packet: bytes) -> None:
        """From the first one on, the socket takes packets from the drone only."""
        try:
            if not self.found:
                self.socket.connect(self.address)
                self.found = True
            self.socket.send(packet)
        except OSError:
            pass  # no network, or nobody there yet. The next one may get through

    def _take_in(self, now: float) -> None:
        try:
            packet = self.socket.recv(LARGEST)
        except OSError:
            return
        for scan in self.end.receive(packet, now):
            self.scans.put((scan, self.end.drone))


def work(station: Station, link: Link, stop: threading.Event) -> None:
    """Take in scans and decide, until told to stop. Then what has already arrived still goes on the map."""
    thought_s = 0.0
    while not (stop.is_set() and link.scans.empty()):
        try:
            station.take_scan(*link.scans.get(timeout=0.05))
        except queue.Empty:
            pass
        now = clock()
        if now - thought_s >= THINK_S and not stop.is_set():
            thought_s, station.status = now, link.status()
            if request := station.think(now, behind=link.scans.qsize() >= BEHIND):
                link.ask(request)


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
    link = Link(host, int(port))
    work(station, link, stop)
    link.close()
    station.finish(link.end.longest_silence_s)


if __name__ == "__main__":
    main()
