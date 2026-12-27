"""The station: receives the drone's scans, keeps the map up to date, sends the drone exploring, and saves the map.

  python -m station.serve --drone 192.168.1.10:5600 --chest 5700 --save folder [--scout]
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import os
import queue
import resource
import secrets
import select
import signal
import socket
import threading
import time
from collections.abc import Callable, Iterator
from functools import partial
from pathlib import Path
from types import FrameType
from typing import Any

import chest_pb2
from google.protobuf.message import DecodeError

from station.commander import MEETING, Commander, Request
from station.companion import Companion, Known
from station.link import BrokenStream, to_scan
from station.mapping.layout import save_layout
from station.mapping.mapper import Mapper, MapperConfig
from station.phone.phone import Phone
from station.pictures import Shot
from station.radio import RadioEnd
from station.watching.watcher import Watcher

REFRESH_S = 0.5
THINK_S = 0.1
PACE = float(os.environ.get("BUZZ_PACE") or 1)  # a simulation that runs slower than life slows the station's clock down as well
BEHIND = 5           # scans that wait for their turn. With more, the map is too old to choose a goal by
POLL_S = 0.01
LARGEST = 65_535
NOTE_OPERATOR_S = 0.5
KNOWN = "operator_place.json"  # in the folder for the map: where the operator was last, for a station that starts again in flight


def clock() -> float:
    """Seconds, from any start."""
    return time.monotonic() * PACE


class Station:
    """Everything the station knows about this flight."""

    def __init__(self, save: Path | None = None, recall_after_s: float | None = None, dock_height_m: float = 0.0,
                 phone: Callable[[Commander], Phone] | None = None) -> None:
        self.commander, self.save = Commander(Mapper(MapperConfig.from_dock(dock_height_m)), first_id=int(time.time())), save
        self.companion, self.known = Companion(), _known(save / KNOWN) if save else None
        self.drone = 0  # the number of its start, see station/radio.py
        self.status: Any = None
        self.watcher, self.phone = Watcher(self.commander), None if phone is None else phone(self.commander)
        self.unreadable = 0
        self.log = (save / "station.jsonl").open("w", encoding="utf-8") if save else None
        self.requests = (save / "requests.jsonl").open("w", encoding="utf-8") if save else None
        self.operators = (save / "operator.jsonl").open("w", encoding="utf-8") if save else None
        self.noted_s = -math.inf
        self.refreshed_s = 0.0
        self.started_s = clock()
        self.recall_after_s, self.left_s = recall_after_s, None

    @property
    def mapper(self) -> Mapper:
        return self.commander.mapper

    def hear(self, status: Any, drone: int) -> None:
        """The newest status, and whose it is. If the drone has just started again, that has to wait for the new map: on the old one, its
        places would mean somewhere else."""
        self.status = status if drone == self.drone else None

    def take_scan(self, message: Any, drone: int = 0) -> None:
        """Scans have to come in order, see station/radio.py. None instead of the first one only says that the drone has started again."""
        if drone != self.drone:
            self._new_flight(drone)
        if message is None:
            return
        try:
            scan = to_scan(message, self.mapper.camera)
        except BrokenStream:
            self.unreadable += 1  # one picture less
            return
        started = time.perf_counter()
        cells = self.commander.take(scan)
        self.watcher.take(scan)
        if self.phone:
            self.phone.desk.saw(scan)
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
        self.drone, self.status = drone, None
        self.companion.forget()
        self.commander.home = Commander.home  # until the operator's place is known on the new map
        if self.known and self.known.drone == drone:  # it was this station that started again, in the middle of a flight
            self.companion.known = self.known

    def feel(self, message: bytes) -> None:
        """From the sensors on the operator's chest, see interfaces/chest.proto."""
        try:
            self.companion.take(chest_pb2.Chest.FromString(message), self.mapper)
        except DecodeError:
            self.unreadable += 1

    def operator(self) -> tuple[Any, bool]:
        """Where the drone finds the operator, as a link_pb2.Operator or nothing, and whether it needs to know that at once."""
        if self.status is not None:
            self.companion.hear_drone(self.status, self.mapper)
        if (home := self.companion.home()) is not None:
            self.commander.home = home
        out = self.companion.for_drone(self.mapper, self.status.next_step if self.status else 0)
        if out is not None and self.operators and out.time_s - self.noted_s >= NOTE_OPERATOR_S:
            self.noted_s = out.time_s
            where = self.companion.tracker.whereabouts()
            assert where
            told = [round(v, 3) for v in (out.position.x, out.position.y, out.position.z)]
            self.operators.write(json.dumps({"time_s": round(out.time_s, 2), "on_map": [round(v, 3) for v in where.position], "yaw": round(where.yaw, 4), "told": told,
                                             "told_yaw": round(out.yaw, 4), "sigma_m": round(where.sigma_m, 3), "standing": where.standing, "ranges": self.companion.believed,
                                             "refused": self.companion.refused, "pictures": self.companion.pictures}) + "\n")
            self.operators.flush()
            self._keep_known()
        return out, self.status is not None and self.status.phase in MEETING

    def _keep_known(self) -> None:
        """Written to a second file first, so that a station that is switched off right now leaves the last one behind."""
        known = self.companion.remember(self.drone)
        if known and self.save:
            fresh = self.save / f"{KNOWN}.new"
            fresh.write_text(json.dumps(dataclasses.asdict(known)), encoding="utf-8")
            os.replace(fresh, self.save / KNOWN)

    def tell_phone(self, status: Any, connected: bool, heard_s: float, now_s: float) -> None:
        """And do what the operator wants. Has to come before think."""
        if self.phone:
            self.phone.step(status, connected, heard_s, now_s, self.companion.home(), self.watcher.markers())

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
            markers = [{"kind": m.kind.value, "at": [round(v, 2) for v in m.at], "storey": m.storey} for m in self.watcher.markers()]
            (self.save / "markers.json").write_text(json.dumps(markers), encoding="utf-8")
            used = resource.getrusage(resource.RUSAGE_SELF)
            (self.save / "station_usage.json").write_text(json.dumps({
                "seconds": round(clock() - self.started_s, 1), "cpu_s": round(used.ru_utime + used.ru_stime, 1),
                "peak_mb": round(used.ru_maxrss / 1024), "scans": self.mapper.scans, "goals": self.commander.goals, "unreadable": self.unreadable,
                "longest_silence_s": round(longest_silence_s, 1),
                "outcome": self.commander.outcome}), encoding="utf-8")


def _known(file: Path) -> Known | None:
    """What an earlier station has left behind, if anything."""
    try:
        got = json.loads(file.read_text(encoding="utf-8"))
        return Known(**{**got, "own": tuple(got["own"]), "place": tuple(got["place"])})
    except (OSError, ValueError, KeyError, TypeError):
        return None


class Link:
    """Moves packets between the network and the RadioEnd, on its own thread, so a slow map update never delays an answer."""

    def __init__(self, host: str, port: int) -> None:
        self.end, self.lock = RadioEnd(secrets.randbits(32) | 1), threading.Lock()
        self.scans: queue.Queue[tuple[Any, int]] = queue.Queue()  # each with the number of the drone's start. None in front of the first one
        self.on_shot: Callable[[Shot, float], None] | None = None  # called with every new picture and its age, on this thread
        self.shown: Shot | None = None
        self.address, self.found, self.stop = (host, port), False, threading.Event()
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def status(self) -> tuple[Any, int]:
        """The newest one, if it still counts, and the number of the drone's start."""
        with self.lock:
            return self.end.status(clock()), self.end.drone

    def heard(self) -> tuple[Any, bool, float]:
        """The newest status, whether it still counts, and when anything was last heard."""
        with self.lock:
            return self.end.newest, self.end.connected(clock()), self.end.heard_s

    def ask(self, request: Request) -> None:
        with self.lock:
            self.end.ask(request)

    def film(self, kind: int) -> None:
        """What somebody is looking at, a link_pb2.Picture.Kind."""
        with self.lock:
            self.end.show = kind

    def follow(self, operator: Any, urgent: bool) -> None:
        """Where the operator is, for the drone."""
        with self.lock:
            self.end.operator, self.end.urgent_operator = operator, urgent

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
                shot = self.end.pictures.newest
                age_s = self.end.clock.age(shot.time_s, now) if shot else 0.0
            if packet:
                self._send(packet)
            if shot and shot is not self.shown and self.on_shot:
                self.on_shot(shot, age_s)
            self.shown = shot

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
        before = self.end.drone
        scans = self.end.receive(packet, now)
        if self.end.drone != before:  # behind the scans of the flight before, which still belong on the old map
            self.scans.put((None, self.end.drone))
        for scan in scans:
            self.scans.put((scan, self.end.drone))


class ChestPort:
    """Where the sensors on the operator's chest report. The network keeps what arrives during a map update."""

    def __init__(self, port: int) -> None:
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.socket.bind(("", port))
        self.socket.setblocking(False)

    def messages(self) -> Iterator[bytes]:
        while True:
            try:
                yield self.socket.recv(LARGEST)
            except BlockingIOError:
                return


def work(station: Station, link: Link, stop: threading.Event, chest: ChestPort | None = None) -> None:
    """Take in scans and decide, until told to stop. Then what has already arrived still goes on the map."""
    thought_s = 0.0
    while not (stop.is_set() and link.scans.empty()):
        try:
            station.take_scan(*link.scans.get(timeout=0.05))
        except queue.Empty:
            pass
        for message in chest.messages() if chest else ():
            station.feel(message)
        now = clock()
        if now - thought_s >= THINK_S and not stop.is_set():
            thought_s = now
            station.hear(*link.status())
            if chest:
                link.follow(*station.operator())
            station.tell_phone(*link.heard(), now)
            link.film(station.phone.show if station.phone else 0)
            if request := station.think(now, behind=link.scans.qsize() >= BEHIND):
                link.ask(request)
                if station.phone:
                    station.phone.desk.sent(request)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--drone", default="127.0.0.1:5600", help="host:port")
    parser.add_argument("--chest", type=int, help="port for the sensors on the operator's chest. Without it the drone comes back to where it took off")
    parser.add_argument("--dock-height", type=float, default=0.0, help="of the dock above the ground, to within 0.3 m. 0 if the drone starts from the ground")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--scout", action="store_true", help="launch and explore as soon as the drone is there")
    parser.add_argument("--recall-after", type=float, help="seconds after the first goal, for tests")
    parser.add_argument("--phone", help="host:port where the operator's phone reaches this station. Without it there is no phone page")
    parser.add_argument("--page", type=Path, default=Path("/opt/buzz_ui"), help="folder with the compiled page, see ui/")
    parser.add_argument("--identity", type=Path, default=Path("identity"), help="folder for the certificate and the phone's secret. Has to survive a restart")
    args = parser.parse_args()
    host, port = args.drone.rsplit(":", 1)
    phone = None
    if args.phone:
        address, phone_port = args.phone.rsplit(":", 1)
        phone = partial(Phone.paired, page=args.page, address=address, port=int(phone_port), folder=args.identity, clock=clock)
    stop, station = threading.Event(), Station(args.save, args.recall_after, args.dock_height, phone)
    if args.scout:
        station.commander.start_scouting(by_hand=False)

    def quit_(_signal: int, _frame: FrameType | None) -> None:
        stop.set()

    signal.signal(signal.SIGTERM, quit_)
    signal.signal(signal.SIGINT, quit_)
    link = Link(host, int(port))
    link.on_shot = station.phone.film if station.phone else None
    work(station, link, stop, ChestPort(args.chest) if args.chest else None)
    link.close()
    if station.phone:
        station.phone.close()
    station.finish(link.end.longest_silence_s)


if __name__ == "__main__":
    main()
