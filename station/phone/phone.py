"""Everything the station needs for the phone in one object. station/serve.py creates it and calls it from its own loop."""

from __future__ import annotations

import math
import queue
import sys
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import link_pb2
import segno

from station.commander import Commander
from station.phone.desk import Desk
from station.phone.pairing import Identity, identity, link, qr_svg, secret
from station.phone.server import PhoneServer
from station.phone.view import Button, Marker, Operator, Press, Screen, storey_at
from station.pictures import Shot

KINDS = {Screen.CAMERA: link_pb2.Picture.VIDEO, Screen.THERMAL: link_pb2.Picture.THERMAL}


class Phone:
    def __init__(self, commander: Commander, page: Path, key: str, port: int = 8443, me: Identity | None = None, clock: Callable[[], float] = time.monotonic) -> None:
        """me: without it there is no TLS, which is only good for a browser on the same computer. clock: the station's."""
        self.commander, self.presses = commander, queue.Queue[Press]()
        self.desk = Desk(commander, {Button.LAUNCH: commander.launch, Button.SCOUT: commander.start_scouting, Button.PEEK: commander.peek, Button.RECALL: commander.recall})
        self.server = PhoneServer(page, key, self.presses.put, port=port, identity=me, clock=clock)
        self.server.start()

    @classmethod
    def paired(cls, commander: Commander, page: Path, address: str, port: int, folder: Path, clock: Callable[[], float] = time.monotonic) -> Phone:
        """address: where the phone reaches the station. folder: keeps the certificate and the secret, so a restarted station is still trusted."""
        me = identity(folder, address)
        phone = cls(commander, page, secret(me), port, me, clock)
        cls._introduce(link(address, port, secret(me)), folder / "phone.svg")
        print(f"phone: https://{address}:{port}, QR code in {folder / 'phone.svg'}, authority {me.fingerprint()}", flush=True)
        return phone

    @staticmethod
    def _introduce(text: str, svg: Path) -> None:
        """The code holds the secret, so it is only shown on a screen and never written to a log."""
        qr_svg(text, svg)
        svg.chmod(0o600)
        if sys.stdout.isatty():
            segno.make(text, error="m").terminal(compact=True)

    @property
    def show(self) -> int:
        """What the drone should send pictures of, as a link_pb2.Picture.Kind. Nothing while no phone is looking."""
        return KINDS.get(self.server.looking, link_pb2.Picture.NONE) if self.server.looking else link_pb2.Picture.NONE

    def film(self, shot: Shot, age_s: float) -> None:
        """A picture has arrived. From any thread."""
        kind = next((screen for screen, kind in KINDS.items() if kind == shot.kind), None)
        if kind:
            self.server.show(shot.jpeg, time.monotonic() - age_s, kind)

    def step(self, status: Any, connected: bool, heard_s: float, now_s: float, operator: tuple[float, float, float] | None = None, markers: tuple[Marker, ...] = ()) -> None:
        """Several times a second, before the commander thinks. status is the newest one, however old, and heard_s may be infinitely long ago.
        operator: where the dock is on the map, if anybody knows."""
        while not self.presses.empty():
            self.desk.take(self.presses.get(), now_s)
        storey = storey_at(self.commander.mapper.layout, operator[2]) if operator else None
        self.desk.operator = Operator(operator[:2], storey) if operator and storey is not None else None
        view = self.desk.look(status, connected, heard_s if math.isfinite(heard_s) else None, now_s, markers)
        self.server.publish(view)

    def close(self) -> None:
        self.server.close()
