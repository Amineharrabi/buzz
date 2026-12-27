"""Plays a recorded flight to the phone page, to look at it or to measure its traffic. No drone and no simulator needed.

  python -m station.phone.demo eval/runs/20261224-031557-scout-upstairs --page /opt/buzz_ui
  python -m station.phone.demo eval/runs/20261224-031557-scout-upstairs --page /opt/buzz_ui --measure

The map, the trail and the drone come from the recording and go through the station's real code. The markers, the operator and the answers to
the buttons are made up, and the video shows the depth pictures. While it plays, --control names a file that changes what happens:
{"silent": true} loses the drone, {"refuse": "battery"} makes it refuse, {"pause": true} stops the recording.
"""

from __future__ import annotations

import argparse
import asyncio
import io
import json
import queue
import ssl
import tempfile
import threading
import time
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import aiohttp
import numpy as np

from station.commander import Aim, Kind, Request
from station.link import from_file, to_scan
from station.mapping.layout import Layout, apply_changes
from station.mapping.mapper import Mapper, MapperConfig
from station.mapping.scan import Scan
from station.phone.desk import Desk
from station.phone.pairing import identity, link, secret
from station.phone.server import PhoneServer
from station.phone.view import Button, Marker, MarkerKind, Operator, Press

ANSWER_S = 0.7
REFRESH_S = 0.5  # as in station/serve.py
LOOK_S = 0.1
AT_ONCE = 10      # messages between two looks, while it catches up
FIRST_REQUEST = 2_000_000_000  # above every number in a recording


@dataclass
class Commander:
    """Only what the desk looks at."""

    mapper: Mapper
    aim: Aim = Aim.SCOUT
    outcome: str = ""


class Recording:
    """A flight that is played again, and a made-up drone that answers buttons."""

    def __init__(self, run: Path, control: Path | None) -> None:
        settings = json.loads((run / "config.json").read_text(encoding="utf-8")) if (run / "config.json").exists() else {}
        self.mapper = Mapper(MapperConfig.from_dock(settings.get("dock_height_m", 0.0)))  # it takes off from the chest or from the floor
        self.desk = Desk(Commander(self.mapper), {b: partial(self._ask, b) for b in Button})
        self.desk.operator = Operator((-0.6, 0.0), 0)
        self.markers: tuple[Marker, ...] = ()
        self.messages = list(from_file(run / "link.bin"))
        self.control = control
        self.status: Any = None
        self.heard_s: float | None = None
        self.asked: tuple[Request, float] | None = None
        self.answered, self.accepted, self.cause = 0, True, ""
        self.last_id = FIRST_REQUEST
        self.refreshed_s = 0.0

    def wishes(self) -> dict[str, Any]:
        try:
            return dict(json.loads(self.control.read_text(encoding="utf-8"))) if self.control else {}
        except (OSError, ValueError):
            return {}

    def _ask(self, button: Button) -> None:
        self.last_id += 1
        request = Request(self.last_id, {Button.LAUNCH: Kind.LAUNCH, Button.RECALL: Kind.GO_HOME}.get(button, Kind.GO_TO))
        self.asked = (request, time.monotonic())
        self.desk.sent(request)

    def answer(self, now_s: float, wishes: dict[str, Any]) -> None:
        if self.asked and now_s - self.asked[1] > ANSWER_S and not wishes.get("silent"):
            request, self.asked = self.asked[0], None
            self.answered, self.accepted = request.id, not wishes.get("refuse")
            self.cause = "asked" if request.kind is Kind.GO_HOME and self.accepted else str(wishes.get("refuse", "") if not self.accepted else self.cause)

    def play(self, message: Any, now_s: float) -> Scan | None:
        self.heard_s = now_s
        if message.WhichOneof("what") == "status":
            self.status = message.status
            return None
        scan = to_scan(message.scan, self.mapper.camera)
        self.mapper.add(scan)
        self.desk.saw(scan)
        if now_s - self.refreshed_s >= REFRESH_S:
            self.refresh(now_s)
        return scan

    def refresh(self, now_s: float) -> None:
        self.mapper.refresh()
        self.refreshed_s = now_s
        trail = self.desk.trail
        made_up = [(40, MarkerKind.OPEN_SPACE), (90, MarkerKind.HEAT), (300, MarkerKind.HEAT)]
        self.markers = tuple(Marker(i, kind, trail[at][:2], trail[at][2]) for i, (at, kind) in enumerate(made_up) if len(trail) > at)

    def seen(self) -> Any:
        """The recorded status, with the made-up answers on top."""
        s = self.status
        if s is None:
            return None
        cause = s.home_cause if s.home_cause not in ("", "none") else self.cause or "none"
        phase = "returning" if cause == "asked" and s.phase in ("idle", "going") else s.phase
        return SimpleNamespace(phase=phase, home_cause=cause, reason=s.reason, request_id=self.answered, accepted=self.accepted, charge=s.charge,
                               seconds_left=s.seconds_left, way_home_m=s.way_home_m, position=s.position, yaw=s.yaw, dock_phase=s.dock_phase)


def picture(scan: Scan) -> bytes:
    """The depth picture as a small JPEG, near is bright. Only the demo needs Pillow."""
    from PIL import Image  # noqa: PLC0415

    depth = np.where(scan.depth == 0, 255, scan.depth).astype(np.uint8)
    out = io.BytesIO()
    Image.fromarray(255 - depth).resize((336, 258), Image.Resampling.BILINEAR).save(out, "JPEG", quality=60)
    return out.getvalue()


def run(recording: Recording, server: PhoneServer, presses: queue.Queue[Press], speed: float, start_s: float, video: bool) -> None:
    """Play everything once, then keep the last state."""
    clock, before = 0.0, time.monotonic()
    first = _time(recording.messages[0])
    left = iter(recording.messages)
    upcoming = next(left, None)
    while upcoming is not None or not server.stopping.is_set():
        wishes, now = recording.wishes(), time.monotonic()
        clock += 0.0 if wishes.get("pause") else (now - before) * speed
        before = now
        for _ in range(AT_ONCE):
            if upcoming is None or _time(upcoming) - first > clock + start_s or wishes.get("silent"):
                break
            scan = recording.play(upcoming, time.monotonic())
            if scan and video and clock > 0:
                server.show(picture(scan), time.monotonic())
            upcoming = next(left, None)
        if (upcoming is None or wishes.get("pause")) and not wishes.get("silent"):
            recording.heard_s = now
        while not presses.empty():
            recording.desk.take(presses.get(), now)
        recording.answer(now, wishes)
        connected = recording.heard_s is not None and now - recording.heard_s < 2.0
        server.publish(recording.desk.look(recording.seen(), connected, recording.heard_s, now, recording.markers))
        if upcoming is None and speed and video is False:
            recording.refresh(now)
            server.publish(recording.desk.look(recording.seen(), connected, recording.heard_s, now, recording.markers))
            time.sleep(2.0)
            return
        time.sleep(LOOK_S)


def _time(message: Any) -> float:
    return float(getattr(message, message.WhichOneof("what")).time_s)


class Meter(threading.Thread):
    """A phone that does what the page does, inside a container without a network: then the loopback counter is the whole traffic, headers included."""

    def __init__(self, port: int, key: str, trust: ssl.SSLContext) -> None:
        super().__init__(daemon=True)
        self.port, self.key, self.trust = port, key, trust
        self.cells: dict[int, np.ndarray] = {}
        self.trail: list[Any] = []
        self.log: list[tuple[float, int]] = []
        self.largest = self.first = self.messages = 0

    def run(self) -> None:
        asyncio.run(self._run())

    async def _run(self) -> None:
        async with aiohttp.ClientSession() as session, session.ws_connect(f"wss://127.0.0.1:{self.port}/live", ssl=self.trust, compress=15) as socket:
            await socket.send_json({"hello": self.key})
            async for message in socket:
                self.log.append((time.monotonic(), _loopback()))
                if message.type is not aiohttp.WSMsgType.TEXT:
                    return
                self.take(json.loads(message.data), len(message.data))
                await socket.send_json({"got": self.messages})

    def take(self, news: dict[str, Any], size: int) -> None:
        self.messages = news["n"]
        self.first, self.largest = self.first or size, max(self.largest, size)
        self.trail += news.get("trail", [])
        if "map" in news:
            self.cells = apply_changes(self.cells, news["map"])

    def report(self, layout: Layout, trail: int) -> dict[str, Any]:
        t, b = np.array([p[0] for p in self.log]), np.array([p[1] for p in self.log], dtype=float)
        within = [(b[i:][t[i:] <= start + 5.0][-1] - b[i]) * 8 / 5000 for i, start in enumerate(t)]
        return {"seconds": round(t[-1] - t[0]), "messages": self.messages, "kbit_s": round((b[-1] - b[0]) * 8 / 1000 / (t[-1] - t[0]), 1), "most_kbit_s_over_5_s": round(max(within), 1),
                "largest_message_bytes": self.largest, "map_is_the_same": all(np.array_equal(self.cells[s.number], s.cells) for s in layout.storeys), "trail_is_the_same": len(self.trail) == trail}


def _loopback() -> int:
    """Bytes that have gone over the loopback interface."""
    line = next(row for row in Path("/proc/net/dev").read_text(encoding="ascii").splitlines() if row.strip().startswith("lo:"))
    return int(line.split(":")[1].split()[0])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path)
    parser.add_argument("--page", type=Path, required=True, help="folder with the compiled page")
    parser.add_argument("--port", type=int, default=8443)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--start", type=float, default=0.0, help="seconds into the recording")
    parser.add_argument("--control", type=Path)
    parser.add_argument("--key", help="use this secret and no TLS. Only for a browser on the same computer")
    parser.add_argument("--measure", action="store_true", help="count the traffic of one phone without video, over TLS")
    args = parser.parse_args()
    me = None if args.key else identity(Path(tempfile.mkdtemp()), "127.0.0.1")
    key = args.key or secret(me) if me else args.key
    presses: queue.Queue[Press] = queue.Queue()
    server, recording = PhoneServer(args.page, key, presses.put, port=args.port, identity=me), Recording(args.run, args.control)
    server.start()
    print(link("127.0.0.1", args.port, key, tls=me is not None), flush=True)
    if not (args.measure and me):
        run(recording, server, presses, args.speed, args.start, video=True)
        return
    meter = Meter(args.port, key, ssl.create_default_context(cafile=str(me.root)))
    meter.start()
    run(recording, server, presses, args.speed, args.start, video=False)
    print(json.dumps(meter.report(recording.mapper.layout, len(recording.desk.trail))))
    server.close()


if __name__ == "__main__":
    main()
