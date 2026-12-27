"""A mission that somebody flies from the phone page, in real time and with little computing power.

  python -m sim.fastsim.live --world 3 --key demo                         for a browser on this computer, no TLS
  python -m sim.fastsim.live --world 3 --address 192.168.1.20 --identity folder   for a real phone

Pilot, radio, station and page are the real ones. There is no renderer here, so instead of the camera the page shows the depth picture: near is bright.
"""

from __future__ import annotations

import argparse
import io
import math
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import link_pb2
import numpy as np

from sim.airframes.spec import Airframe, load
from sim.fastsim.airwaves import DRONE
from sim.fastsim.mission import HEIGHT, SEE_EVERY, STATION_EVERY, STEP_S, WIDTH, Plan
from sim.fastsim.together import Together
from sim.sensors.thermal import ThermalModel
from sim.worldgen.metadata import load_scene
from sim.worldgen.scene import Scene
from station.commander import Commander, Request
from station.mapping.scan import Scan
from station.phone.pairing import link
from station.phone.phone import Phone
from station.phone.view import Button, Press

FILM_S = 0.2             # as in link_node.cpp, like the next four
PART_BYTES = 1100
QUALITY = 40
LEAST_SPAN_K, MOST_SPAN_K = 10.0, 30.0
SHOWN_M = 4.0            # further than this is black
PATIENCE_S = 1800.0      # for the operator to do something
AFTERWARDS_S = 60.0      # the page stays for so long after the landing

OnStep = Callable[["Live", float], None]


class Live(Together):
    def __init__(self, scene: Scene, frame: Airframe, plan: Plan, phone: Callable[[Commander, Callable[[], float]], Phone]) -> None:
        super().__init__(scene, frame, plan)
        self.phone = phone(self.commander, lambda: self.now)
        self.depth = np.zeros((HEIGHT, WIDTH), dtype=np.float32)
        self.thermal_rng = np.random.default_rng([scene.seed, plan.noise_seed, 5])
        self.pictures_sent, self.filmed_s, self.last_shot = 0, -math.inf, 0

    def fly(self, speed: float = math.inf, on_step: OnStep | None = None, limit_s: float = PATIENCE_S, afterwards_s: float = 0.0) -> None:
        """Until it has landed. speed: simulated seconds per second. on_step is called before every step."""
        began, landed_s, step = time.monotonic(), math.inf, 0
        while (now := step * STEP_S + 1.0) < limit_s and now < landed_s + afterwards_s:
            step += 1
            if on_step:
                on_step(self, now)
            if step % STATION_EVERY == 0:
                self._station(now)
            self._fly(now)
            self._radio(now)
            if step % SEE_EVERY == 0:
                self._see(now)
            if landed_s == math.inf and (self.pilot.phase in ("done", "aborted") or self.battery.charge <= 0.0):
                self._judge(now)
                landed_s = now
            if (ahead := (now - 1.0) / speed - (time.monotonic() - began)) > 0:
                time.sleep(ahead)

    def press(self, button: Button) -> None:
        """As if somebody had touched it."""
        self.phone.presses.put(Press(f"{button.value}-{self.now}", button))

    def _seen(self, depth: np.ndarray) -> None:
        self.depth = depth

    def _took(self, scan: Scan) -> None:
        super()._took(scan)
        self.phone.desk.saw(scan)

    def _station(self, now: float) -> Request | None:
        end = self.air.end
        self.phone.step(end.newest, end.connected(now), end.heard_s, now, self.companion.home(), self.watcher.markers())
        end.show = self.phone.show
        request = super()._station(now)
        if request:
            self.phone.desk.sent(request)
        return request

    def _radio(self, now: float) -> None:
        self._film(now)
        super()._radio(now)
        shot = self.air.end.pictures.newest
        if shot and shot.number != self.last_shot:
            self.last_shot = shot.number
            self.phone.film(shot, self.air.end.clock.age(shot.time_s, now))

    def _film(self, now: float) -> None:
        """What link_node.cpp does."""
        kind, outbox = self.air.show, self.air.outbox
        if kind == link_pb2.Picture.NONE or now - self.filmed_s < FILM_S or not outbox.wants_picture(now):
            return
        self.filmed_s, self.pictures_sent = now, self.pictures_sent + 1
        jpeg = to_jpeg(self._warmth() if kind == link_pb2.Picture.THERMAL else self._nearness())
        parts = [jpeg[at:at + PART_BYTES] for at in range(0, len(jpeg), PART_BYTES)]
        packets = [link_pb2.ToStation(drone=DRONE, picture=link_pb2.Picture(number=self.pictures_sent, time_s=now, kind=kind, part=i, parts=len(parts), data=part))
                   for i, part in enumerate(parts)]
        outbox.set_picture(self.pictures_sent, [p.SerializeToString() for p in packets], now)

    def _nearness(self) -> np.ndarray:
        depth = np.where(np.isfinite(self.depth) & (self.depth > 0), self.depth, SHOWN_M)
        grey = (255 * (1 - np.clip(depth / SHOWN_M, 0, 1))).astype(np.uint8)
        return np.asarray(grey.repeat(3, axis=0).repeat(3, axis=1))

    def _warmth(self) -> np.ndarray:
        d, (c, s) = self.drone, (math.cos(self.drone.yaw), math.sin(self.drone.yaw))
        kelvin = self.thermal.picture(d.position, np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]), self.thermal_rng)
        span = float(np.clip(kelvin.max() - kelvin.min(), LEAST_SPAN_K, MOST_SPAN_K))
        return np.asarray(np.clip(255 * (kelvin - kelvin.min()) / span, 0, 255).astype(np.uint8)).reshape(ThermalModel().height, ThermalModel().width)


def to_jpeg(grey: np.ndarray) -> bytes:
    """The product compresses with TurboJPEG on the drone. Only this simulation needs Pillow."""
    from PIL import Image  # noqa: PLC0415

    out = io.BytesIO()
    Image.fromarray(grey).save(out, "JPEG", quality=QUALITY)
    return out.getvalue()


def _phone(args: argparse.Namespace) -> Callable[[Commander, Callable[[], float]], Phone]:
    if args.address:
        return lambda commander, clock: Phone.paired(commander, args.page, args.address, args.port, args.identity, clock)

    def plain(commander: Commander, clock: Callable[[], float]) -> Phone:
        print(f"phone page: {link('127.0.0.1', args.port, args.key, tls=False)}", flush=True)
        return Phone(commander, args.page, args.key, args.port, None, clock)
    return plain


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--worlds", type=Path, default=Path("sim/worlds"))
    parser.add_argument("--world", type=int, default=0)
    parser.add_argument("--airframe", type=Path, default=Path("config/airframes/buzz_100.toml"))
    parser.add_argument("--operator", default="stand", help="what the operator does: stand, follow, tour or leave")
    parser.add_argument("--page", type=Path, default=Path("/opt/buzz_ui"))
    parser.add_argument("--port", type=int, default=8443)
    parser.add_argument("--speed", type=float, default=1.0, help="simulated seconds per second")
    where = parser.add_mutually_exclusive_group(required=True)
    where.add_argument("--key", help="secret for a browser on this computer. No TLS")
    where.add_argument("--address", help="where a real phone reaches this computer")
    parser.add_argument("--identity", type=Path, default=Path("identity"))
    args = parser.parse_args()
    live = Live(load_scene(args.worlds / f"seed_{args.world:04d}/meta.json"), load(args.airframe), Plan(person=args.operator), _phone(args))
    live.fly(args.speed, afterwards_s=AFTERWARDS_S)
    live.phone.close()
    print(f"{live.out.phase}, {live.out.missed_home_m} m from the dock, {live.pictures_sent} pictures sent", flush=True)


if __name__ == "__main__":
    main()
