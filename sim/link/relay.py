"""Stands between the station and the drone in the full simulator, and does to their packets what a radio in that building would do.

  python -m sim.link.relay --drone sim:5600 --world sim/worlds/seed_0004 --run /run_out

It knows the drone's true place from truth.csv, and the operator's, who wears the station, from operator.csv if there is one. Neither the station
nor the drone can read these. While the file radio_cut exists in the run folder, the radio is off. What it did is written to radio.csv.
"""

from __future__ import annotations

import argparse
import select
import signal
import socket
import sys
import time
from pathlib import Path

import numpy as np

from sim.link.channel import Channel, ChannelConfig
from sim.link.radio import Radio, RadioConfig
from sim.worldgen.metadata import load_scene
from sim.worldgen.scene import Scene

CHEST_M = 1.3        # above the ground
LOOK_S = 0.05        # how often the strength is worked out again
NOTE_S = 0.5
CUT_DBM = -200.0


def chest(scene: Scene) -> np.ndarray:
    """Where the station is: on somebody who stands where the drone took off."""
    x, y, _ = scene.start
    return np.array([x, y, CHEST_M])


class Tail:
    """The last complete line of a file that is still being written."""

    def __init__(self, path: Path) -> None:
        self.path = path

    def place(self) -> np.ndarray | None:
        """In simulator truth: the second to fourth number of the line."""
        row = self.row()
        return np.array(row[1:4]) if row and len(row) >= 4 else None

    def row(self) -> list[float] | None:
        try:
            with self.path.open("rb") as file:
                file.seek(0, 2)
                file.seek(max(0, file.tell() - 400))
                lines = file.read().split(b"\n")[1:-1]
            return [float(v) for v in lines[-1].split(b",")]
        except (OSError, IndexError, ValueError):
            return None


class Relay:
    """Both directions. No sockets in here, so it can be tested without waiting."""

    def __init__(self, radio: Radio | None, station_at: np.ndarray, channel: ChannelConfig, rng: np.random.Generator) -> None:
        self.radio, self.station_at = radio, station_at
        self.up, self.down = Channel(channel, rng), Channel(channel, rng)  # to the drone, and to the station
        self.strength_dbm, self.loss, self.looked_s = 0.0, 0.0, -1.0

    def look(self, drone_at: np.ndarray | None, cut: bool, now_s: float) -> None:
        self.looked_s = now_s
        if cut:
            self.strength_dbm, self.loss = CUT_DBM, 1.0
        elif self.radio is None or drone_at is None:
            self.strength_dbm, self.loss = 0.0, 0.0
        else:
            self.strength_dbm = self.radio.strength_dbm(self.station_at, drone_at, now_s)
            self.loss = self.radio.loss(self.strength_dbm)


def run(args: argparse.Namespace) -> None:
    scene = load_scene(args.world / "meta.json") if args.world and not args.everywhere else None
    rng = np.random.default_rng(args.seed)
    relay = Relay(Radio(scene, RadioConfig(), rng) if scene else None, chest(scene) if scene else np.zeros(3), ChannelConfig(args.kbit * 1000, args.delay_ms / 1000, loss=args.loss), rng)
    host, port = args.drone.rsplit(":", 1)
    known = False  # where the drone is
    station_side, drone_side = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
    station_side.bind(("", args.port))
    station: tuple[str, int] | None = None
    truth, operator, cut, noted_s = Tail(args.run / "truth.csv"), Tail(args.run / "operator.csv"), args.run / "radio_cut", 0.0
    with (args.run / "radio.csv").open("w", encoding="utf-8") as log:
        log.write("time_s,strength_dbm,loss,up_offered,up_arrived,up_bytes,down_offered,down_arrived,down_bytes\n")
        while True:
            ready, _, _ = select.select([station_side, drone_side], [], [], 0.005)
            now = time.monotonic() * args.pace
            if station_side in ready:
                packet, station = station_side.recvfrom(65535)
                relay.up.send(packet, now)
            if drone_side in ready:
                try:
                    relay.down.send(drone_side.recv(65535), now)
                except OSError:
                    pass  # the same, reported late
            if now - relay.looked_s >= LOOK_S:
                if (worn_at := operator.place()) is not None:
                    relay.station_at = worn_at
                relay.look(truth.place(), cut.exists(), now)
            for packet in relay.up.arrived(now, relay.loss):
                try:
                    if not known:
                        drone_side.connect((host, int(port)))
                        known = True
                    drone_side.send(packet)
                except OSError:
                    pass  # the drone's software is not running yet, or no longer
            for packet in relay.down.arrived(now, relay.loss):
                if station:
                    station_side.sendto(packet, station)
            if now - noted_s >= NOTE_S:
                noted_s = now
                u, d = relay.up.counts, relay.down.counts
                log.write(f"{now:.2f},{relay.strength_dbm:.1f},{relay.loss:.3f},{u.offered},{u.arrived},{u.bytes_on_air},{d.offered},{d.arrived},{d.bytes_on_air}\n")
                log.flush()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--drone", default="sim:5600", help="host:port")
    parser.add_argument("--port", type=int, default=5600, help="where the station finds the drone")
    parser.add_argument("--world", type=Path, help="folder with meta.json. Without it the radio reaches everywhere")
    parser.add_argument("--everywhere", action="store_true", help="walls do not weaken the radio")
    parser.add_argument("--run", type=Path, required=True, help="folder with truth.csv, and operator.csv if somebody walks about")
    parser.add_argument("--kbit", type=float, default=1000.0, help="what the radio carries per second")
    parser.add_argument("--delay-ms", type=float, default=20.0, help="how long a packet takes at least")
    parser.add_argument("--loss", type=float, default=0.0, help="share of transmissions lost to interference, on top of what the walls do. Each packet has 3 tries")
    parser.add_argument("--pace", type=float, default=1.0, help="simulated seconds per second")
    parser.add_argument("--seed", type=int, default=0)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    run(parser.parse_args())


if __name__ == "__main__":
    main()
