"""Shove the flying drone and log when. Used to test how well it recovers.

The shove is an impulse applied over a single physics step, so its effect does not depend on the step size.
"""

from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

from sim.airframes.spec import load


def wrench_message(link: str, force_n: float, torque_nm: float) -> str:
    """gz.msgs.EntityWrench text: sideways force along y, roll torque about x."""
    return (f'entity: {{name: "{link}", type: LINK}}, '
            f"wrench: {{force: {{y: {force_n:.6f}}}, torque: {{x: {torque_nm:.8f}}}}}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, required=True)
    parser.add_argument("--model", required=True, help="Gazebo model instance, for example buzz_100_blind_0")
    parser.add_argument("--world", default="empty_room")
    parser.add_argument("--step", type=float, required=True, help="physics step in seconds")
    parser.add_argument("--speed", type=float, default=0.5, help="sideways speed change, m/s")
    parser.add_argument("--spin", type=float, default=5.0, help="roll rate change, rad/s")
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    frame = load(args.spec)
    message = wrench_message(f"{args.model}::base_link", frame.mass.takeoff_kg * args.speed / args.step,
                             frame.inertia[0] * args.spin / args.step)
    stats = subprocess.run(["gz", "topic", "-e", "-t", f"/world/{args.world}/stats", "-n", "1", "--json-output"],
                           capture_output=True, text=True, timeout=20, check=True).stdout
    stamp = json.loads(stats)["simTime"]
    subprocess.run(["gz", "topic", "-t", f"/world/{args.world}/wrench", "-m", "gz.msgs.EntityWrench", "-p", message],
                   timeout=20, check=True)
    entry = {"requested_at_s": int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9, "speed_m_s": args.speed, "spin_rad_s": args.spin}
    with args.log.open("a", encoding="utf-8") as file:
        file.write(json.dumps(entry) + "\n")


if __name__ == "__main__":
    main()
