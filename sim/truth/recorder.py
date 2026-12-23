"""Record the drone's true pose from Gazebo to CSV. Only the evaluator reads this file."""

from __future__ import annotations

import argparse
import csv
import json
import signal
import subprocess
import sys
from pathlib import Path
from typing import Any

FIELDS = ("time_s", "x", "y", "z", "qw", "qx", "qy", "qz")


def parse_odometry(line: str) -> dict[str, float]:
    """Convert one gz.msgs.Odometry JSON line. Gazebo omits fields that are zero."""
    msg: dict[str, Any] = json.loads(line)
    stamp = msg.get("header", {}).get("stamp", {})
    position = msg.get("pose", {}).get("position", {})
    q = msg.get("pose", {}).get("orientation", {})
    return {
        "time_s": int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9,
        "x": float(position.get("x", 0.0)), "y": float(position.get("y", 0.0)), "z": float(position.get("z", 0.0)),
        "qw": float(q.get("w", 0.0)), "qx": float(q.get("x", 0.0)), "qy": float(q.get("y", 0.0)), "qz": float(q.get("z", 0.0)),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("topic")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    source = subprocess.Popen(["gz", "topic", "-e", "-t", args.topic, "--json-output"], stdout=subprocess.PIPE, text=True)
    assert source.stdout is not None
    try:
        with args.output.open("w", newline="", encoding="utf-8") as file:
            writer = csv.DictWriter(file, FIELDS)
            writer.writeheader()
            for line in source.stdout:
                if line.strip():
                    writer.writerow(parse_odometry(line))
                    file.flush()
    finally:
        source.terminate()


if __name__ == "__main__":
    main()
