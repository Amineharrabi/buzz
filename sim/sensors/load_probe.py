"""Times the same small piece of work five times a second, to show how busy the computer is during a test flight.

It knows nothing about the drone, so the judge can call a flight void without looking at how it went.
Needs well under 1% of one core. Usage: python -m sim.sensors.load_probe <output.csv>
"""

from __future__ import annotations

import sys
import time

PERIOD_S = 0.2
WORK = 20_000


def work_ms() -> float:
    """Milliseconds the fixed work takes right now."""
    started = time.perf_counter()
    total = 0
    for i in range(WORK):
        total += i
    return (time.perf_counter() - started) * 1e3


def main() -> None:
    with open(sys.argv[1], "w", encoding="utf-8") as out:
        out.write("work_ms\n")
        while True:
            out.write(f"{work_ms():.3f}\n")
            out.flush()
            time.sleep(PERIOD_S)


if __name__ == "__main__":
    main()
