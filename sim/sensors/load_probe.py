"""Shows how busy the computer is during a test flight: how long a small piece of work takes, five times a second, and for how long programs stand still.

It knows nothing about the drone, so the judge can call a flight void without looking at how it went. The simulated time beside each line comes
from truth.csv in the same folder. Needs about 1% of one core. Usage: python -m sim.sensors.load_probe <run folder>/load.csv
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

PERIOD_S = 0.2
NAP_S = 0.004  # as often as the simulated motion sensor. If PX4 wakes up late, it adds up the motion wrongly, see D64
WORK = 20_000


def work_ms() -> float:
    """Milliseconds the fixed work takes right now."""
    started = time.perf_counter()
    total = 0
    for i in range(WORK):
        total += i
    return (time.perf_counter() - started) * 1e3


def still_ms(seconds: float) -> float:
    """Wakes up every few milliseconds, and returns by how much the latest one of them came too late."""
    worst, now = 0.0, time.perf_counter()
    end = now + seconds
    while now < end:
        time.sleep(NAP_S)
        before, now = now, time.perf_counter()
        worst = max(worst, now - before - NAP_S)
    return worst * 1e3


def simulated_s(truth: Path) -> float:
    """The newest time in the simulator's own log, or -1 before it has begun."""
    try:
        with truth.open("rb") as log:
            log.seek(max(0, truth.stat().st_size - 400))
            return float(log.read().decode("ascii", "ignore").splitlines()[-2].split(",")[0])
    except (OSError, ValueError, IndexError):
        return -1.0


def main() -> None:
    path = Path(sys.argv[1])
    with path.open("w", encoding="utf-8") as out:
        out.write("time_s,work_ms,still_ms\n")
        while True:
            still = still_ms(PERIOD_S)
            out.write(f"{simulated_s(path.with_name('truth.csv')):.2f},{work_ms():.3f},{still:.1f}\n")
            out.flush()


if __name__ == "__main__":
    main()
