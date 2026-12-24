"""Keeps flights from fighting over the processor, with each other and with the other programs on this computer."""

from __future__ import annotations

import ctypes
import os
import sys
import threading
import time
from collections.abc import Callable
from pathlib import Path

THREADS_PER_FLIGHT = 6.0  # simulator, cameras, drone and station together
LOOK_S = 3.0
SETTLE_S = 30.0           # a flight that has just started does not show yet what it needs


def _busy_and_all() -> tuple[float, float]:
    """Processor time so far, summed over all threads of the computer: spent working, and altogether. In any unit."""
    if sys.platform == "win32":
        idle, kernel, user = (ctypes.c_ulonglong() for _ in range(3))
        ctypes.windll.kernel32.GetSystemTimes(ctypes.byref(idle), ctypes.byref(kernel), ctypes.byref(user))
        total = float(kernel.value + user.value)  # the kernel's time includes the idle time
        return total - idle.value, total
    ticks = [float(v) for v in Path("/proc/stat").read_text(encoding="ascii").splitlines()[0].split()[1:9]]
    return sum(ticks) - ticks[3] - ticks[4], sum(ticks)


def idle_threads(seconds: float = LOOK_S) -> float:
    """How many threads of the processor have nothing to do, on average over some seconds."""
    busy, total = _busy_and_all()
    time.sleep(seconds)
    busy_now, total_now = _busy_and_all()
    share = (busy_now - busy) / (total_now - total) if total_now > total else 1.0
    return (1.0 - share) * (os.cpu_count() or 1)


class Turns:
    """Use it as a context around each flight. One flight may always go. Another one waits until there is room for it."""

    def __init__(self, idle: Callable[[], float] = idle_threads) -> None:
        self.idle = idle
        self.flying, self.started_s = 0, -SETTLE_S
        self.changed = threading.Condition()

    def __enter__(self) -> None:
        while not self._take(room=False):
            if time.monotonic() - self.started_s >= SETTLE_S and self.idle() >= THREADS_PER_FLIGHT and self._take(room=True):
                return
            with self.changed:
                self.changed.wait_for(lambda: self.flying == 0, timeout=5.0)

    def _take(self, room: bool) -> bool:
        with self.changed:
            if self.flying and not (room and time.monotonic() - self.started_s >= SETTLE_S):
                return False
            self.flying += 1
            self.started_s = time.monotonic()
            return True

    def __exit__(self, *_: object) -> None:
        with self.changed:
            self.flying -= 1
            self.changed.notify_all()
