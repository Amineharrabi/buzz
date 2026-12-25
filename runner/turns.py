"""Keeps flights from fighting over the processor, with each other and with the other programs on this computer."""

from __future__ import annotations

import ctypes
import os
import sys
import threading
import time
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from pathlib import Path

# Simulator, cameras, drone and station together need 4 to 5. But two threads of the processor share one core, so with less than this to spare a
# second flight slows the first one down until vision is late.
THREADS_PER_FLIGHT = 8.0
LOOK_S = 10.0             # other programs come and go within seconds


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
    """One flight may always go. Another one waits until all others are in the air, because only then they show what they need, and until there is room beside them."""

    def __init__(self, idle: Callable[[], float] = idle_threads, pace: float = 1.0) -> None:
        self.idle, self.needed = idle, THREADS_PER_FLIGHT * pace  # half as fast, a flight needs half as much
        self.flying = self.starting = 0  # the second are those of them that are not in the air yet
        self.changed = threading.Condition()

    @contextmanager
    def turn(self) -> Iterator[Callable[[], None]]:
        """Around every single attempt to fly. Call what it gives you as soon as the drone is in the air."""
        while not self._take(room=False):
            if self.starting == 0 and self.idle() >= self.needed and self._take(room=True):
                break
            with self.changed:
                self.changed.wait_for(lambda: self.flying == 0, timeout=5.0)
        waiting = [True]

        def aloft() -> None:
            with self.changed:
                self.starting -= waiting.pop() if waiting else 0
                self.changed.notify_all()

        try:
            yield aloft
        finally:
            aloft()
            with self.changed:
                self.flying -= 1
                self.changed.notify_all()

    def _take(self, room: bool) -> bool:
        with self.changed:
            if self.flying and not (room and self.starting == 0):
                return False
            self.flying += 1
            self.starting += 1
            return True
