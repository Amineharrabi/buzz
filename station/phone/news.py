"""Works out what a phone does not know yet. Pure logic, one Reader per connected phone.

The first message holds everything. After that only what has changed since the last one, so a phone on a slow link skips states
instead of falling behind.
"""

from __future__ import annotations

from typing import Any

from station.phone.view import View

CONTRACT = 1     # goes up when an old page would misunderstand the messages
BEAT_S = 1.0     # something is sent at least this often, so the phone notices when the station is gone
TIME_STEP_S = 5  # the time left is told in steps, otherwise it would change with every status


class Reader:
    """What one phone has been told so far."""

    def __init__(self) -> None:
        self.flight: int | None = None
        self.version = 0
        self.points = 0
        self.told: dict[str, Any] = {}
        self.count = 0
        self.sent_s = 0.0

    def message(self, view: View, now_s: float) -> dict[str, Any] | None:
        """The next message for this phone, or nothing if there is nothing worth saying yet."""
        news = self._news(view)
        if not news and now_s - self.sent_s < BEAT_S:
            return None
        self.count, self.sent_s = self.count + 1, now_s
        return {"n": self.count, "t": round(now_s, 1), **news}

    def _news(self, view: View) -> dict[str, Any]:
        news: dict[str, Any] = {}
        if view.flight != self.flight:
            self.flight, self.version, self.points, self.told = view.flight, 0, 0, {}
            news = {"full": True, "contract": CONTRACT}
        if view.layout and view.layout.version != self.version:
            news["map"] = view.layout.changes_since(self.version)
            self.version = view.layout.version
        if len(view.trail) > self.points:
            news["trail"] = [[round(x, 2), round(y, 2), storey] for x, y, storey in view.trail[self.points:]]
            self.points = len(view.trail)
        for name, value in _small_parts(view).items():
            if name not in self.told or self.told[name] != value:
                news[name] = self.told[name] = value
        return news


def _small_parts(view: View) -> dict[str, Any]:
    """Everything that is sent whole whenever it changes."""
    d, o, b = view.drone, view.operator, view.battery
    return {
        "drone": {"at": [round(v, 2) for v in d.at], "yaw": round(d.yaw, 2), "storey": d.storey} if d else None,
        "operator": {"at": [round(v, 1) for v in o.at], "storey": o.storey} if o else None,
        "markers": [{"id": m.id, "kind": m.kind.value, "at": [round(v, 1) for v in m.at], "storey": m.storey} for m in view.markers],
        "battery": {"charge": round(b.charge, 2), "seconds_left": int(b.seconds_left // TIME_STEP_S * TIME_STEP_S)} if b else None,
        "mission": {"state": view.mission.state, "why": view.mission.why},
        "drone_link": _drone_link(view),
        "can": [button.value for button in view.can],
        "buttons": {button.value: {"press": a.press, "progress": a.progress.value, "at": round(a.at_s, 1), "why": a.why} for button, a in view.answers.items()},
    }


def _drone_link(view: View) -> dict[str, Any]:
    """While the drone is heard, when exactly does not matter. That would be news every time."""
    if view.drone_connected or view.drone_heard_s is None:
        return {"up": view.drone_connected, "heard": None}
    return {"up": False, "heard": round(view.drone_heard_s, 1)}
