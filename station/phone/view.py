"""What the phone shows, as one plain picture of the mission. The station makes a new one several times a second.

Positions are on the map: metres, x along the nose at takeoff, y left. Times are time.monotonic() of the station.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from enum import Enum

from station.mapping.layout import Layout

ON_THE_FLOOR_M = 0.3  # positions this far below a floor still belong to its storey: heights are a little uncertain


class Button(Enum):
    LAUNCH = "launch"
    SCOUT = "scout"
    PEEK = "peek"
    RECALL = "recall"


@dataclass(frozen=True)
class Press:
    """Somebody tapped a button. The phone repeats it until the station has it, always with the same id."""

    id: str
    button: Button


class Screen(Enum):
    """What the phone shows pictures of."""

    CAMERA = "camera"
    THERMAL = "thermal"


class Progress(Enum):
    ASKED = "asked"          # the station has it, the drone has not answered yet
    CONFIRMED = "confirmed"  # by the drone
    REFUSED = "refused"      # by the drone or the station
    NO_ANSWER = "no_answer"  # the station has given up


@dataclass(frozen=True)
class Answer:
    """How far a press got."""

    press: str
    progress: Progress
    at_s: float
    why: str = ""


@dataclass(frozen=True)
class Drone:
    at: tuple[float, float, float]
    yaw: float
    storey: int | None  # number of the storey in the layout


@dataclass(frozen=True)
class Operator:
    at: tuple[float, float]
    storey: int


class MarkerKind(Enum):
    """All that is ever marked. A heat marker says that something warm is there, and never what or who."""

    HEAT = "heat"
    OPEN_SPACE = "open_space"


@dataclass(frozen=True)
class Marker:
    id: int
    kind: MarkerKind
    at: tuple[float, float]
    storey: int


@dataclass(frozen=True)
class Battery:
    charge: float        # 0 to 1
    seconds_left: float  # until the drone has to turn back


@dataclass(frozen=True)
class Mission:
    state: str = "waiting"  # one of STATES in ui/src/messages.ts
    why: str = ""           # why it is coming home or has given up


@dataclass(frozen=True)
class View:
    flight: int = 0                       # a new number means a new map and a new trail
    layout: Layout | None = None
    trail: tuple[tuple[float, float, int], ...] = ()  # x, y, storey. Only ever gets longer during a flight
    drone: Drone | None = None
    operator: Operator | None = None
    markers: tuple[Marker, ...] = ()
    battery: Battery | None = None
    mission: Mission = Mission()
    drone_heard_s: float | None = None    # when the station last heard the drone, None if never
    drone_connected: bool = False
    can: tuple[Button, ...] = ()          # the buttons that make sense now. RECALL always works
    answers: Mapping[Button, Answer] = field(default_factory=dict)


def still(layout: Layout) -> Layout:
    """The floor plans as they are now. The mapper makes new grids instead of changing old ones, so nothing has to be copied."""
    return replace(layout, storeys=list(layout.storeys))


def storey_at(layout: Layout, z: float) -> int | None:
    """The storey whose floor is right below this height. Under the lowest floor, the lowest storey."""
    if not layout.storeys:
        return None
    below = [s for s in layout.storeys if s.floor_z <= z + ON_THE_FLOOR_M]
    return max(below, key=lambda s: s.floor_z).number if below else min(layout.storeys, key=lambda s: s.floor_z).number
