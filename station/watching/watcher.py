"""Turns what the station finds into markers for the phone. There are two kinds: "Heat signature here" and "Open space".

Lives on the station's thread, next to the commander, and is told about every scan right after the map has taken it in.
"""

from __future__ import annotations

import itertools
import math
from typing import Protocol

from station.mapping.mapper import Mapper
from station.mapping.scan import Scan
from station.phone.view import Marker, MarkerKind, storey_at
from station.watching import open_space
from station.watching.heat import HeatConfig, HeatFinder
from station.watching.open_space import OpenSpace, OpenSpaceConfig


class HasMap(Protocol):
    """All that is read from station/commander.py. It begins a new map when the drone starts again."""

    mapper: Mapper


class Watcher:
    def __init__(self, commander: HasMap, heat: HeatConfig | None = None, space: OpenSpaceConfig | None = None) -> None:
        self.commander, self.heat_config, self.space_config = commander, heat or HeatConfig(), space or OpenSpaceConfig()
        self.numbers = itertools.count(1)  # for both kinds, and never the same one twice, also not on a new map
        self._start_over()

    def take(self, scan: Scan) -> None:
        """Every scan, after commander.take: only then the map has the correction for it."""
        self._start_over_with_the_map()
        self.heat.take(scan, self.mapper.correction, self.mapper.layout)

    def markers(self) -> tuple[Marker, ...]:
        """All there are now. Open spaces are only looked for when the floor plans have changed."""
        self._start_over_with_the_map()
        layout = self.mapper.layout
        if layout.version != self.version:
            self.version = layout.version
            self._look_for_space()
        out = [Marker(number, MarkerKind.OPEN_SPACE, space.at, space.storey) for number, space in self.spaces]
        for found in self.heat.markers():
            storey = storey_at(layout, found.at[2])
            if storey is not None:
                out.append(Marker(found.id, MarkerKind.HEAT, found.at[:2], storey))
        return tuple(out)

    def _start_over_with_the_map(self) -> None:
        if self.commander.mapper is not self.mapper:
            self._start_over()

    def _start_over(self) -> None:
        self.mapper = self.commander.mapper
        self.heat = HeatFinder(self.mapper.camera, self.heat_config, self.numbers)
        self.spaces: list[tuple[int, OpenSpace]] = []
        self.version = 0  # of the floor plans they were found on

    def _look_for_space(self) -> None:
        """A space keeps its number while it grows and moves with what is seen of the room."""
        c, old = self.space_config, self.spaces
        found = open_space.find(self.mapper.layout, open_space.good_ground(self.mapper, c), [space for _, space in old], c)
        self.spaces = []
        for space in found:
            near = [(n, s) for n, s in old if s.storey == space.storey and math.dist(s.at, space.at) < c.apart_m / 2]
            same = min(near, key=lambda known: math.dist(known[1].at, space.at), default=None)
            if same:
                old = [known for known in old if known is not same]
            self.spaces.append((same[0] if same else next(self.numbers), space))
