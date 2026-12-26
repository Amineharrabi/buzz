"""The places the operator has walked through, as good as they are known by now.

A better estimate of where the operator is now also says where they were a minute ago, but less and less the longer it is
ago: the tracker drifted in between. How much of a correction belongs to each earlier place follows from the uncertainties
at that time. This is the known Rauch-Tung-Striebel smoother, run back only as far as it still changes anything.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from station.mapping.aligner import _yaw_matrix as yaw_matrix
from station.person.frame import KNOWN, TURN

Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class TrailConfig:
    every_m: float = 0.5     # from one place to the next, as agreed in docs/moving_operator.md
    notice_m: float = 0.1    # a place that was given out is only changed if it is off by more
    settled_m: float = 0.005  # corrections below this are not carried further back


@dataclass
class _Place:
    own: np.ndarray           # in the operator's own frame
    state: np.ndarray         # place on the map and turn of the frame, as estimated when the operator was there
    better: np.ndarray        # the same with all that was learnt since
    passed_on: np.ndarray     # what of it the place before has heard of
    shown: Vec3
    ahead: np.ndarray = field(default_factory=lambda: np.zeros(KNOWN))            # what the next state should have been without any new information
    back: np.ndarray = field(default_factory=lambda: np.zeros((KNOWN, KNOWN)))    # how much of a correction of the next state belongs to this one


class Trail:
    def __init__(self, own: np.ndarray, state: np.ndarray, spread: np.ndarray, config: TrailConfig | None = None) -> None:
        self.config = config or TrailConfig()
        self.places: list[_Place] = []
        self._put(own, state, spread)

    def _put(self, own: np.ndarray, state: np.ndarray, spread: np.ndarray) -> None:
        self.places.append(_Place(own.copy(), state.copy(), state.copy(), state.copy(), _tuple(state)))
        # Since this place: where the walked way alone leads, how errors carry over, and what was added to them.
        self.ahead, self.spread, self.carry, self.grown = state.copy(), spread, np.eye(KNOWN), np.zeros((KNOWN, KNOWN))

    def walked(self, step: np.ndarray, carry: np.ndarray, grown: np.ndarray) -> None:
        self.ahead[:3] += yaw_matrix(self.ahead[TURN]) @ step
        self.carry, self.grown = carry @ self.carry, carry @ self.grown @ carry.T + grown

    def widened(self, more: np.ndarray) -> None:
        self.grown = self.grown + more

    def jumped(self, moved: np.ndarray, turned: float) -> None:
        """The operator's own frame was replaced by another one, where the same place is so much further on."""
        self.ahead[TURN] -= turned
        self.places[-1].own = self.places[-1].own + moved

    def due(self, own: np.ndarray) -> bool:
        """Whether the operator is far enough from the last place for a new one."""
        return math.hypot(*(own - self.places[-1].own)) >= self.config.every_m

    def reached(self, own: np.ndarray, state: np.ndarray, spread: np.ndarray) -> None:
        """A new place, with the state there and its covariance."""
        self._close(self.places[-1])
        self._put(own, state, spread)
        self._look_back(state, self.places[:-1])

    def all(self, state: np.ndarray) -> list[tuple[int, Vec3]]:
        """Every place with its running number, the oldest first. state is the newest one."""
        self._close(self.places[-1])
        self._look_back(state, self.places)
        return [(number, place.shown) for number, place in enumerate(self.places)]

    def _close(self, place: _Place) -> None:
        place.ahead = self.ahead.copy()
        place.back = np.linalg.solve(self.carry @ self.spread @ self.carry.T + self.grown, self.carry @ self.spread).T

    def _look_back(self, state: np.ndarray, places: list[_Place]) -> None:
        after = state
        for place in reversed(places):
            place.better = after = place.state + place.back @ (after - place.ahead)
            if math.dist(after[:3], place.shown) > self.config.notice_m:
                place.shown = _tuple(after)
            if np.abs(after - place.passed_on).max() < self.config.settled_m:
                return
            place.passed_on = after


def _tuple(state: np.ndarray) -> Vec3:
    return float(state[0]), float(state[1]), float(state[2])
