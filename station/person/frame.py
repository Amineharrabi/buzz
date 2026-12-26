"""How the operator's own frame lies on the map: a shift in x, y and z, and a turn, with their uncertainty.

Drone and operator start in one place, so at first the two frames are the same. Then the operator's own tracker drifts,
and radio ranges to the drone show how far. A plain Kalman filter over the four numbers would soon be far too sure of
itself, because the errors of ranges do not average out: the drone may be a little off its place on the map, and a wall or
the operator's own body makes ranges too long, both by the same amount for many seconds. So the filter estimates these too:

- how far the drone is off its place (three numbers), and how much longer the ranges are than the way (one number)
- which way the operator's tracker drifts now (two numbers, metres per metre walked). It goes on like that for a while
- what is in between: nothing, one wall, or more. One Kalman filter runs for each, and the ranges show which fits
- how good the operator's tracker is on this walk: as usual, or bad. Again one filter for each

This is the known IMM method (interacting multiple models). The answer is the mean of all filters, weighted by how well each fits.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from station.mapping.aligner import _yaw_matrix as yaw_matrix
from station.person.space import walls_at_random

PLACE, TURN, DRONE, EXTRA, DRIFT, SIZE = slice(0, 3), 3, slice(4, 7), 7, slice(8, 10), 10  # of the state
KNOWN = 4  # so many numbers, place and turn, are what this is all about
CLEAR, WALL, WALLS = 0, 1, 2  # kinds of what is in between


@dataclass(frozen=True)
class Between:
    """What can be between the two radios."""

    longer_m: float    # than the way, on average
    spread_m: float    # how much that differs from place to place
    least_m: float     # outside of these limits it must be something else
    most_m: float


@dataclass(frozen=True)
class FrameConfig:
    # The operator's own tracker
    drift_shares: tuple[float, ...] = (0.01, 0.05)   # of the way walked: usual, and in a bad case (estimates)
    drift_often: tuple[float, ...] = (0.2, 0.8)      # how likely each is. Nobody knows. With 0.9 and 0.1 it was too sure of itself on bad days, and
    #                                                  being too careful on good ones costs little
    drift_keeps_m: float = 30.0      # so far it goes on in about the same direction,
    drift_keeps_s: float = 90.0      # or for so long (guesses)
    height_part: float = 0.33        # height drifts this much of what the level position does (as for the drone)
    turn_per_root_s: float = 0.0027  # radians. Comes to 1.2 degrees after a minute and 2.7 after five (0.5 to 1 per minute, estimate)
    turn_per_root_m: float = 0.0005  # radians, for every root of a metre walked (guess)
    turn_per_turn: float = 0.01      # of the angle turned: the scale of the motion sensor is a little wrong (guess)
    # Ranges
    noise_m: float = 0.05            # from one range to the next (measured with a tag worn on the chest)
    clear: Between = Between(0.0, 0.08, -0.2, 0.25)   # 90% are below 0.16 m (measured)
    wall: Between = Between(0.44, 0.25, 0.10, 0.9)    # one concrete wall (measured: 0.44, spread 0.07. Other walls and slanting ways differ, guess)
    walls: Between = Between(2.0, 1.2, 0.5, 10.0)     # two or more, or another heavy detour (measured only as "metres")
    body: Between = Between(0.60, 0.30, 0.0, 1.5)     # the operator's own body, on top of the walls (measured: 0.60, spread 0.26, heavy tail)
    body_from: float = math.radians(75)          # off the way the chest faces, the body is in between (measured)
    body_edge: float = math.radians(12)          # how sharp that limit is (guess)
    limit_edge_m: float = 0.1        # how sharp the limits of what a wall can do are (guess)
    wall_every_m: float = 4.5        # on a straight line through a building (rooms of usual size, guess)
    strays: float = 0.01             # share of ranges that are nonsense (measured)
    strays_up_to_m: float = 10.0     # and how far off these may be
    strays_short: float = 1e-3       # so many of them are too short. Walls only make ranges longer
    # How long errors stay the same. Shorter times than the real ones would make the filter too sure of itself.
    pause_s: float = 0.24            # ranges closer together than this say nothing new
    walls_same_m: float = 16.0       # as many walls are in between until one of the two has moved so far (guess),
    same_m: float = 6.0              # and they make the way longer by the same amount for so far,
    same_s: float = 60.0             # or for so long,
    same_turn: float = math.radians(45)          # or until the operator has turned so far (guesses)
    jumps: float = 0.3               # through two walls or more, so many ranges have nothing to do with the one before (guess)
    news_m: float = 1.0              # a range says as much about what is in between as a new one if one of the two has moved so far since the last,
    news_s: float = 10.0             # or after so long. Before that it is mostly the same error again (guesses)
    drone_same_m: float = 5.0        # the drone's error stays about the same until it has flown so far (guess)
    drone_same_s: float = 120.0
    drone_least_m: float = 0.05      # nobody knows the drone's place better than this
    tracker_same_m: float = 300.0    # a tracker stays good or bad for so long
    forget_below: float = 0.01       # a filter that is less likely than this starts again from the others' answer
    # If the frame is lost
    refused_most: float = 6.0        # after so many ranges that fit nowhere, 1.5 seconds, the place must be wrong,
    refused_long: float = 0.1        # where one that is too long counts only so much, because a building can do that,
    lost_m: float = 1.0              # by about this much
    lost_turn: float = math.radians(5)
    portion_m: float = 0.1           # the uncertainty grows in steps of this length, so that swaying does not count as walking
    portion_s: float = 1.0
    start_m: float = 0.02            # how well the dock holds the drone at launch
    start_turn: float = math.radians(0.5)


@dataclass(frozen=True)
class _LastRange:
    time_s: float
    drone: np.ndarray
    drone_sigma_m: float
    side: float          # direction to the drone, from the way the chest faces


def _mean_of(weights: np.ndarray, means: np.ndarray, covs: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """One Gaussian with the mean and covariance of a mixture of several."""
    mean = weights @ means
    off = means - mean
    return mean, np.tensordot(weights, covs, axes=1) + (off * weights[:, None]).T @ off


def _density(off: np.ndarray, var: np.ndarray) -> np.ndarray:
    return np.exp(-0.5 * off**2 / var) / np.sqrt(2 * math.pi * var)


class Frame:
    """The state's place is where the anchor lies on the map. The anchor is a recent place of the operator in their own frame."""

    def __init__(self, own: np.ndarray, config: FrameConfig | None = None) -> None:
        c = self.config = config or FrameConfig()
        kinds, levels = (c.clear, c.wall, c.walls), len(c.drift_shares)
        # One filter for every kind of thing in between and every quality of the tracker.
        self.kind, self.level = np.repeat(np.arange(len(kinds)), levels), np.tile(np.arange(levels), len(kinds))
        self.drift = np.array(c.drift_shares)[self.level]
        self.drift_often = np.array(c.drift_often[:levels]) / sum(c.drift_often[:levels])
        self.same_kind, self.same_level = self.kind[:, None] == self.kind, self.level[:, None] == self.level
        self.longer, self.longer_var, self.least, self.most = np.array([(k.longer_m, k.spread_m**2, k.least_m, k.most_m) for k in kinds])[self.kind].T
        self.usual, self.usual_var = self.longer.copy(), self.longer_var.copy()  # the same with what the body adds
        self.share = walls_at_random(0.0, c.wall_every_m)[self.kind] * self.drift_often[self.level]
        self.mean, self.cov = np.zeros((len(self.kind), SIZE)), np.zeros((len(self.kind), SIZE, SIZE))
        self.mean[:, PLACE], self.mean[:, EXTRA] = own, self.longer
        self.cov[:] = np.diag([c.start_m**2] * 3 + [c.start_turn**2] + [0.0] * (SIZE - KNOWN))
        self.cov[:, EXTRA, EXTRA] = self.longer_var
        self.drift_var = self.drift**2 / 2          # in each of the two directions
        self.cov[:, range(8, 10), range(8, 10)] = self.drift_var[:, None]
        self.anchor, self.waited_s, self.turned = own.copy(), 0.0, 0.0
        self.walked_m = 0.0                         # since the last range
        self.body = 0.0                             # how likely the operator's body was in between
        self.last: _LastRange | None = None
        self.kinds = walls_at_random(0.0, c.wall_every_m)  # what was likely in between at the last range
        self.refused = 0.0
        self.now = self._now()                      # the answer: place and turn, and their covariance

    def _now(self) -> tuple[np.ndarray, np.ndarray]:
        return _mean_of(self.share, self.mean[:, :KNOWN], self.cov[:, :KNOWN, :KNOWN])

    def place(self, own: np.ndarray) -> np.ndarray:
        """A place in the operator's own frame, on the map."""
        state = self.now[0]
        return state[:3] + yaw_matrix(state[TURN]) @ (own - self.anchor)

    # ---- walking

    def walk(self, own: np.ndarray, seconds: float, at_once: bool = False, turned: float = 0.0) -> tuple[np.ndarray, np.ndarray] | None:
        """The operator is at another place in their own frame, and has turned by this angle. If that is worth a step, or one is wanted at once:
        how errors carry over, and what comes on top."""
        c = self.config
        step, self.waited_s, self.turned = own - self.anchor, self.waited_s + seconds, self.turned + abs(turned)
        far = math.hypot(*step)
        walks = at_once or far >= c.portion_m
        if not walks and self.waited_s < c.portion_s:
            return None
        cos, sin = np.cos(self.mean[:, TURN]), np.sin(self.mean[:, TURN])
        x, y = cos * step[0] - sin * step[1], sin * step[0] + cos * step[1]
        far = far if walks else 0.0
        self.mean[:, PLACE] += np.column_stack([x, y, np.full_like(x, step[2])])
        self.mean[:, :2] += far * self.mean[:, DRIFT]
        carry, keep = np.tile(np.eye(SIZE), (len(self.mean), 1, 1)), math.exp(-far / c.drift_keeps_m - self.waited_s / c.drift_keeps_s)
        carry[:, 0, TURN], carry[:, 1, TURN] = -y, x
        carry[:, range(2), range(8, 10)], carry[:, range(8, 10), range(8, 10)] = far, keep
        self.mean[:, DRIFT] *= keep
        level = self.drift**2 * c.drift_keeps_m * far  # what the drift comes to in the long run, where it goes this way and that
        turn = c.turn_per_root_s**2 * self.waited_s + c.turn_per_root_m**2 * far + c.turn_per_turn**2 * math.pi / 2 * self.turned  # a quarter turn has one error
        grown = np.stack([level, level, 2 * level * c.height_part**2, np.full_like(level, turn)], axis=1)
        self.cov = carry @ self.cov @ carry.transpose(0, 2, 1)
        self.cov[:, range(2, KNOWN), range(2, KNOWN)] += grown[:, 2:]
        self.cov[:, range(8, 10), range(8, 10)] += (1 - keep**2) * self.drift_var[:, None]
        self.anchor, self.waited_s, self.turned, self.walked_m = own.copy(), 0.0, 0.0, self.walked_m + far
        way = yaw_matrix(self.now[0][TURN]) @ step
        self.now = self._now()
        once = np.eye(KNOWN)
        once[0, TURN], once[1, TURN] = -way[1], way[0]
        return once, np.diag(self.share @ grown)

    def widen(self, metres: float, radians: float) -> np.ndarray:
        """The place may be further off than thought."""
        more = np.diag([metres**2, metres**2, (metres * self.config.height_part) ** 2, radians**2])
        self.cov[:, :KNOWN, :KNOWN] += more
        self.now = self._now()
        return more

    def jump(self, own: np.ndarray, turned: float) -> None:
        """The operator's tracker has started a new frame. The operator is still where they were."""
        self.mean[:, TURN] -= turned
        self.anchor = own.copy()
        self.now = self._now()

    # ---- ranges

    def ranged(self, time_s: float, own: np.ndarray, own_yaw: float, drone: np.ndarray, drone_sigma_m: float, distance_m: float,
               kinds: np.ndarray | None = None) -> bool:
        """One radio range from a place in the operator's own frame. False: it fits nowhere and was left out.

        kinds: how likely nothing, one wall, or more are in between, if the map says something about that."""
        if self.too_soon(time_s):
            return True
        news = self._age(time_s, own, own_yaw, drone, max(drone_sigma_m, self.config.drone_least_m), kinds)
        likely, taken, too_long = self._weigh_in(own, drone, distance_m)
        # While nobody moves, one wrong range after the other is wrong in the same way. That must not count as proof.
        self.share = self.share * likely**news
        self.share /= self.share.sum()
        believed = bool(self.share @ taken > 0.5)
        self.refused = max(0.0, self.refused - 2.0) if believed else self.refused + (self.config.refused_long if too_long else 1.0)
        self.now = self._now()
        return believed

    def too_soon(self, time_s: float) -> bool:
        """So close to the last one, a range says nothing new."""
        return self.last is not None and time_s < self.last.time_s + self.config.pause_s

    @property
    def lost(self) -> bool:
        return self.refused >= self.config.refused_most

    def _behind_the_body(self, way: np.ndarray, own_yaw: float) -> tuple[float, float]:
        """How likely the operator's body is in between, and the direction to the drone, from the way the chest faces."""
        c, (state, spread) = self.config, self.now
        side = math.remainder(math.atan2(way[1], way[0]) - own_yaw - state[TURN], 2 * math.pi)
        unsure = math.sqrt((spread[0, 0] + spread[1, 1]) / 2) / max(math.hypot(way[0], way[1]), 0.3)
        return 0.5 + 0.5 * math.erf((abs(side) - c.body_from) / math.hypot(c.body_edge, unsure) / math.sqrt(2)), side

    def _age(self, time_s: float, own: np.ndarray, own_yaw: float, drone: np.ndarray, drone_sigma_m: float, kinds: np.ndarray | None) -> float:
        """What was learnt from earlier ranges about the drone's error and about the walls is worth less, the more has changed since.
        Returns how much the next range can say about what is in between, 0 to 1."""
        c, way = self.config, drone - self.place(own)
        body, side = self._behind_the_body(way, own_yaw)
        if kinds is None:
            kinds = walls_at_random(math.hypot(*way), c.wall_every_m)
        same_drone = same_kind = same = more = 0.0
        news = 1.0
        if self.last:
            seconds, flown = max(time_s - self.last.time_s, 0.0), math.hypot(*(drone - self.last.drone))
            turned = abs(math.remainder(side - self.last.side, 2 * math.pi))
            same_drone = math.exp(-flown / c.drone_same_m - seconds / c.drone_same_s)
            same_kind = math.exp(-(flown + self.walked_m) / c.walls_same_m - seconds / c.same_s) * (1 - np.abs(kinds - self.kinds).sum() / 2)
            same = math.exp(-(flown + self.walked_m) / c.same_m - seconds / c.same_s - turned / c.same_turn)
            more = max(0.0, drone_sigma_m**2 - self.last.drone_sigma_m**2)
            news = 1 - math.exp(-(flown + self.walked_m) / c.news_m - seconds / c.news_s - turned / c.same_turn)
        self._age_part(DRONE, same_drone, 0.0, 0.0, (1 - same_drone**2) * drone_sigma_m**2 + same_drone**2 * more)
        self._age_between(same, body)
        self._mix(same_kind, kinds)
        self.last, self.walked_m, self.kinds = _LastRange(time_s, drone, drone_sigma_m, side), 0.0, kinds
        return news

    def _age_part(self, part: slice, keep: float, before: np.ndarray | float, usual: np.ndarray | float, more: np.ndarray | float) -> None:
        """Some numbers of the state return to what is usual for them, and get less certain."""
        self.mean[:, part] = usual + keep * (self.mean[:, part] - before)
        self.cov[:, part, :] *= keep
        self.cov[:, :, part] *= keep
        rows = range(part.start, part.stop)
        self.cov[:, rows, rows] += more

    def _age_between(self, same: float, body: float) -> None:
        """The way may be longer by another amount now, above all if the operator's body has come in between."""
        c, before = self.config, self.usual
        self.usual = self.longer + body * c.body.longer_m
        self.usual_var = self.longer_var + body * c.body.spread_m**2 + body * (1 - body) * c.body.longer_m**2
        keep = same * (1 - abs(body - self.body))
        self._age_part(slice(EXTRA, EXTRA + 1), keep, before[:, None], self.usual[:, None], (1 - keep**2) * self.usual_var[:, None])
        self.body = body

    def _mix(self, same: float, often: np.ndarray) -> None:
        """Every filter takes over a part of the others: what is in between may have changed since the last range."""
        c = self.config
        same_tracker = math.exp(-self.walked_m / c.tracker_same_m)
        kinds = same * self.same_kind + (1 - same) * often[self.kind]
        levels = same_tracker * self.same_level + (1 - same_tracker) * self.drift_often[self.level]
        joint = (self.share[:, None] * kinds * levels).T + 1e-300  # to, from
        # A filter that has long been wrong still follows the ranges, and its place ends up metres away. If nothing else fits for a
        # moment, that place would win. So such a filter does not go on from its own state. Compared only among equally good trackers.
        unlikely = self.share < c.forget_below * (self.same_level @ self.share)
        joint[unlikely, unlikely] *= 1e-6
        joint /= joint.sum()
        self.share = joint.sum(axis=1)
        part = joint / self.share[:, None]
        # What was known about the walls does not come along from another kind, nor the drift of a good tracker from that to a bad one. Those
        # filters start with what is usual. Means of products are easier to mix than covariances.
        walls, drift = part * self.same_kind, part * self.same_level
        new_walls, new_drift = 1 - walls.sum(axis=1), 1 - drift.sum(axis=1)
        products = self.cov + self.mean[:, :, None] * self.mean[:, None, :]
        mean, mixed = part @ self.mean, np.tensordot(part, products, axes=1)
        mean[:, EXTRA] = walls @ self.mean[:, EXTRA] + new_walls * self.usual
        mean[:, DRIFT] = drift @ self.mean[:, DRIFT]
        mixed[:, EXTRA] = walls @ products[:, EXTRA] + self.usual[:, None] * ((part - walls) @ self.mean)
        mixed[:, DRIFT] = np.tensordot(drift, products[:, DRIFT], axes=1)
        mixed[:, EXTRA, DRIFT] = (walls * self.same_level) @ products[:, EXTRA, DRIFT] + self.usual[:, None] * ((drift * ~self.same_kind) @ self.mean[:, DRIFT])
        mixed[:, DRIFT, EXTRA] = mixed[:, EXTRA, DRIFT]
        mixed[:, :, EXTRA], mixed[:, :, DRIFT] = mixed[:, EXTRA], mixed[:, DRIFT].transpose(0, 2, 1)
        mixed[:, EXTRA, EXTRA] = walls @ products[:, EXTRA, EXTRA] + new_walls * (self.usual**2 + self.usual_var)
        mixed[:, range(8, 10), range(8, 10)] += (new_drift * self.drift_var)[:, None]
        self.mean, self.cov = mean, mixed - mean[:, :, None] * mean[:, None, :]

    def _weigh_in(self, own: np.ndarray, drone: np.ndarray, distance_m: float) -> tuple[np.ndarray, np.ndarray, bool]:
        """The Kalman step of every filter. Returns how well the range fits each, which of them used it, and whether it is too long
        rather than too short."""
        c, mean, cov = self.config, self.mean, self.cov
        step, cos, sin = own - self.anchor, np.cos(mean[:, TURN]), np.sin(mean[:, TURN])
        arm = np.column_stack([cos * step[0] - sin * step[1], sin * step[0] + cos * step[1], np.full_like(cos, step[2])])
        away = mean[:, PLACE] + arm - drone - mean[:, DRONE]
        far = np.sqrt(np.einsum("ij,ij->i", away, away) + 1e-9)
        line = away / far[:, None]
        slope = np.column_stack([line, line[:, 1] * arm[:, 0] - line[:, 0] * arm[:, 1], -line, np.zeros((len(far), SIZE - EXTRA))])
        shared = np.einsum("ijk,ik->ij", cov, slope)
        along = np.einsum("ij,ij->i", slope, shared)
        # Close to the drone, places at the same distance lie on a circle and not on a line. The part of the uncertainty that lies
        # across the line of sight makes the expected range longer, and less certain.
        each = np.einsum("ikk->ik", cov)
        every = (each[:, PLACE] + each[:, DRONE] - 2 * cov[:, range(3), range(4, 7)]).sum(axis=1)
        across = np.maximum(every - along, 0.0)
        expected = np.sqrt(far**2 + across)
        flatter = far / expected
        both = flatter[:, None] * shared + cov[:, :, EXTRA]
        missed = distance_m - expected - mean[:, EXTRA]
        plain = flatter**2 * along + c.noise_m**2 + across**2 / (2 * expected**2)  # without what is known about the walls
        var = plain + 2 * flatter * shared[:, EXTRA] + each[:, EXTRA]
        fits, anew = _density(missed, var), self._density_anew(distance_m - expected, plain)
        other = anew > fits  # nothing learnt about the walls before helps with this range
        fits = (1 - c.strays) * np.maximum(fits, anew)
        stray = c.strays / c.strays_up_to_m * np.where(missed > 0, 1.0, c.strays_short)
        taken = fits > stray
        gain = both / var[:, None] * (taken & ~other)[:, None]
        # Through two walls or more, a range jumps by a metre from one place to the next. It must not move the operator.
        gain[np.ix_(self.kind == WALLS, np.arange(SIZE) != EXTRA)] = 0.0
        cross = gain[:, :, None] * both[:, None, :]
        self.mean = mean + gain * missed[:, None]
        self.cov = cov - cross - cross.transpose(0, 2, 1) + gain[:, :, None] * gain[:, None, :] * var[:, None, None]
        self._start_walls_anew(other & taken, distance_m - expected, plain)
        extra = self.mean[:, EXTRA]
        outside = np.maximum(np.maximum(self.least - extra, extra - self.most - self.body * c.body.most_m), 0.0)
        fits = fits * np.exp(-0.5 * (outside / c.limit_edge_m) ** 2)
        return np.maximum(fits, stray), taken, bool(self.share @ missed > 0)

    def _density_anew(self, longer_m: np.ndarray, var: np.ndarray) -> np.ndarray:
        """How well the range fits if it goes another way through several walls than the one before. The other kinds do not jump."""
        return np.where(self.kind == WALLS, self.config.jumps * _density(longer_m - self.usual, var + self.usual_var), 0.0)

    def _start_walls_anew(self, which: np.ndarray, longer_m: np.ndarray, var: np.ndarray) -> None:
        gain = self.usual_var / (var + self.usual_var)
        self.cov[which, EXTRA, :] = self.cov[which, :, EXTRA] = 0.0
        self.cov[which, EXTRA, EXTRA] = (self.usual_var * (1 - gain))[which]
        self.mean[which, EXTRA] = (self.usual + gain * (longer_m - self.usual))[which]

    # ---- depth pictures

    def fitted(self, state: np.ndarray, facts: np.ndarray, pull: np.ndarray) -> None:
        """A depth picture lies on the map: the state should be there, with this much information (inverse covariance), which may be
        nothing in some directions. pull is information times what is left to go from there."""
        inner = facts @ np.linalg.inv(np.eye(KNOWN) + self.cov[:, :KNOWN, :KNOWN] @ facts)
        left = pull - (self.mean[:, :KNOWN] - state) @ facts
        self.cov = self.cov - self.cov[:, :, :KNOWN] @ inner @ self.cov[:, :KNOWN, :]
        self.cov = (self.cov + self.cov.transpose(0, 2, 1)) / 2
        self.mean = self.mean + np.einsum("ijk,ik->ij", self.cov[:, :, :KNOWN], left)
        self.now = self._now()
