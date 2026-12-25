"""The station's end of the link: order, confirmation, and requests that must get through."""

from __future__ import annotations

import link_pb2
import pytest

from station.commander import Kind, Request
from station.radio import RadioEnd


STATION, DRONE = 5, 6  # the numbers of their starts


def scan(seq: int, drone: int = DRONE) -> bytes:
    message = link_pb2.ToStation(drone=drone)
    message.scan.seq = seq
    return bytes(message.SerializeToString())


def status(time_s: float, request_id: int = 0, phase: str = "idle", drone: int = DRONE) -> bytes:
    message = link_pb2.ToStation(drone=drone)
    message.status.time_s, message.status.request_id, message.status.phase = time_s, request_id, phase
    return bytes(message.SerializeToString())


def sent(end: RadioEnd, now_s: float) -> link_pb2.ToDrone | None:
    packet = end.packet(now_s)
    return link_pb2.ToDrone.FromString(packet) if packet else None


def test_scans_come_out_in_order_and_once() -> None:
    end, out = RadioEnd(STATION), []
    for seq in (0, 2, 1, 1, 4, 5, 0, 3):
        out += [s.seq for s in end.receive(scan(seq), 1.0)]
    assert out == [0, 1, 2, 3, 4, 5]


def test_it_says_what_is_missing() -> None:
    end = RadioEnd(STATION)
    for seq in (0, 1, 3, 6):
        end.receive(scan(seq), 1.0)
    have = sent(end, 1.0).have
    assert have.next == 2
    assert have.beyond == 0b1001  # 3 and 6


def test_an_old_status_does_not_replace_a_newer_one() -> None:
    end = RadioEnd(STATION)
    end.receive(status(5.0, phase="returning"), 1.0)
    end.receive(status(4.5, phase="going"), 1.1)
    assert end.status(1.2).phase == "returning"


def test_after_silence_the_last_status_no_longer_counts() -> None:
    end = RadioEnd(STATION)
    end.receive(status(5.0), 1.0)
    assert end.status(2.0) is not None
    assert end.status(4.0) is None


def test_a_request_is_repeated_until_it_is_answered() -> None:
    end = RadioEnd(STATION)
    end.receive(status(1.0), 1.0)
    end.ask(Request(7, Kind.GO_TO, (1.0, 2.0, 3.0), 0.5))
    times = [t / 100 for t in range(100, 200) if (m := sent(end, t / 100)) and m.HasField("request")]
    assert times[0] == 1.0
    assert 5 <= len(times) <= 8
    end.receive(status(2.0, request_id=7), 2.0)
    assert not any(m.HasField("request") for t in range(200, 300) if (m := sent(end, t / 100)))


def test_recall_goes_before_a_goal_that_is_still_waiting() -> None:
    end = RadioEnd(STATION)
    end.receive(status(1.0), 1.0)
    end.ask(Request(7, Kind.GO_TO, (1.0, 2.0, 3.0)))
    end.ask(Request(8, Kind.GO_HOME))
    end.ask(Request(7, Kind.GO_TO, (1.0, 2.0, 3.0)))  # somebody was slow
    assert sent(end, 1.0).request.kind == link_pb2.Request.GO_HOME


@pytest.mark.parametrize(("kind", "kept"), [(Kind.GO_HOME, True), (Kind.LAND, True), (Kind.GO_TO, False), (Kind.RESUME, False)])
def test_only_the_urgent_ones_wait_for_the_radio(kind: Kind, kept: bool) -> None:
    end = RadioEnd(STATION)
    end.receive(status(1.0), 1.0)
    end.ask(Request(7, kind, (1.0, 0.0, 1.0) if kind is Kind.GO_TO else None))
    later = [m for t in range(100, 3000) if (m := sent(end, t / 100)) and t > 2900]
    assert any(m.HasField("request") for m in later) == kept


def test_nonsense_is_ignored() -> None:
    end = RadioEnd(STATION)
    assert end.receive(b"\xff\xff\xff", 1.0) == []
    assert end.receive(b"", 1.0) == []
    assert end.spoiled == 2 and not end.connected(1.0)


def test_after_a_gap_scans_do_not_make_the_old_status_true_again() -> None:
    end = RadioEnd(STATION)
    end.receive(status(5.0), 1.0)
    end.ask(Request(7, Kind.GO_TO, (1.0, 0.0, 1.0)))
    end.receive(scan(0), 20.0)
    assert end.connected(20.1) and end.status(20.1) is None
    assert not sent(end, 20.1).HasField("request")
    end.receive(status(24.0), 20.2)
    assert end.status(20.3).time_s == 24.0


def test_a_restarted_drone_counts_from_zero_again() -> None:
    end = RadioEnd(STATION)
    assert sent(end, 0.0).have.drone == 0
    for seq in range(3):
        end.receive(scan(seq), 1.0)
    end.receive(status(300.0, phase="done"), 1.0)
    assert [s.seq for s in end.receive(scan(0, drone=9), 2.0)] == [0]
    assert end.status(2.0) is None  # what the drone said before no longer counts
    end.receive(status(1.0, phase="wait_estimate", drone=9), 2.1)
    assert end.status(2.1).phase == "wait_estimate"
    assert end.receive(scan(3), 2.2) == []  # a late one from before the restart
    have = sent(end, 2.2).have
    assert (have.station, have.drone, have.next) == (STATION, 9, 1)
