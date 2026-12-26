"""Which of the operator's steps are on the air."""

from __future__ import annotations

from station.person.steps import StepsToSend

Places = list[tuple[int, tuple[float, float, float]]]


def trail(count: int, aside: float = 0.0, from_number: int = 0) -> Places:
    return [(n, (0.5 * n, aside if n >= from_number else 0.0, 0.0)) for n in range(count)]


def numbers(chosen: Places) -> list[int]:
    return [number for number, _ in chosen]


def test_new_steps_go_out_as_the_drone_asks_for_them() -> None:
    send = StepsToSend()
    assert numbers(send.choose(1.0, trail(20), 0)) == list(range(8))
    assert numbers(send.choose(1.5, trail(20), 8)) == list(range(8, 16))
    assert numbers(send.choose(2.0, trail(20), 20)) == []


def test_corrected_places_take_turns_with_new_ones() -> None:
    """A packet holds steps without gaps, so it is either the one or the other."""
    send, wanted, now, sent = StepsToSend(), 0, 0.0, []
    while wanted < 12:
        wanted = numbers(send.choose(now, trail(12), wanted))[-1] + 1
        now += 0.5
    for k in range(40):  # places 3 to 11 are corrected, and the operator walks on
        chosen = send.choose(now + 0.5 * k, trail(12 + k // 4, 0.4, 3), wanted)
        assert numbers(chosen) == list(range(chosen[0][0], chosen[0][0] + len(chosen))) if chosen else True
        sent.append(numbers(chosen)[:1])
        if chosen and chosen[0][0] == wanted:
            wanted = chosen[-1][0] + 1
    assert [3] in sent[:4] and [11] in sent and sent.count([3]) >= 3
    assert wanted == 12 + 39 // 4                       # nothing new was held up for good
    assert sent[-1] in ([], [wanted - 1], [wanted])
    assert send.choose(now + 99.0, trail(12, 0.4, 3), 12) == []  # and then it is quiet


def test_in_a_silent_radio_a_correction_waits() -> None:
    send = StepsToSend()
    send.choose(0.0, trail(5), 0)
    assert all(numbers(send.choose(2.0, trail(5, 0.4), 5)) == list(range(5)) for _ in range(100))  # the drone was last heard at 2.0
    assert numbers(send.choose(4.0, trail(5, 0.4), 5)) == []
