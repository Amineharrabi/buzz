import link_pb2

from station.pictures import DroneClock, Pictures


def part(number: int, index: int, parts: int, data: bytes) -> link_pb2.Picture:
    return link_pb2.Picture(number=number, time_s=float(number), kind=link_pb2.Picture.VIDEO, part=index, parts=parts, data=data)


def test_parts_become_a_picture_in_any_order() -> None:
    pictures = Pictures()
    assert not pictures.take(part(1, 1, 2, b"b"))
    assert pictures.take(part(1, 0, 2, b"a"))
    assert pictures.newest and pictures.newest.jpeg == b"ab"


def test_a_picture_with_a_missing_part_is_forgotten() -> None:
    pictures = Pictures()
    pictures.take(part(1, 0, 2, b"a"))
    assert pictures.take(part(2, 0, 1, b"new"))
    assert not pictures.take(part(1, 1, 2, b"b"))  # too late
    assert pictures.newest and pictures.newest.number == 2


def test_nonsense_is_left_out() -> None:
    pictures = Pictures()
    assert not pictures.take(part(1, 3, 2, b"x")) and not pictures.take(part(1, 0, 0, b"x")) and not pictures.take(part(1, 0, 1000, b"x"))


def test_age_is_what_a_packet_took_longer_than_the_quickest() -> None:
    clock = DroneClock()
    for i in range(10):
        clock.heard(100.0 + i, 5000.03 + i + (0.4 if i == 5 else 0.0))
    assert abs(clock.age(110.0, 5010.33) - 0.3) < 1e-6
    assert clock.age(111.0, 5010.9) == 0.0  # never from the future


def test_a_clock_that_runs_a_little_slower_is_followed() -> None:
    clock = DroneClock(lately_s=15.0)
    for i in range(600):
        clock.heard(0.999 * i, float(i))  # after ten minutes it is 0.6 s behind
    assert clock.age(0.999 * 600, 600.0) < 0.05
