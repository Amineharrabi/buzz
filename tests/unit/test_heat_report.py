from eval.heat_report import judge_heat
from sim.worldgen.scene import Heat, Scene


def building() -> Scene:
    """The dock at the origin, looking along x, so map and building are the same."""
    things = [Heat("ember", (5.0, 0.0, 0.2), (0.4, 0.4, 0.4), 60.0), Heat("machine", (9.0, 3.0, 0.3), (0.6, 0.6, 0.6), 25.0), Heat("sun_patch", (2.0, 4.0, 1.0), (1.2, 0.02, 0.8), 4.0)]
    return Scene(0, 1, 1, 1, 3, (0.0, 0.0, 0.0), 0.0, 0.0, 0.0, heat=things)


def test_a_marker_beside_something_warm_is_right() -> None:
    report = judge_heat(building(), [(5.0, 0.5)])
    assert (report.things, report.found, report.wrong, report.off_m) == (2, 1, 0, 0.3)


def test_a_sunny_wall_and_an_empty_place_are_wrong() -> None:
    assert judge_heat(building(), [(2.0, 4.0), (0.0, -5.0)]).wrong == 2


def test_two_markers_on_the_same_thing_are_counted() -> None:
    report = judge_heat(building(), [(5.0, 0.5), (5.0, -0.5)])
    assert (report.found, report.twice) == (1, 1)


def test_no_markers() -> None:
    assert judge_heat(building(), []).found == 0
