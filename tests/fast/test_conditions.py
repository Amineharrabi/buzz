"""The comparison of conditions and sizes: the same building in other light, and a wider drone that keeps its distance."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import pytest

from eval.conditions import CONDITIONS
from eval.summary import Flown, chart, page
from sim.airframes.spec import load
from sim.fastsim.mission import LIGHT, Mission, Plan, in_light
from sim.fastsim.together import Together
from sim.person.body import BodyConfig
from sim.worldgen.generate import make_world
from sim.worldgen.params import sample

FRAMES = Path(__file__).parents[2] / "config" / "airframes"


def test_only_light_and_air_change() -> None:
    scene = make_world(sample(4)).scene  # dusty by itself
    for light, (ambient, dust) in LIGHT.items():
        other = in_light(scene, light)
        assert other.solids == scene.solids and (other.ambient, other.dust) == (ambient, dust)
        assert bool(other.smoke) == (light == "dusty") and all((room.lamp == 0.0) == (light == "dark") for room in other.rooms)
    assert in_light(scene, "") is scene


@pytest.mark.parametrize(("name", "hull_m", "seat_m"), [("buzz_100", 0.055, 0.106), ("buzz_150", 0.080, 0.156)])
def test_everything_around_the_drone_follows_its_size(name: str, hull_m: float, seat_m: float) -> None:
    frame = load(FRAMES / f"{name}.toml")
    frame.validate()
    mission = Mission(make_world(sample(0)).scene, frame, Plan())
    assert mission.drone.model.hull_m == pytest.approx(hull_m)
    assert mission.commander.scout.config.clearance_m == pytest.approx(0.215 + hull_m)
    worn = Together(make_world(sample(0)).scene, frame, Plan(person="stand"))
    assert worn.wearer.config.seat_m == pytest.approx(seat_m)
    assert worn.wearer.config.board_x == pytest.approx(BodyConfig().board_x - (hull_m - 0.055))


def test_the_page_never_mixes_the_tiers_and_names_what_is_missing() -> None:
    one = Flown("normal", "10 cm", 0, True, 0.8, 4.0, 0.2, 0)
    fast = [replace(one, condition=c, size=s, world=w) for c in CONDITIONS for s in ("10 cm", "15 cm") for w in range(3)]
    text = page(fast, [], refused=1)
    assert "Not flown yet" in text and "came home in 15 of 15" in text and "In 1 missions the building has no way" in text
    full = page(fast, [replace(one, home=False)], refused=0)
    assert "| normal | 10 cm | 1 | 0 of 1 |" in full and "came home in 15 of 15" in full
    assert chart(fast).count("<circle") == 2 + 3 * 2 * len(CONDITIONS)
