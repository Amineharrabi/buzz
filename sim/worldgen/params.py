"""World settings. Each seed draws its own mix, and every value can also be set by hand."""

from __future__ import annotations

import random
from dataclasses import dataclass


@dataclass(frozen=True)
class WorldParams:
    seed: int
    width: float = 10.0           # metres, multiple of 0.5
    depth: float = 8.0
    levels: int = 1
    level_height: float = 2.8     # floor to floor
    room_target_m2: float = 14.0
    extra_door_chance: float = 0.3
    missing_door_chance: float = 0.6
    closed_door_chance: float = 0.1
    broken_wall_chance: float = 0.3    # per wall
    collapsed_floor_chance: float = 0.5  # per upper floor or roof
    rubble_piles: int = 2
    hanging_wires: int = 4
    rebar_chance: float = 0.7          # around each collapsed section
    window_chance: float = 0.4         # per stretch of outer wall
    broken_glass_chance: float = 0.4
    glass_partitions: int = 0
    mirrors: int = 0
    plain_room_chance: float = 0.2     # rooms with nothing for visual odometry to track
    lamp_chance: float = 0.6
    ambient: float = 0.3               # 0 is pitch dark, 0.4 is a normally lit room
    dust: float = 0.0                  # light extinction per metre, 0.3 is thick dust
    smoke_clouds: int = 0

    def validate(self) -> None:
        """Raise ValueError for settings that cannot produce a building."""
        if self.width < 5 or self.depth < 5 or self.width % 0.5 or self.depth % 0.5:
            raise ValueError("width and depth must be at least 5 m and multiples of 0.5 m")
        if not 1 <= self.levels <= 4:
            raise ValueError("levels must be 1 to 4")
        if not 2.4 <= self.level_height <= 4.0:
            raise ValueError("level height must be 2.4 to 4.0 m")
        for name, value in vars(self).items():
            if name.endswith("_chance") and not 0 <= value <= 1:
                raise ValueError(f"{name} must be between 0 and 1")
        if min(self.dust, self.ambient) < 0 or min(self.rubble_piles, self.hanging_wires, self.mirrors, self.glass_partitions, self.smoke_clouds) < 0:
            raise ValueError("amounts cannot be negative")


def sample(seed: int) -> WorldParams:
    """Draw a varied building for a seed. Levels, light and dust cycle, so any run of seeds covers them all."""
    rng = random.Random(f"params-{seed}")
    levels = (1, 2, 1, 2, 3, 2)[seed % 6]
    light = ("lit", "dim", "dark", "lit")[seed % 4]
    lamp_chance, ambient = {"lit": (0.9, 0.35), "dim": (0.4, 0.08), "dark": (0.0, 0.012)}[light]
    dusty = seed % 3 == 1
    return WorldParams(
        seed=seed,
        width=rng.randint(17, 26) / 2, depth=rng.randint(14, 21) / 2, levels=levels,
        room_target_m2=rng.uniform(10, 20),
        extra_door_chance=rng.uniform(0.1, 0.5),
        missing_door_chance=rng.uniform(0.3, 0.9), closed_door_chance=rng.uniform(0.0, 0.2),
        broken_wall_chance=rng.uniform(0.1, 0.6), collapsed_floor_chance=rng.uniform(0.4, 0.9),
        rubble_piles=rng.randint(1, 4), hanging_wires=rng.randint(2, 9),
        glass_partitions=rng.randint(0, 2), mirrors=rng.randint(0, 2),
        plain_room_chance=rng.uniform(0.1, 0.4),
        lamp_chance=lamp_chance, ambient=ambient,
        dust=round(rng.uniform(0.08, 0.35), 3) if dusty else 0.0,
        smoke_clouds=rng.randint(1, 2) if dusty else 0,
    )
