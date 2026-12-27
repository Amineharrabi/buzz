"""World metadata (meta.json): the truth that sensor models and the evaluator read. The drone never sees it."""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path
from typing import Any

from sim.worldgen.params import WorldParams
from sim.worldgen.scene import Heat, Rect, Room, Scene, Smoke, Solid
from sim.worldgen.voxels import Reach

SCHEMA_VERSION = 1


def to_dict(scene: Scene, params: WorldParams, reach: Reach, attempt: int) -> dict[str, Any]:
    return {
        "schema_version": SCHEMA_VERSION,
        "seed": scene.seed,
        "attempt": attempt,
        "params": asdict(params),
        "size": [scene.width, scene.depth],
        "levels": scene.levels,
        "level_height": scene.level_height,
        "start": {"position": list(scene.start), "yaw": scene.start_yaw},
        "ambient": scene.ambient,
        "dust": scene.dust,
        "smoke": [asdict(s) for s in scene.smoke],
        "heat": [asdict(h) for h in scene.heat],
        "rooms": [{"level": r.level, "rect": list(asdict(r.rect).values()), "lamp": r.lamp, "textured": r.textured} for r in scene.rooms],
        "hazards": dict(sorted(scene.counts.items())),
        "reachable": {"share": reach.share, "per_level": list(reach.per_level)},
        "solids": [{"kind": s.kind, "shape": s.shape, "material": s.material, "level": s.level,
                    "centre": list(s.centre), "size": list(s.size), "rpy": list(s.rpy)} for s in scene.solids],
    }


def load_scene(path: Path) -> Scene:
    """Read a world back. Raises ValueError if the file was written by another version."""
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema_version") != SCHEMA_VERSION:
        raise ValueError(f"{path}: schema version {data.get('schema_version')}, expected {SCHEMA_VERSION}")
    return Scene(
        seed=data["seed"], width=data["size"][0], depth=data["size"][1], levels=data["levels"], level_height=data["level_height"],
        start=tuple(data["start"]["position"]), start_yaw=data["start"]["yaw"], ambient=data["ambient"], dust=data["dust"],
        rooms=[Room(r["level"], Rect(*r["rect"]), r["lamp"], r["textured"]) for r in data["rooms"]],
        solids=[Solid(s["kind"], s["shape"], tuple(s["centre"]), tuple(s["size"]), s["material"], tuple(s["rpy"]), s["level"]) for s in data["solids"]],
        smoke=[Smoke(tuple(s["centre"]), s["radius"], s["extinction"]) for s in data["smoke"]],
        counts=data["hazards"],
        heat=[Heat(h["kind"], tuple(h["centre"]), tuple(h["size"]), h["kelvin"], h["level"]) for h in data.get("heat", [])],  # none in files from before M7
    )
