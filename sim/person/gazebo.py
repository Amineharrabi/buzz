"""Puts the operator into a Gazebo world, and says where the drone starts in the dock.

python3 -m sim.person.gazebo <folder>/<world>.sdf --script follow
changes that file, adds a mesh to <folder>/meshes and prints the drone's place as PX4_GZ_MODEL_POSE wants it. Run it on a copy of the world.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from sim.person.body import BodyConfig, black_mesh, parts, vest_mesh
from sim.person.mover import walk_config
from sim.person.walk import SCRIPTS, Walk, WalkConfig
from sim.worldgen.mesh import MATERIAL_FILE
from sim.worldgen.metadata import load_scene
from sim.worldgen.scene import Solid, Vec3

TOPIC = "/truth/operator"
MASS_KG = 80.0      # so heavy that the drone's 75 g do not matter
INERTIA = 10.0      # kg m2, for the same reason
DROP_M = 0.02       # the drone is let go this far above the seat, and slides into it
MESH, VEST = "operator_black", "operator_vest"
COLOURS = {"torso": "0.25 0.27 0.22", "head": "0.60 0.47 0.40", "leg": "0.16 0.17 0.22", "ledge": "0.12 0.12 0.12", "guide": "0.20 0.20 0.20",
           "board": "0.70 0.70 0.70"}  # any lighter, and the camera makes everything around it black


def _numbers(values: tuple[float, ...]) -> str:
    return " ".join(f"{v:.5f}" for v in values)


def _material(colour: str) -> str:
    return f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse><specular>0.02 0.02 0.02 1</specular></material>"


def _box(solid: Solid, config: BodyConfig) -> str:
    """What is seen of a part, and what can be touched. The legs cannot: feet would catch on rubble that a person steps over."""
    part = solid.kind.split("_")[1]
    shape = f"<pose>{_numbers(solid.centre + solid.rpy)}</pose><geometry><box><size>{_numbers(solid.size)}</size></box></geometry>"
    slide = config.guide_friction
    surface = f"<surface><friction><ode><mu>{slide}</mu><mu2>{slide}</mu2></ode></friction></surface>" if part == "guide" else ""
    solid_too = "" if part == "leg" else f'\n        <collision name="{solid.kind}_touch">{shape}{surface}</collision>'
    return f'\n        <visual name="{solid.kind}">{shape}{_material(COLOURS[part])}</visual>{solid_too}'


def model_sdf(place: tuple[Vec3, float], config: BodyConfig = BodyConfig(), plugin: str = "") -> str:
    """The operator as a Gazebo model whose origin is the dock pose. Its true pose is published on /truth/operator."""
    boxes = "".join(_box(s, config) for s in parts(config))
    return f"""
    <model name="operator">
      <pose>{_numbers((*place[0], 0.0, 0.0, place[1]))}</pose>
      <link name="body">
        <gravity>false</gravity>
        <inertial><mass>{MASS_KG}</mass><inertia><ixx>{INERTIA}</ixx><iyy>{INERTIA}</iyy><izz>{INERTIA}</izz></inertia></inertial>{boxes}
        <visual name="markers"><geometry><mesh><uri>meshes/{MESH}.obj</uri></mesh></geometry>{_material("0.02 0.02 0.02")}</visual>
        <visual name="vest"><geometry><mesh><uri>meshes/{VEST}.obj</uri></mesh></geometry>{_material("0.07 0.08 0.06")}</visual>
      </link>
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher"><dimensions>3</dimensions>
        <odom_topic>{TOPIC}</odom_topic><odom_covariance_topic>{TOPIC}_with_covariance</odom_covariance_topic></plugin>{plugin}
    </model>"""


def mover_plugin(scene: Path, script: str, seed: int, start_s: float) -> str:
    return f"""
      <plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader"><module_name>sim.person.mover</module_name>
        <scene>{scene}</scene><script>{script}</script><seed>{seed}</seed><start_s>{start_s}</start_s></plugin>"""


def add_operator(world: Path, script: str, seed: int = 0, start_s: float = WalkConfig.start_s, config: BodyConfig = BodyConfig(),
                 extra: str = "") -> Walk:
    """Write the operator into a world file. Its building is read from meta.json next to it. Raises NoWay if the script does not work there."""
    meta = world.resolve().parent / "meta.json"
    walk = Walk(load_scene(meta), script, seed, walk_config(start_s))
    text = world.read_text(encoding="utf-8")
    if '<model name="operator">' in text:
        raise ValueError(f"{world} already has an operator")
    model = model_sdf(walk.place(0.0), config, mover_plugin(meta, script, seed, start_s))
    meshes = world.parent / "meshes"
    meshes.mkdir(exist_ok=True)
    (meshes / f"{MESH}.obj").write_text(black_mesh(config).text(), encoding="utf-8", newline="\n")
    (meshes / f"{VEST}.obj").write_text(vest_mesh(config).text(), encoding="utf-8", newline="\n")
    (meshes / "surface.mtl").write_text(MATERIAL_FILE, encoding="utf-8", newline="\n")
    world.write_text(text.replace("</world>", f"{model.lstrip()}{extra}\n  </world>"), encoding="utf-8", newline="\n")
    return walk


def drone_start(walk: Walk) -> str:
    """The drone in the dock, nose away from the operator: x,y,z,roll,pitch,yaw."""
    (x, y, z), yaw = walk.place(0.0)
    return ",".join(f"{v:.4f}" for v in (x, y, z + DROP_M, 0.0, 0.0, math.remainder(yaw, 2 * math.pi)))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("world", type=Path)
    parser.add_argument("--script", choices=SCRIPTS, default="stand")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--start", type=float, default=WalkConfig.start_s, help="simulation time at which the operator sets off, in seconds")
    args = parser.parse_args()
    print(drone_start(add_operator(args.world, args.script, args.seed, args.start)))


if __name__ == "__main__":
    main()
