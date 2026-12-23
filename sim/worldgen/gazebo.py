"""Write a Scene as a Gazebo world: one static model with exact collisions and textured meshes."""

from __future__ import annotations

from pathlib import Path

from sim.worldgen.mesh import Mesh, add_solid
from sim.worldgen.png import write_rgb
from sim.worldgen.scene import Scene, Solid
from sim.worldgen.textures import RGB, weathered

TEXTURE_SIZE = 512
WALL_LOOKS = 4
# look: (colour, contrast, cracks). Contrast 1 is a freshly painted wall with nothing to track.
LOOKS: dict[str, tuple[RGB, float, int]] = {
    "wall_0": ((168, 155, 140), 14, 10), "wall_1": ((145, 158, 162), 11, 6),
    "wall_2": ((165, 150, 152), 18, 16), "wall_3": ((152, 160, 144), 13, 9),
    "plain_wall": ((205, 203, 198), 1, 0), "floor": ((125, 118, 108), 17, 14),
    "ground": ((95, 100, 85), 28, 25), "concrete": ((130, 130, 128), 22, 20),
    "wood": ((120, 85, 55), 10, 4), "metal": ((60, 60, 65), 6, 0),
}


def write_textures(folder: Path) -> None:
    """Write the shared texture images once. They are the same for every world."""
    for i, (name, (colour, contrast, cracks)) in enumerate(LOOKS.items()):
        path = folder / f"{name}.png"
        if not path.exists():
            write_rgb(path, TEXTURE_SIZE, TEXTURE_SIZE, weathered(TEXTURE_SIZE, colour, contrast, cracks, seed=9000 + i))


def _look(solid: Solid) -> str:
    """Every piece of one wall gets the same look. A seam between pieces would be a false landmark."""
    if solid.material == "wall":
        along_x = solid.size[0] > solid.size[1]
        offset = solid.centre[1 if along_x else 0]
        return f"wall_{(solid.level * 5 + round(offset * 2) * 3 + along_x) % WALL_LOOKS}"
    return "floor" if solid.material == "ceiling" else solid.material


def meshes(scene: Scene) -> dict[str, Mesh]:
    """One mesh per look, so the renderer needs few draw calls."""
    out: dict[str, Mesh] = {}
    for index, solid in enumerate(scene.solids):
        if solid.material not in ("glass", "mirror"):
            add_solid(out.setdefault(_look(solid), Mesh()), solid, index)
    add_solid(out.setdefault("ground", Mesh()), scene.ground(), 0)
    return dict(sorted(out.items()))


def _numbers(values: tuple[float, ...]) -> str:
    return " ".join(f"{v:.4f}" for v in values)


def _collision(solid: Solid, index: int) -> str:
    if solid.shape == "box":
        shape = f"<box><size>{_numbers(solid.size)}</size></box>"
    else:
        shape = f"<cylinder><radius>{solid.size[0] / 2:.4f}</radius><length>{solid.size[2]:.4f}</length></cylinder>"
    return f'\n        <collision name="{solid.kind}_{index}"><pose>{_numbers(solid.centre + solid.rpy)}</pose><geometry>{shape}</geometry></collision>'


def _surface(look: str) -> str:
    return f"""
        <visual name="{look}">
          <geometry><mesh><uri>meshes/{look}.obj</uri></mesh></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.04 0.04 0.04 1</specular>
            <pbr><metal><albedo_map>../textures/{look}.png</albedo_map><roughness>0.9</roughness><metalness>0.0</metalness></metal></pbr></material>
        </visual>"""


def _mirror(solid: Solid, index: int) -> str:
    """Shiny grey, because Gazebo does not render reflections. The sensor model adds them to the depth camera."""
    colour = "0.75 0.78 0.8 1"
    return f"""
        <visual name="{solid.kind}_{index}"><pose>{_numbers(solid.centre + solid.rpy)}</pose>
          <geometry><box><size>{_numbers(solid.size)}</size></box></geometry>
          <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse><specular>0.9 0.9 0.9 1</specular></material></visual>"""


def _lamps(scene: Scene) -> str:
    out = []
    for i, room in enumerate(scene.rooms):
        if room.lamp <= 0:
            continue
        x, y = room.rect.centre
        z = (room.level + 1) * scene.level_height - 0.45
        reach = 0.5 * (room.rect.width ** 2 + room.rect.depth ** 2) ** 0.5 + 1.5
        b = room.lamp
        out.append(f"""
    <light name="lamp_{i}" type="point"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <diffuse>{0.9 * b:.3f} {0.87 * b:.3f} {0.8 * b:.3f} 1</diffuse><specular>0.05 0.05 0.05 1</specular>
      <attenuation><range>{reach:.2f}</range><constant>0.4</constant><linear>0.1</linear><quadratic>0.05</quadratic></attenuation>
      <cast_shadows>false</cast_shadows></light>""")
    return "".join(out)


def world_sdf(scene: Scene, name: str, step_s: float = 0.004) -> str:
    """The SDF text. The ground surface sits at z = 0 and the building's corner at the origin."""
    solids = "".join(_collision(s, i) for i, s in enumerate(scene.solids))
    surfaces = "".join(_surface(look) for look in meshes(scene))
    # Glass gets a collision but no visual. Gazebo's depth camera would see it as a wall, real ones look through it.
    mirrors = "".join(_mirror(s, i) for i, s in enumerate(scene.solids) if s.material == "mirror")
    a = scene.ambient
    sky = f"{min(1.0, a * 1.5):.3f} {min(1.0, a * 1.6):.3f} {min(1.0, a * 1.8):.3f} 1"
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- Generated by sim/worldgen from seed {scene.seed}. Do not edit by hand. -->
<sdf version="1.9">
  <world name="{name}">
    <physics type="ode">
      <max_step_size>{step_s}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>{round(1 / step_s)}</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene><ambient>{a} {a} {a} 1</ambient><background>{sky}</background><shadows>false</shadows><grid>false</grid></scene>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971</latitude_deg><longitude_deg>8.546164</longitude_deg><elevation>0</elevation>
    </spherical_coordinates>{_lamps(scene)}
    <model name="building">
      <static>true</static>
      <link name="structure">
        <collision name="ground"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>{solids}{surfaces}{mirrors}
      </link>
    </model>
  </world>
</sdf>
"""
