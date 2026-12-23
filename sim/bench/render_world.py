"""World for the rendering benchmark: the empty room plus a fixed camera rig."""

from __future__ import annotations

import argparse
from pathlib import Path

from sim.worldgen.empty_room import generate, world_sdf

STEREO_SIZE = (640, 400)
STEREO_HZ = 30
TOF_SIZE = (224, 172)
TOF_HZ = 15
BASELINE_M = 0.05


def _camera(name: str, y: float) -> str:
    w, h = STEREO_SIZE
    return f"""
      <sensor name="{name}" type="camera">
        <pose>0 {y:.4f} 0 0 0 0</pose><always_on>1</always_on><update_rate>{STEREO_HZ}</update_rate><topic>/rig/{name}</topic>
        <camera><horizontal_fov>1.5</horizontal_fov><image><width>{w}</width><height>{h}</height><format>L8</format></image>
          <clip><near>0.03</near><far>30</far></clip>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.007</stddev></noise></camera>
      </sensor>"""


def rig_sdf() -> str:
    """A static stereo + ToF rig looking at a corner of the room."""
    w, h = TOF_SIZE
    return f"""
    <model name="rig"><static>true</static><pose>-1.5 -1 1.2 0 0 0.6</pose><link name="link">
      {_camera("left", BASELINE_M / 2)}{_camera("right", -BASELINE_M / 2)}
      <sensor name="tof" type="depth_camera"><always_on>1</always_on><update_rate>{TOF_HZ}</update_rate><topic>/rig/tof</topic>
        <camera><horizontal_fov>1.85</horizontal_fov><image><width>{w}</width><height>{h}</height><format>R_FLOAT32</format></image>
          <clip><near>0.05</near><far>5</far></clip></camera></sensor>
    </link></model>"""


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    args = parser.parse_args()
    generate(args.out_dir)  # writes the shared textures
    text = world_sdf(6.0, 5.0, 2.6, 0.004, extra=rig_sdf())
    # Factor 0 lets Gazebo run as fast as it can, so the result is a speed limit, not a cap.
    text = text.replace("<real_time_factor>1.0<", "<real_time_factor>0<")
    (args.out_dir / "render_bench.sdf").write_text(text, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
