"""Take one picture from each camera type and check it shows something."""

from __future__ import annotations

import argparse
import array
import base64
import json
import math
import os
import re
import subprocess
from pathlib import Path

from sim.worldgen.png import write_rgb


def grab_image(topic: str, env: dict[str, str]) -> tuple[int, int, bytes]:
    """Fetch one image. Returns width, height and raw pixel bytes."""
    out = subprocess.run(["gz", "topic", "-e", "-t", topic, "-n", "1", "--json-output"],
                         env=env, capture_output=True, text=True, timeout=30, check=True).stdout
    msg = json.loads(out)
    return int(msg["width"]), int(msg["height"]), base64.b64decode(msg["data"])


def check_images(camera_topic: str, tof_topic: str, env: dict[str, str], save_dir: Path | None) -> dict[str, float]:
    """Prove the cameras see the room. A broken GPU path can render plain black at full speed."""
    width, height, grey = grab_image(camera_topic, env)
    mean = sum(grey) / len(grey)
    contrast = (sum((v - mean) ** 2 for v in grey) / len(grey)) ** 0.5
    tof_w, tof_h, raw = grab_image(tof_topic, env)
    depth = array.array("f", raw)
    seen = [d for d in depth if math.isfinite(d)]
    if save_dir is not None:
        write_rgb(save_dir / "left.png", width, height, bytes(v for g in grey for v in (g, g, g)))
        shade = [min(255, int(d / 5.0 * 255)) if math.isfinite(d) else 0 for d in depth]
        write_rgb(save_dir / "tof.png", tof_w, tof_h, bytes(v for g in shade for v in (g, g, g)))
    if contrast < 5 or not seen:
        raise RuntimeError(f"cameras render no usable picture (contrast {contrast:.1f}, {len(seen)} depth pixels)")
    return {"image_mean": round(mean, 1), "image_contrast": round(contrast, 1),
            "tof_min_m": round(min(seen), 2), "tof_max_m": round(max(seen), 2)}


def renderer_from_log(home: Path) -> str:
    """Find which GPU or software renderer Ogre reports it is using."""
    log = home / ".gz" / "rendering" / "ogre2.log"
    if not log.exists():
        return "unknown (no Ogre log)"
    match = re.search(r"GL_RENDERER\s*=\s*(.+)", log.read_text(errors="replace"))
    return match.group(1).strip() if match else "unknown (not in log)"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="/drone/stereo/left")
    parser.add_argument("--tof", default="/drone/tof")
    parser.add_argument("--save", type=Path, required=True)
    args = parser.parse_args()
    result = {"renderer": renderer_from_log(Path.home()), **check_images(args.camera, args.tof, dict(os.environ), args.save)}
    (args.save / "cameras.json").write_text(json.dumps(result), encoding="utf-8")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
