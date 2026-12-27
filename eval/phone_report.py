"""What a phone got during a test flight, from the notes of eval/phone_client.py."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

MOST_KBIT_S = 100.0      # for everything but the pictures
LEAST_PER_S = 1.0        # pictures. Behind walls the radio has room for less than the 5 per second that the drone could send
SLOWEST_S = 1.5          # from the finger to the drone's answer on the page
LEAST_LOOKED_S = 8.0     # a shorter look says nothing about how many pictures come


def judge_phone(folder: Path, script: list[str]) -> tuple[list[str], list[str]]:
    """Returns report lines and failures."""
    notes = folder / "phone.json"
    if not notes.exists():
        return [], ["the phone never got through"]
    seen: dict[str, Any] = json.loads(notes.read_text(encoding="utf-8"))
    pressed = [step for step in script if not step.startswith("wait ") and step not in seen["screens"]]
    answers = {a["button"]: a for a in seen["answers"]}
    failures = [f"{button.upper()}: {answers[button]['progress']} {answers[button]['why']}".rstrip() if button in answers else f"{button.upper()} was never answered"
                for button in pressed if answers.get(button, {}).get("progress") != "confirmed"]
    failures += [f"{a['button'].upper()} took {a['after_s']} s" for a in seen["answers"] if a["after_s"] > SLOWEST_S]
    shown = {name: s for name, s in seen["screens"].items() if s["pictures"]}
    failures += [f"no picture from the {name} camera" for name in ("thermal",) if name in script and name not in shown] + ([] if shown else ["no picture at all"])
    failures += [f"only {s['per_s']} {name} pictures per second" for name, s in shown.items() if s["pictures"] / max(s["per_s"], 0.01) > LEAST_LOOKED_S and s["per_s"] < LEAST_PER_S]
    if seen["kbit_s_without_pictures"] > MOST_KBIT_S:
        failures.append(f"{seen['kbit_s_without_pictures']} kbit/s without pictures")
    if not seen["trail_points"]:
        failures.append("the page shows no trail")
    lines = ["phone: " + ", ".join(f"{a['button'].upper()} {a['progress']} after {a['after_s']} s" for a in seen["answers"]),
             f"phone: {seen['kbit_s_without_pictures']} kbit/s without pictures; " + ", ".join(
                 f"{name} {s['per_s']} per s, {s['kbit_s']} kbit/s, {s['age_ms']} ms old, {s['worst_age_ms']} at worst, longest gap {s['longest_gap_s']} s" for name, s in shown.items()),
             "phone: " + " > ".join(seen["states"])]
    return lines, failures
