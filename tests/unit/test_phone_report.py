import json
from pathlib import Path
from typing import Any

from eval.phone_report import judge_phone

SCREEN = {"pictures": 100, "per_s": 4.0, "kbit_s": 200.0, "longest_gap_s": 1.0, "age_ms": 90, "worst_age_ms": 300}
NONE = {**SCREEN, "pictures": 0, "per_s": 0.0}
GOOD: dict[str, Any] = {"seconds": 60.0, "states": ["docked", "back"], "answers": [{"button": "recall", "progress": "confirmed", "why": "", "after_s": 0.3}], "markers": [],
                        "trail_points": 9, "kbit_s_without_pictures": 8.0, "screens": {"camera": SCREEN, "thermal": NONE}}


def failures(folder: Path, script: list[str], **changes: Any) -> list[str]:
    (folder / "phone.json").write_text(json.dumps({**GOOD, **changes}), encoding="utf-8")
    return judge_phone(folder, script)[1]


def test_a_good_flight(tmp_path: Path) -> None:
    assert failures(tmp_path, ["wait 5", "recall"]) == []


def test_everything_that_can_be_wrong(tmp_path: Path) -> None:
    assert judge_phone(tmp_path, ["recall"])[1] == ["the phone never got through"]
    assert failures(tmp_path, ["scout", "recall"]) == ["SCOUT was never answered"]
    assert failures(tmp_path, ["recall"], answers=[{"button": "recall", "progress": "refused", "why": "not flying", "after_s": 0.3}]) == ["RECALL: refused not flying"]
    assert failures(tmp_path, ["recall"], answers=[{"button": "recall", "progress": "confirmed", "why": "", "after_s": 4.0}]) == ["RECALL took 4.0 s"]
    assert failures(tmp_path, ["thermal", "recall"]) == ["no picture from the thermal camera"]
    assert failures(tmp_path, ["recall"], screens={"camera": {**SCREEN, "per_s": 0.4}, "thermal": NONE}) == ["only 0.4 camera pictures per second"]
    assert failures(tmp_path, ["recall"], kbit_s_without_pictures=130.0) == ["130.0 kbit/s without pictures"]
    assert failures(tmp_path, ["recall"], trail_points=0) == ["the page shows no trail"]
