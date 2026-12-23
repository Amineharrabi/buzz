"""Compare a vio_replay output with simulator truth: python -m eval.vio_report <estimate.csv> <truth.csv>"""

from __future__ import annotations

import csv
import json
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np

from eval.flight_report import measure_drift, read_truth, yaw_of


WINDOW_S = 1.0


def turn_back(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate world vectors into the frames given by the quaternions (w, x, y, z)."""
    w, u = q[:, :1], -q[:, 1:]
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


def error_by_quality(t: np.ndarray, p: np.ndarray, q: np.ndarray, data: np.ndarray) -> dict[str, list[float]]:
    """How wrong one second of movement is: median and 95th percentile in metres, by the worst match quality in it."""
    step = max(1, round(WINDOW_S / float(np.median(np.diff(data[:, 0])))))
    first, last = data[:-step], data[step:]
    at = [np.clip(np.searchsorted(t, part[:, 0]), 0, len(t) - 1) for part in (first, last)]
    true = turn_back(q[at[0]], p[at[1]] - p[at[0]])
    seen = turn_back(first[:, 4:8], last[:, 1:4] - first[:, 1:4])
    error = np.linalg.norm(true - seen, axis=1)
    worst = np.max(np.stack([data[i:len(data) - step + i, 11] for i in range(step + 1)]), axis=0).astype(int)
    names = ("good", "weak", "lost")
    return {names[k]: [round(float(np.percentile(error[worst == k], share)), 4) for share in (50, 95)] for k in range(3) if np.any(worst == k)}


def main() -> None:
    with Path(sys.argv[1]).open(encoding="utf-8") as file:
        data = np.array([[float(v) for v in row] for row in list(csv.reader(file))[1:]])
    t, p, q = read_truth(Path(sys.argv[2]))
    drift = measure_drift(t, p, yaw_of(q), data[:, 0], data[:, 1:4], yaw_of(data[:, 4:8]))
    tracking = data[:, 11].astype(int)
    print(json.dumps({**asdict(drift), "good": round(float(np.mean(tracking == 0)), 3), "weak": round(float(np.mean(tracking == 1)), 3),
                      "lost": round(float(np.mean(tracking == 2)), 3), "estimates": len(data),
                      "error_1s_m": error_by_quality(t, p, q, data)}))


if __name__ == "__main__":
    main()
