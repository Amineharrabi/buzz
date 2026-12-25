"""The flight runner must notice a simulator that stops, because its own logs do not say so."""

from __future__ import annotations

from pathlib import Path

import pytest

from runner import flying
from runner.flying import Progress, _wait


def test_a_growing_file_is_not_frozen(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr(flying.time, "monotonic", lambda: now[0])
    path = tmp_path / "truth.csv"
    progress = Progress(path)
    for step in range(10):
        path.write_text("x" * (step + 1))
        now[0] += flying.FROZEN_S - 1
        assert not progress.stopped()


def test_silence_counts_only_after_the_first_line(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr(flying.time, "monotonic", lambda: now[0])
    path = tmp_path / "truth.csv"
    progress = Progress(path)
    now[0] = 100.0
    assert not progress.stopped()  # still loading the world
    path.write_text("x")
    assert not progress.stopped()
    now[0] += flying.FROZEN_S + 1
    assert progress.stopped()


def test_wait_tells_the_reasons_apart(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    now = [0.0]
    monkeypatch.setattr(flying.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(flying.time, "sleep", lambda s: now.__setitem__(0, now[0] + s))
    path = tmp_path / "truth.csv"
    path.write_text("x")
    assert _wait(lambda: True, Progress(path), 5, 1.0) == "done"
    assert _wait(lambda: False, Progress(path), 5, 1.0) == "late"
    assert _wait(lambda: False, Progress(path), 60, 1.0) == "frozen"
    began = now[0]
    assert _wait(lambda: False, Progress(tmp_path / "nothing"), 5, 0.5) == "late"
    assert 10 <= now[0] - began < 11  # half as fast, it takes twice as long
