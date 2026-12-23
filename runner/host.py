"""Running things from the host. Uses only the Python standard library and Docker."""

from __future__ import annotations

import os
import shutil
import subprocess
from functools import cache
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / "eval" / "runs"
WORLDS = ROOT / "sim" / "worlds"
GPU_ARGS = ["--gpus", "all", "--device", "/dev/dxg", "-v", "/usr/lib/wsl:/usr/lib/wsl:ro", "-e", "LD_LIBRARY_PATH=/usr/lib/wsl/lib"]


def clean_path(path: str) -> str:
    """Drop stray quotes. One unbalanced quote hides every later entry from Docker's helper programs."""
    return path.replace('"', "") if os.name == "nt" else path


def child_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    """Environment for child processes, with a usable PATH."""
    return {**os.environ, "PATH": clean_path(os.environ.get("PATH", "")), **(extra or {})}


def run(args: list[str], env: dict[str, str] | None = None, timeout: float | None = None) -> subprocess.CompletedProcess[str]:
    """Run a command from the repository root and capture its output."""
    return subprocess.run(args, cwd=ROOT, env=child_env(env), text=True, encoding="utf-8",
                          errors="replace", capture_output=True, timeout=timeout)


def compose(project: str, *args: str, gpu: bool = False) -> list[str]:
    files = ["-f", "compose.yaml", *(["-f", "compose.gpu.yaml"] if gpu else [])]
    return ["docker", "compose", *files, "-p", project, *args]


@cache
def has_gpu() -> bool:
    """True if containers can reach an NVIDIA card through WSL. BUZZ_GPU=0 forces CPU rendering."""
    if os.environ.get("BUZZ_GPU") == "0" or shutil.which("nvidia-smi") is None:
        return False
    return run(["docker", "run", "--rm", "--network", "none", *GPU_ARGS, "--entrypoint", "test", "buzz/sim", "-e", "/dev/dxg"]).returncode == 0


def generate_worlds(out_dir: Path, first: int, count: int) -> subprocess.CompletedProcess[str]:
    out_dir.mkdir(parents=True, exist_ok=True)
    return run(["docker", "run", "--rm", "--network", "none", "-v", f"{ROOT}:/buzz:ro", "-v", f"{out_dir}:/worlds", "buzz/sim",
                "worlds", "/worlds", "--first", str(first), "--count", str(count)], timeout=600)


def world_name(seed: int | None) -> str:
    """Folder of a generated building, made on first use. Empty for the test room."""
    if seed is None:
        return ""
    name = f"seed_{seed:04d}"
    if not (WORLDS / name / "world.sdf").exists():
        result = generate_worlds(WORLDS, seed, 1)
        if result.returncode != 0:
            raise RuntimeError(result.stderr[-800:])
    return name
