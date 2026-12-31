"""Portable bootstrap helper for isolated HAND20 optional runtime tracks.

Creates either:
1. A standalone virtual environment (``--venv <dir> --tracks mujoco,fcl,test``), or
2. A lightweight ``PYTHONPATH`` overlay (``--overlay <dir> --tracks fcl --python <base_py>``)
   that adds missing optional wheels (such as ``python-fcl``) without mutating an
   existing shared CAD virtual environment.

Uses ``uv`` when available and falls back to ``python -m venv`` / ``python -m pip``.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import platform
import shutil
import subprocess
import sys

TRACKS_DIR = Path(__file__).resolve().parent / "tracks"

TRACK_FILES: dict[str, str] = {
    "cad": "cad.txt",
    "test": "test.txt",
    "mujoco": "mujoco.txt",
    "fcl": "fcl.txt",
    "urdf": "urdf.txt",
    "gmsh": "gmsh.txt",
    "fea": "fea-linux-x86_64.txt",
}


def resolve_track_files(tracks: list[str]) -> list[Path]:
    files: list[Path] = []
    for name in tracks:
        if name not in TRACK_FILES:
            raise ValueError(
                f"Unknown installable track {name!r}; choose from {', '.join(TRACK_FILES)}"
            )
        path = TRACKS_DIR / TRACK_FILES[name]
        if not path.is_file():
            raise FileNotFoundError(f"Missing track manifest: {path}")
        files.append(path)
    return files


def build_commands(
    *,
    tracks: list[str],
    venv: Path | None = None,
    overlay: Path | None = None,
    base_python: str | None = None,
    use_uv: bool | None = None,
    no_deps: bool = False,
    allow_source: bool = False,
) -> list[list[str]]:
    if bool(venv) == bool(overlay):
        raise ValueError("Specify exactly one of --venv or --overlay")

    req_files = resolve_track_files(tracks)
    uv_bin = shutil.which("uv") if use_uv is not False else None
    if use_uv is True and not uv_bin:
        raise FileNotFoundError("uv was requested but is not on PATH")

    py = base_python or sys.executable
    cmds: list[list[str]] = []

    if venv is not None:
        venv_py = str(venv / "bin" / "python")
        if uv_bin:
            cmds.append([uv_bin, "venv", "--python", py, str(venv)])
            install = [uv_bin, "pip", "install", "--python", venv_py]
        else:
            cmds.append([py, "-m", "venv", str(venv)])
            install = [venv_py, "-m", "pip", "install"]
    else:
        assert overlay is not None
        if uv_bin:
            install = [uv_bin, "pip", "install", "--python", py, "--target", str(overlay)]
        else:
            install = [py, "-m", "pip", "install", "--target", str(overlay)]

    if not allow_source:
        install.extend(["--only-binary", ":all:"])
    if no_deps:
        install.append("--no-deps")
    for req in req_files:
        install.extend(["-r", str(req)])
    cmds.append(install)
    return cmds


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m tools.runtime.bootstrap",
        description="Bootstrap an isolated HAND20 venv or PYTHONPATH overlay for selected tracks.",
    )
    parser.add_argument(
        "--tracks",
        required=True,
        help=f"Comma-separated installable tracks ({','.join(TRACK_FILES)}).",
    )
    parser.add_argument("--venv", type=Path, default=None, help="Target isolated venv directory.")
    parser.add_argument(
        "--overlay",
        type=Path,
        default=None,
        help="Target PYTHONPATH overlay directory (does not modify base venv).",
    )
    parser.add_argument(
        "--python",
        dest="base_python",
        default=None,
        help="Explicit CPython 3.12 interpreter path.",
    )
    parser.add_argument(
        "--no-deps",
        action="store_true",
        help="Pass --no-deps (useful for single-wheel overlays such as python-fcl).",
    )
    parser.add_argument(
        "--allow-source",
        action="store_true",
        help="Allow source builds instead of enforcing --only-binary :all:.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print the planned commands without executing them.",
    )
    args = parser.parse_args(argv)
    tracks = [t.strip() for t in args.tracks.split(",") if t.strip()]

    if "fea" in tracks and sys.platform == "darwin" and platform.machine().lower() in ("arm64", "aarch64"):
        print(
            "Warning: 'fea' requires pypardiso/Intel MKL (Linux/Windows x86_64 wheels only). "
            "On Apple Silicon, run full 3D FEA solves on Linux x86_64.",
            file=sys.stderr,
        )

    cmds = build_commands(
        tracks=tracks,
        venv=args.venv,
        overlay=args.overlay,
        base_python=args.base_python,
        no_deps=args.no_deps,
        allow_source=args.allow_source,
    )
    for cmd in cmds:
        print("+", " ".join(cmd))
        if not args.dry_run:
            subprocess.run(cmd, check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
