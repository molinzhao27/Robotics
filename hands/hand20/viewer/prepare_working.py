"""Prepare a private copy of the verified motion sources and the 416 viewer."""
from pathlib import Path
import argparse
import runpy
import shutil


def prepare(root: Path, stage: Path) -> None:
    if root == stage or root in stage.parents:
        raise ValueError("Choose a fresh directory outside the hand20 tree")
    replay = runpy.run_path(str(root / "tools/replay_motion/rebuild.py"))
    geo, _ = replay["prepare"](root, stage)
    shutil.copytree(root / "viewer", stage / "viewer",
                    ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo"))
    print("Prepared viewer with", len(geo["source_sha256"]), "verified reach inputs")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", type=Path, help="Fresh directory outside the source tree")
    prepare(Path(__file__).resolve().parents[1], parser.parse_args().stage.resolve())
