"""Export individual print-oriented editable solids and verify the reimported geometry."""

from __future__ import annotations

import csv
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from deskarm.geometry import ROOT

from .assembly import build
from .common import transform


def export_parts(design):
    folder = ROOT / "assembly/parts"
    folder.mkdir(exist_ok=True, parents=True)
    parts = {item.name: item for item in design.items if item.up}
    for name, item in sorted(parts.items()):
        path = folder / (name + ".step")
        solid = transform(item.shape, item.bed_pose())
        cq.exporters.export(solid, str(path))
    for path in folder.glob("*.step"):
        if path.stem not in parts:
            raise ValueError(f"Unexpected individual STEP {path.name}. Check obsolete parts.")


def check_parts(root: Path = ROOT):
    with (root / "print/parts.csv").open() as f:
        expected = {p["part"] for p in csv.DictReader(f)}
    files = {p.stem: p for p in (root / "assembly/parts").glob("*.step")}
    if set(files) != expected:
        raise ValueError(f"STEP to manifest mismatch {set(files) ^ expected}")
    worst = 0
    for name, path in sorted(files.items()):
        item = cq.importers.importStep(str(path)).val()
        if len(item.Solids()) != 1 or not item.isValid():
            raise ValueError(f"Invalid STEP solid {name}")
        stl = trimesh.load_mesh(root / "print/stl" / (name + ".stl"))
        box = item.BoundingBox()
        corners = np.array([[box.xmin, box.ymin, box.zmin], [box.xmax, box.ymax, box.zmax]])
        worst = max(worst, np.max(np.abs(corners - stl.bounds)))
        if (
            not np.allclose(corners, stl.bounds, atol=0.025, rtol=0.0)
            or abs(item.Volume() / stl.volume - 1) > 0.002
        ):
            raise ValueError(f"Individual STEP differs from STL {name}, {corners - stl.bounds}")
    print(
        f"Reimported {len(files)} single-solid STEP parts. Maximum STL bounds deviation {worst:.4f} mm."
    )


if __name__ == "__main__":
    export_parts(build())
    check_parts()
