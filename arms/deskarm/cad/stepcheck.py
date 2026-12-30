"""Read back each neutral-format CAD export, including all hardware proxies."""

from __future__ import annotations

import json

import cadquery as cq
import numpy as np
import trimesh

from deskarm.geometry import ASSEMBLIES, ROOT


def check(label):
    file = ROOT / "assembly" / (label + ".step")
    proxy = trimesh.load_scene(file.with_suffix(".glb"))
    step = cq.importers.importStep(str(file))
    shape = cq.Compound.makeCompound(step.vals())
    if not shape.isValid():
        invalid = [k for k, v in enumerate(shape.Solids()) if not v.isValid()]
        raise ValueError(f"{file.name} contains invalid solids {invalid}")
    # The glTF is a tessellated version, with a small per-face chord tolerance.
    gl = proxy.to_geometry()
    gl.apply_scale(1000)
    gl.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    b = shape.BoundingBox()
    bounds = np.array([[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]])
    delta = np.max(np.abs(bounds - gl.bounds))
    discrepancy = abs(gl.volume / shape.Volume() - 1)
    if discrepancy > 0.002 or delta > 0.06:
        raise ValueError(f"assembly mismatch {delta:.4f} mm, volume error {discrepancy:.5g}")
    return dict(
        file=file.name,
        solids=len(shape.Solids()),
        mesh_parts=len(proxy.geometry),
        bounds_error_mm=round(float(delta), 4),
        relative_volume_error=round(float(discrepancy), 6),
    )


if __name__ == "__main__":
    for name in ASSEMBLIES:
        print(json.dumps(check(name)), flush=True)
