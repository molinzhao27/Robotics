"""Named, colored, unfused STEP assembly with per-component readback."""

import re

import cadquery as cq
import numpy as np


def write_step(path, assembly, rows):
    assembly.export(str(path), unit="MM", mode="default")
    # OCCT embeds a wall-clock time in FILE_NAME. Use a reproducible epoch.
    with path.open("r+b") as stream:
        header = stream.read(512)
        stamp = re.search(rb"FILE_NAME\('[^']*','([0-9T:-]{19})'", header)
        if stamp:
            stream.seek(stamp.start(1))
            stream.write(b"1970-01-01T00:00:00")

    loaded = cq.Assembly.importStep(str(path), unit="MM")
    expected = {r["name"]: r for r in rows}
    counts = 0
    max_dist = max_vol = 0.0
    for shape, node, location, color in loaded:
        name = node.rsplit("/", 1)[-1]
        if name not in expected:
            raise ValueError(f"unexpected STEP component {node}")
        row = expected.pop(name)
        placed = shape.moved(location)
        solids = placed.Solids()
        if len(solids) != row["solids"] or not placed.isValid():
            raise ValueError(f"{name}: invalid STEP or changed solid count")
        counts += len(solids)
        # CadQuery may return a compound's colors on its constituent solids.
        colors = [color] if color else list(loaded.objects[name]._subshape_colors.values())
        rgb = cq.Color(row["color"]).toTuple()[:3]
        if not colors or any(not np.allclose(c.toTuple()[:3], rgb, atol=0.001) for c in colors):
            raise ValueError(f"{name}: missing or changed STEP color")
        dv = abs(placed.Volume(1e-6) - row["volume_mm3"])
        dc = np.linalg.norm(np.array(placed.Center().toTuple()) - row["center_mm"])
        if not np.isfinite(dv + dc) or dv > max(0.01, 1e-4 * row["volume_mm3"]) or dc > 0.01:
            raise ValueError(f"{name}: STEP volume changed by {dv:g} mm3, centroid by {dc:g} mm")
        max_vol, max_dist = max(max_vol, dv), max(max_dist, float(dc))
    if expected:
        raise ValueError(f"missing STEP components: {sorted(expected)}")
    return {"solids": counts, "max_volume_delta_mm3": max_vol, "max_center_delta_mm": max_dist}
