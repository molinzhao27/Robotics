"""Screen the neutral middle digit's actual arm sections under a 2 N tip load."""
import csv

import numpy as np

from handcad import skeleton as sk


def screen(parts):
    import cadquery as cq
    from handcad.core import place

    # Cut beyond the boss and screw clearances, before the rail turns.
    plane = cq.Face.makePlane(16., 20., (11.85, 7., 0), (0, 1, 0))
    for j in sk.joints():
        if j.digit != "middle":
            continue
        local = np.linalg.inv(sk.drive_frame(j.name))
        tip = (local @ np.r_[sk.tips()["middle"], 1])[:3]
        sections = []
        for p in parts:
            if p.group == "finger" and p.link == j.child and p.process == "machine":
                cut = place(p.shape, local).intersect(plane)
                if cut.Area() > 1e-6:
                    sections.append((p.name, cut))
        if len(sections) != 1:
            raise ValueError(f"Check section geometry at {j.name}")
        name, section = sections[0]
        bounds = section.BoundingBox()
        t, w = bounds.xlen, bounds.zlen
        if not (np.isclose(section.Area(), t*w) and np.isclose(t, 1.6)):
            raise ValueError(f"{name} needs a non-rectangular section model")
        # Local axes x across plate thickness, y along rail, z across width.
        r = tip - np.array(section.Center().toTuple())
        for case, load in (("tip", (0, 0, 2)), ("side", (2, 0, 0))):
            mx, my, mz = np.cross(r, local[:3, :3] @ load)
            stress = 6*abs(mx)/(t*w*w) + 6*abs(mz)/(w*t*t)
            yield dict(part=name, case=case, thickness_mm=t, width_mm=w,
                       Mx_Nmm=mx, twist_Nmm=my, Mz_Nmm=mz, bending_MPa=stress)


def write(path, parts):
    rows = list(screen(parts))
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: round(v, 5) if isinstance(v, float) else v
                             for k, v in row.items()})


def pad_geometry(parts):
    """Largest palmar flat on each grip or exposed core. No compliance inferred."""
    from handcad.core import face_approach

    f = sk.frames()
    pads, faces = {}, {}
    for d in sk.DIGITS:
        k = [j.child for j in sk.joints() if j.digit == d][-1]
        tips = {p.name: p for p in parts if p.link == k}
        part = tips.get(k + "_grip", tips[k + "_tip"])
        candidates = [face for face in part.shape.Faces() if face.geomType() == "PLANE"
                      and np.dot(face.normalAt().toTuple(), f[k][:3, 2]) < -.99999]
        face = max(candidates, key=lambda v: v.Area())
        point = np.linalg.solve(f[k], [*face.Center().toTuple(), 1])
        pads[d] = dict(part=part.name, local_mm=point[:3].round(6).tolist(), area_mm2=round(face.Area(), 6))
        faces[d] = (face, k)
    return dict(pads=pads, pinch=face_approach(*faces["index"], *faces["thumb"], "pinch"))
