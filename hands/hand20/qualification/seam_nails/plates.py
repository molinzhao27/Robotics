"""Unsliced 3MF inputs: the finished tools laid out on the bed, geometry only, no printer settings."""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import numpy as np
import trimesh

from .source import DIGITS, PROVISIONAL, UNPOWERED

BED, EDGE, SPACE = 260., 10., 8.         # Kobra X bed, clear margin and least room between parts, mm
KINDS = ("form", "gauge")
PLATES = {"middle_trial": ("middle",), "remaining_eight": tuple(d for d in DIGITS if d != "middle"), "all_ten": DIGITS}
NS = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
TYPES = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
         '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
         '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
RELS = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')


def _load(path):
    m = trimesh.load(path, force="mesh", process=False)
    m.merge_vertices()
    return m


def names(plate):
    return [f"{d}_{k}" for k in KINDS for d in PLATES[plate]]


def write(path, stl, plate, unit="millimeter", scale=1.):
    """`unit` and `scale` exist only so the checker can make deliberately wrong files."""
    meshes = {n: _load(Path(stl) / f"{n}.stl") for n in names(plate)}
    cols = len(PLATES[plate])
    cell = np.max([m.extents[:2] for m in meshes.values()], 0) + SPACE
    objects, items = [], []
    for k, (n, m) in enumerate(meshes.items()):
        row, col = divmod(k, cols)
        at = BED / 2 + cell * [col - (cols - 1) / 2, .5 - row] - m.bounds[:, :2].mean(0)
        v = "".join('<vertex x="%.9g" y="%.9g" z="%.9g"/>' % tuple(p) for p in np.float32(m.vertices))
        t = "".join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(f) for f in m.faces)
        objects.append(f'<object id="{k + 1}" name="{n}" type="model"><mesh><vertices>{v}</vertices><triangles>{t}</triangles></mesh></object>')
        items.append(f'<item objectid="{k + 1}" transform="{scale:g} 0 0 0 {scale:g} 0 0 0 {scale:g} {at[0]:.4f} {at[1]:.4f} 0"/>')
    model = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="{unit}" xml:lang="en-US" xmlns="{NS}">'
             f'<metadata name="Title">HAND20 Seam nail tools, {plate}</metadata>'
             f'<metadata name="Description">{PROVISIONAL} {UNPOWERED} Geometry only, not sliced.</metadata>'
             f'<resources>{"".join(objects)}</resources><build>{"".join(items)}</build></model>')
    with ZipFile(path, "w") as z:            # fixed dates, so the same tools give the same file
        for name, text in (("[Content_Types].xml", TYPES), ("_rels/.rels", RELS), ("3D/3dmodel.model", model)):
            info = ZipInfo(name, (2000, 1, 1, 0, 0, 0))
            info.compress_type = ZIP_DEFLATED
            z.writestr(info, text)


def check(path, stl, plate) -> dict:
    """Read the written file back and compare it with the STL files."""
    with ZipFile(path) as z:
        clean = sorted(z.namelist()) == ["3D/3dmodel.model", "[Content_Types].xml", "_rels/.rels"]
        root = ET.fromstring(z.read("3D/3dmodel.model"))
    q = {"m": NS}
    obj = {o.get("id"): o for o in root.iterfind(".//m:object", q)}
    found, boxes, wrong = [], [], 0.
    turned = False
    for item in root.iterfind(".//m:item", q):
        o = obj[item.get("objectid")]
        found.append(o.get("name"))
        v = np.array([[float(p.get(k)) for k in "xyz"] for p in o.iterfind(".//m:vertex", q)])
        f = np.array([[int(t.get(k)) for k in ("v1", "v2", "v3")] for t in o.iterfind(".//m:triangle", q)])
        t = np.array(item.get("transform").split(), float).reshape(4, 3)
        turned |= not np.array_equal(t[:3], np.eye(3))
        p = v @ t[:3] + t[3]
        boxes.append([p.min(0), p.max(0)])
        want = _load(Path(stl) / f"{found[-1]}.stl")
        a, b = v[f], want.vertices[want.faces]
        wrong = max(wrong, float(np.abs(a - b).max()) if a.shape == b.shape else 99.)
    b = np.array(boxes)
    room = min([float(np.maximum(b[i, 0] - b[j, 1], b[j, 0] - b[i, 1])[:2].max()) for i in range(len(b)) for j in range(i)])
    out = {"parts": found, "geometry_only": bool(clean), "unit": root.get("unit"), "turned_or_scaled": bool(turned),
           "worst_corner_error_mm": round(wrong, 6), "bed_z_mm": [round(float(b[:, 0, 2].min()), 4), round(float(b[:, 0, 2].max()), 4)],
           "least_room_mm": round(room, 2), "bed_margin_mm": round(float(min(b[:, 0, :2].min(), BED - b[:, 1, :2].max())), 2)}
    out["ok"] = bool(clean and found == names(plate) and out["unit"] == "millimeter" and not turned and wrong < 1e-5
                     and np.abs(b[:, 0, 2]).max() < 1e-3 and room > SPACE - .01 and out["bed_margin_mm"] >= EDGE)
    return out
