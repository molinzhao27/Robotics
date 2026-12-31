"""Preflight checks and 3MF support-blocker injection for unnamed Kobra X projects.

Enforces:
- Valid 3MF archive with at least one plate and blank plater_name on every plate
- Zero embedded .gcode files
- Zero leaked local/machine filesystem paths
- Native Bambu/Anycubic <part subtype="support_blocker"> cylindrical blocker injection
"""
from __future__ import annotations

import hashlib
import math
import re
import uuid
from pathlib import Path
from typing import Iterable, Mapping, Sequence
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

CORE_NS = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
PROD_NS = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"
BAMBU_NS = "http://schemas.bambulab.com/package/2021"

_LEAK_RE = re.compile(rb"/(home|mnt|tmp|root|media|Users)/")

# Verified core17/delta14 palm_frame settings (Linux AnycubicSlicerNext 2.0.0.7, Kobra X 0.4 mm PETG).
PALM_SYNC_SNUG_SETTINGS: dict[str, str] = {
    "layer_height": "0.16",
    "initial_layer_line_width": "0.42",
    "wall_loops": "4",
    "sparse_infill_density": "40%",
    "brim_type": "outer_only",
    "brim_width": "3",
    "enable_support": "1",
    "support_type": "normal(auto)",
    "support_style": "snug",
    "support_on_build_plate_only": "0",
    "independent_support_layer_height": "0",
}

# Verified 4 cylindrical blockers for palm_frame ARM_XZ=(±18, ±8), y=-25..-17 (Ø4.0 mm M3 wrist insert bores).
PALM_WRIST_BLOCKERS: tuple[dict[str, float | str], ...] = (
    {"name": "wrist_bore_blocker_1", "cx": -18.0, "cz": -8.0, "y0": -25.5, "y1": -16.5, "radius": 2.3},
    {"name": "wrist_bore_blocker_2", "cx": -18.0, "cz": 8.0, "y0": -25.5, "y1": -16.5, "radius": 2.3},
    {"name": "wrist_bore_blocker_3", "cx": 18.0, "cz": -8.0, "y0": -25.5, "y1": -16.5, "radius": 2.3},
    {"name": "wrist_bore_blocker_4", "cx": 18.0, "cz": 8.0, "y0": -25.5, "y1": -16.5, "radius": 2.3},
)


def sha256_file(path: Path | str) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def preflight_3mf(path: Path | str) -> dict:
    """Validate that a .3mf is unnamed, geometry+settings only, has no .gcode, and leaks no local paths."""
    p = Path(path)
    if not p.is_file():
        raise ValueError(f"preflight: missing 3MF file {p.name}")
    with ZipFile(p) as z:
        names = z.namelist()
        gcode_entries = [n for n in names if ".gcode" in n.lower()]
        if gcode_entries:
            raise ValueError(f"preflight: {p.name} carries G-code entries: {gcode_entries}")
        for n in names:
            data = z.read(n)
            if _LEAK_RE.search(data):
                raise ValueError(f"preflight: {p.name}:{n} contains a local filesystem path")
        if "Metadata/model_settings.config" not in names:
            raise ValueError(f"preflight: {p.name} missing Metadata/model_settings.config")
        tree = ET.fromstring(z.read("Metadata/model_settings.config"))

    plates = tree.findall("plate")
    plater_names = [
        m.get("value")
        for pl in plates
        for m in pl.iter("metadata")
        if m.get("key") == "plater_name"
    ]
    if not plates:
        raise ValueError(f"preflight: {p.name} has no <plate> entries")
    if any(plater_names):
        raise ValueError(f"preflight: {p.name} plater_name must be blank, found {plater_names}")

    parts = [
        m.get("value")
        for part in tree.iter("part")
        if part.get("subtype", "normal_part") == "normal_part"
        for m in part.findall("metadata")
        if m.get("key") == "name"
    ]
    blockers = [
        part.get("id")
        for part in tree.iter("part")
        if part.get("subtype") == "support_blocker"
    ]
    return {
        "project_sha256": sha256_file(p),
        "plates": len(plates),
        "plater_names": plater_names,
        "parts": parts,
        "support_blockers": blockers,
    }


def _cylinder_y_mesh(
    cx: float, cz: float, y0: float, y1: float, radius: float, segments: int = 24
) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]:
    """Pure-Python watertight Y-axis cylinder (zero external CAD/mesh deps)."""
    if y1 <= y0 or radius <= 0 or segments < 8:
        raise ValueError("invalid cylinder parameters")
    verts: list[tuple[float, float, float]] = [(cx, y0, cz), (cx, y1, cz)]
    for i in range(segments):
        ang = 2.0 * math.pi * i / segments
        x = cx + radius * math.cos(ang)
        z = cz + radius * math.sin(ang)
        verts.append((x, y0, z))
        verts.append((x, y1, z))
    faces: list[tuple[int, int, int]] = []
    for i in range(segments):
        j = (i + 1) % segments
        b0, t0 = 2 + 2 * i, 3 + 2 * i
        b1, t1 = 2 + 2 * j, 3 + 2 * j
        # End caps + side quads (outward normals)
        faces.append((0, b0, b1))
        faces.append((1, t1, t0))
        faces.append((b0, t0, t1))
        faces.append((b0, t1, b1))
    return verts, faces


def inject_cylindrical_blockers(
    src_3mf: Path | str,
    dst_3mf: Path | str,
    stl_bounds_min: Sequence[float],
    blockers: Iterable[Mapping[str, float | str]] = PALM_WRIST_BLOCKERS,
    *,
    object_model_entry: str | None = None,
    segments: int = 24,
) -> dict:
    """Inject native <part subtype='support_blocker'> cylinders into a clean Kobra X 3MF.

    Computes the exact STL-to-object-local offset from the primary object's vertices so
    blocker coordinates stay in STL/CAD coordinates.
    """
    preflight_3mf(src_3mf)
    ET.register_namespace("", CORE_NS)
    ET.register_namespace("p", PROD_NS)
    ET.register_namespace("BambuStudio", BAMBU_NS)

    with ZipFile(src_3mf) as z:
        files = {n: z.read(n) for n in z.namelist()}

    if object_model_entry is None:
        candidates = [n for n in files if n.startswith("3D/Objects/") and n.endswith(".model")]
        if len(candidates) != 1:
            raise ValueError(f"expected 1 object model in 3D/Objects/, found {candidates}")
        object_model_entry = candidates[0]

    obj_root = ET.fromstring(files[object_model_entry])
    o1 = obj_root.find(f".//{{{CORE_NS}}}object[@id='1']")
    if o1 is None:
        raise ValueError(f"missing primary <object id='1'> in {object_model_entry}")

    xs, ys, zs = [], [], []
    for v in o1.iter(f"{{{CORE_NS}}}vertex"):
        xs.append(float(v.get("x")))
        ys.append(float(v.get("y")))
        zs.append(float(v.get("z")))
    shift = (min(xs) - float(stl_bounds_min[0]), min(ys) - float(stl_bounds_min[1]), min(zs) - float(stl_bounds_min[2]))

    resources = obj_root.find(f"{{{CORE_NS}}}resources")
    m_root = ET.fromstring(files["3D/3dmodel.model"])
    comps = m_root.find(f".//{{{CORE_NS}}}object/{{{CORE_NS}}}components")
    comp1 = comps.find(f"{{{CORE_NS}}}component")
    tf_str = comp1.get("transform")

    cfg_root = ET.fromstring(files["Metadata/model_settings.config"])
    cfg_obj = cfg_root.find(".//object")
    mat_str = cfg_obj.find("part[@id='1']/metadata[@key='matrix']").get("value")

    existing_ids = {int(o.get("id")) for o in obj_root.iter(f"{{{CORE_NS}}}object") if o.get("id", "").isdigit()}
    next_id = max(existing_ids, default=1) + 10

    for idx, blk in enumerate(blockers, start=1):
        oid = str(next_id + idx)
        verts, faces = _cylinder_y_mesh(
            float(blk["cx"]) + shift[0],
            float(blk["cz"]) + shift[2],
            float(blk["y0"]) + shift[1],
            float(blk["y1"]) + shift[1],
            float(blk["radius"]),
            segments=segments,
        )
        o_el = ET.SubElement(resources, f"{{{CORE_NS}}}object", id=oid, type="model")
        o_el.set(f"{{{PROD_NS}}}UUID", str(uuid.uuid4()))
        mesh_el = ET.SubElement(o_el, f"{{{CORE_NS}}}mesh")
        vs_el = ET.SubElement(mesh_el, f"{{{CORE_NS}}}vertices")
        for vx, vy, vz in verts:
            ET.SubElement(vs_el, f"{{{CORE_NS}}}vertex", x=f"{vx:.5f}", y=f"{vy:.5f}", z=f"{vz:.5f}")
        ts_el = ET.SubElement(mesh_el, f"{{{CORE_NS}}}triangles")
        for v1, v2, v3 in faces:
            ET.SubElement(ts_el, f"{{{CORE_NS}}}triangle", v1=str(v1), v2=str(v2), v3=str(v3))

        c_el = ET.SubElement(comps, f"{{{CORE_NS}}}component")
        c_el.set(f"{{{PROD_NS}}}path", "/" + object_model_entry.lstrip("/"))
        c_el.set("objectid", oid)
        c_el.set(f"{{{PROD_NS}}}UUID", str(uuid.uuid4()))
        c_el.set("transform", tf_str)

        p_el = ET.SubElement(cfg_obj, "part", id=oid, subtype="support_blocker")
        ET.SubElement(p_el, "metadata", key="name", value=str(blk.get("name", f"blocker_{idx}")))
        ET.SubElement(p_el, "metadata", key="matrix", value=mat_str)
        ET.SubElement(p_el, "metadata", key="source_file", value="")
        ET.SubElement(p_el, "metadata", key="source_object_id", value="0")
        ET.SubElement(p_el, "metadata", key="source_volume_id", value="0")

    files[object_model_entry] = b'<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(obj_root)
    files["3D/3dmodel.model"] = b'<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(m_root)
    files["Metadata/model_settings.config"] = b'<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(cfg_root)

    dst = Path(dst_3mf)
    dst.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(dst, "w", ZIP_DEFLATED) as out:
        for name, data in files.items():
            out.writestr(name, data)
    return preflight_3mf(dst)
