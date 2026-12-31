"""Pack one 399-part Contour geometry into one offline HTML viewer (file://, no network).

    python contour/viewer/build.py \\
        --glb-dir /path/to/contour-dedup50/out/glb \\
        --bom /path/to/contour-dedup50/out/BOM.csv \\
        --envelopes /path/to/contour-all60/out/results/step_envelopes_manifest.json \\
        --out /path/to/contour-v42.html

Reuses hands/hand20/viewer/{mesh.py, vendor/, src/{mesh,stage,soft}.js} without
fetching external dependencies or modifying core Slim viewer files.
Optimizes offline size via verified rigid mesh deduplication and per-pose rigid
transform reuse, preserving all 399 parts with individual names, transforms,
BOM metadata, and 16 named unmeasured reference keepout envelopes.
The GLB names say which geometry it is (see EDITIONS). Each gets its own page, a parts
list from another one is refused, and so is a cover on anything but the revised fork,
so bodies are never swapped.
--glove takes the output folder of `python -m contour.glove.export` and `.verify`. Each pose
has its own shape. A pose is offered only if its files match their registration, belong to this
exact hand and passed every check. There is no in-between shape.
"""
from __future__ import annotations

import argparse
import base64
import csv
import hashlib
import json
import re
import struct
import sys
import time
import zlib
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
HAND20_ROOT = HERE.parents[1]
SLIM_VIEWER = HAND20_ROOT / "viewer"
sys.path[:0] = [str(SLIM_VIEWER), str(HAND20_ROOT)]
from mesh import Library, pack  # noqa: E402

POSES_ORDER = ("neutral", "graceful", "rest", "pinch_index", "fist")
POSE_META = {
    "neutral": ("Neutral", "Every joint at zero"),
    "graceful": ("Graceful", "Fingers in a staggered curl"),
    "rest": ("Rest", "Fingers at rest"),
    "pinch_index": ("Pinch approach", ""),
    "fist": ("Fist", "Target pose for a closed hand"),
}
# GLB prefix: what it is, which parts list belongs to it, and what is known about its pinch.
# Gaps are nominal, between the GLB bodies in that pose. One version must not quote another's.
EDITIONS = {
    "contour_fork_revision_": dict(
        id="fork", name="revised fork", bom="fork_revision", cover=True,
        about="This is the current version. Each of the four fingertips has a new metal fork, cap and screw, 12 parts in all. "
              "The other 387 parts are v4.2. The new glove is shaped for this version only.",
        pinch="Not a closed grip. In the model the fingertip stays 4.51 mm from the thumb pad, and the metal fork 4.31 mm."),
    "contour_v42_": dict(
        id="v42", name="v4.2", bom="", cover=False,
        about="This is an earlier version with the original forks and fingertips. The new glove is not made for it.",
        pinch="Not a closed grip. In the model the fingertip stays 4.52 mm from the thumb pad, and the metal fork 4.31 mm."),
    "contour_fitted_": dict(
        id="fitted", name="earlier fitted tips", bom="fitted", cover=False,
        about="This is an earlier version with the original forks and four reshaped fingertips. The new glove is not made for it.",
        pinch="Not a closed grip. The gap has not been measured on this version."),
}


def bom_edition(path: Path) -> str:
    return next((e["id"] for e in EDITIONS.values() if e["bom"] and e["bom"] in path.name), "v42")


GLOVE_REG, GLOVE_NEAR = "contour.glove.registration.v1", .1  # mm. Closer than this, the knit rests on the part
GLOVE_BUDGET, NAIL_BUDGET = 150000, 5000  # triangles, of about 800000 and 12000
DIGITS = ("thumb", "index", "middle", "ring", "little")
LAYERS = ("structure", "transmission", "drives", "reference")


class Rejected(ValueError):
    pass


# ---- GLB reader (stdlib + NumPy only, no external glTF libs)

# glTF world space is metres with Y up. The CAD is millimetres with Z up.
CAD_FROM_GLTF = np.array([[1000., 0, 0, 0], [0, 0, -1000, 0], [0, 1000, 0, 0], [0, 0, 0, 1]])


def node_matrix(node: dict) -> np.ndarray:
    if "matrix" in node:
        return np.array(node["matrix"], dtype=float).reshape(4, 4).T
    x, y, z, w = node.get("rotation", (0, 0, 0, 1))
    m = np.eye(4)
    m[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]) * node.get("scale", (1, 1, 1))
    m[:3, 3] = node.get("translation", (0, 0, 0))
    return m


def placements(g: dict) -> dict[int, np.ndarray] | None:
    """Each node's CAD placement in mm. None when no node is placed, so the raw numbers are already mm.

    One file can mix parts stored in mm under a scaling node with parts stored in metres,
    so a mesh is never read without its own chain of nodes.
    """
    nodes = g.get("nodes", [])
    if not any(k in n for n in nodes for k in ("matrix", "rotation", "scale", "translation")):
        return None
    children = {c for n in nodes for c in n.get("children", [])}
    out: dict[int, np.ndarray] = {}
    stack = [(i, CAD_FROM_GLTF) for i in range(len(nodes)) if i not in children]
    while stack:
        i, above = stack.pop()
        out[i] = above @ node_matrix(nodes[i])
        stack += [(c, out[i]) for c in nodes[i].get("children", [])]
    return out


def read_glb(path: Path, metres: bool = False) -> list[dict]:
    """Read binary glTF 2.0 into per-node triangle soups (in CAD mm) + metadata.

    `metres` is for a file known to hold plain glTF metres without any node transform.
    """
    path = Path(path)
    raw = path.read_bytes()
    if len(raw) < 20 or raw[:4] != b"glTF":
        raise Rejected(f"{path}: not a binary glTF 2.0 file")
    jlen, jtype = struct.unpack("<I4s", raw[12:20])
    if jtype != b"JSON":
        raise Rejected(f"{path}: invalid glTF JSON chunk")
    g = json.loads(raw[20 : 20 + jlen])
    boff = 20 + jlen
    blen, btype = struct.unpack("<I4s", raw[boff : boff + 8])
    if btype != b"BIN\x00":
        raise Rejected(f"{path}: missing glTF BIN chunk")
    blob = raw[boff + 8 : boff + 8 + blen]

    def accessor(idx: int) -> np.ndarray:
        a = g["accessors"][idx]
        bv = g["bufferViews"][a["bufferView"]]
        off = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        dt = {5126: "<f4", 5125: "<u4", 5123: "<u2", 5121: "<u1"}[a["componentType"]]
        cnt = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[a["type"]]
        arr = np.frombuffer(blob, dtype=dt, count=a["count"] * cnt, offset=off)
        return arr.reshape(a["count"], cnt) if cnt > 1 else arr

    parts = []
    mats = g.get("materials", [])
    placed = placements(g)
    if metres:
        if placed is not None:
            raise Rejected(f"{path.name}: moves its nodes, but this file must not")
        placed = {i: CAD_FROM_GLTF for i in range(len(g.get("nodes", [])))}
    for number, node in enumerate(g.get("nodes", [])):
        if "mesh" not in node:
            continue
        mesh_def = g["meshes"][node["mesh"]]
        prim = mesh_def["primitives"][0]
        v = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        idx = accessor(prim["indices"]).astype(np.int64)
        if placed is not None:
            m = placed[number]
            v = v @ m[:3, :3].T + m[:3, 3]
            if np.linalg.det(m[:3, :3]) < 0:
                idx = idx.reshape(-1, 3)[:, ::-1]
        if np.ptp(v, axis=0).max() < .1:
            raise Rejected(f"{path.name}: {node['name']} is under 0.1 mm across, so its units are wrong")
        soup = v[idx.reshape(-1, 3)]
        mat = mats[prim["material"]] if "material" in prim else {}
        color = mat.get("name", "#8A8F93")
        if not re.fullmatch(r"#[0-9A-Fa-f]{6}", color):
            rgba = mat.get("pbrMetallicRoughness", {}).get("baseColorFactor", [0.55, 0.57, 0.58, 1.0])
            srgb = [int(round(255 * (12.92 * c if c <= 0.0031308 else 1.055 * (max(c, 0.0) ** (1 / 2.4)) - 0.055))) for c in rgba[:3]]
            color = "#{:02X}{:02X}{:02X}".format(*[min(255, max(0, x)) for x in srgb])
        lo, hi = v.min(0), v.max(0)
        parts.append(dict(
            name=node["name"],
            link=node.get("extras", {}).get("link", ""),
            color=color,
            v=v,
            soup=soup,
            bounds=np.array([lo, hi]),
        ))
    return parts


# ---- BOM & 16 keepout envelope classification

def load_bom(bom_path: Path | None) -> tuple[dict[str, dict], list[dict]]:
    """Map individual part names to BOM metadata from bom_399_verified.json and/or BOM.csv."""
    by_name: dict[str, dict] = {}
    grouped: list[dict] = []
    if bom_path is None:
        return by_name, grouped
    bom_path = Path(bom_path)
    sibling_json = bom_path
    if bom_path.suffix.lower() == ".csv":
        sibling_json = bom_path.with_name(dict(fork="bom_fork_revision_399.json", fitted="bom_fitted_399.json",
                                               v42="bom_399_verified.json")[bom_edition(bom_path)])
    if sibling_json.is_file() and sibling_json.suffix.lower() == ".json":
        data = json.loads(sibling_json.read_text())
        for row in data.get("all_399_parts", []):
            by_name[row["name"]] = dict(
                subsystem=row.get("subsystem", ""),
                family=row.get("family", ""),
                bucket=row.get("bucket", ""),
                material=row.get("material", ""),
                process=row.get("process", ""),
                hurdle=row.get("qualification_hurdle", ""),
            )
        grouped = data.get("grouped_bom", [])
    csv_path = bom_path if bom_path.suffix.lower() == ".csv" else bom_path.with_name("BOM.csv")
    if csv_path.is_file() and not grouped:
        with csv_path.open(encoding="utf-8", newline="") as f:
            for row in csv.DictReader(f):
                grouped.append(dict(
                    subsystem=row.get("subsystem", ""),
                    bucket=row.get("bucket", ""),
                    family=row.get("family", ""),
                    qty=int(row.get("qty", 1) or 1),
                    material=row.get("material", ""),
                    process=row.get("process", ""),
                    qualification_hurdle=row.get("qualification_hurdle", ""),
                ))
    # Map any remaining parts via sample_part_names or family wildcard
    for g in grouped:
        for nm in g.get("sample_part_names", []):
            if nm not in by_name:
                by_name[nm] = dict(
                    subsystem=g.get("subsystem", ""),
                    family=g.get("family", ""),
                    bucket=g.get("bucket", ""),
                    material=g.get("material", ""),
                    process=g.get("process", ""),
                    hurdle=g.get("qualification_hurdle", ""),
                )
    return by_name, grouped


def load_envelopes(path: Path | None) -> tuple[dict[str, dict], str]:
    if path is None or not Path(path).is_file():
        return {}, ""
    data = json.loads(Path(path).read_text())
    out = {}
    for e in data.get("envelopes", []):
        out[e["glb_name"]] = dict(
            step_name=e["step_name"],
            role=e.get("role", "reference_envelope"),
            kind=e.get("kind", "keepout"),
            vol_mm3=e.get("analytic_vol_mm3"),
            note=e.get("note", ""),
        )
    return out, data.get("role_policy", "")


def classify_digit(name: str, link: str) -> str:
    for d in DIGITS:
        if link.startswith(d) or re.search(rf"(^|_){d}(_|$)", name):
            return d
    return "palm"


def classify_layer(name: str, meta: dict, is_env: bool) -> str:
    if is_env:
        return "reference"
    sub = meta.get("subsystem", "")
    bucket = meta.get("bucket", "")
    if name.startswith(("drive_", "motor_")) or name.endswith("_motor"):
        return "drives"
    if (sub in ("gears_precision25", "cable_c03")
            or bucket == "custom_precision_gears"
            or name.startswith(("gear_", "c03_", "crank_", "rod_", "pin_carrier_"))):
        return "transmission"
    if bucket == "electronic_and_loom" or "loom" in name or "pcb" in name or "plug_" in name:
        return "reference"
    return "structure"


def surface(color: str, finish_layer: str, name: str, meta: dict) -> tuple[str, str]:
    """Finish and shown colour from the listed material, not from the CAD colour code.

    The CAD paints steel gears gold and the two cable sides blue and orange. That is a
    drawing aid, so the viewer keeps it as an option and shows the material by default.
    """
    material = re.split(r"\s*[(\[]", meta.get("material", ""))[0].lower()
    rgb = list(bytes.fromhex(color[1:]))
    dark, coded = sum(rgb) / 3 < 85, max(rgb) - min(rgb) > 40
    if name == "pcb":
        return "flex", color
    if finish_layer == "reference":
        return ("dark", "#3A3F43") if dark or coded else ("plastic", color)
    if re.search(r"bronze|brass|copper", material) or name.endswith("_contacts"):
        return "bronze", color if coded else "#B8844A"
    if re.search(r"alumin", material):
        return ("dark", color) if dark else ("metal", "#C9CBCA" if coded else color)
    if re.search(r"17-4ph|steel|stainless|alloy|bearing|spring|316|sus|mosrac|nsk|snzcxs", material):
        if re.search(r"316|swaged", material):
            return "metal", "#B9BDBE"
        return "metal", ("#8F9599" if coded else "#5A6066" if dark else color)
    if re.search(r"petg|pa12|polymer|nylon", material):
        return ("structure", color) if dark else ("shell", color)
    if re.search(r"silicone|elastomer", material):
        return "soft", color
    if not material and coded and rgb[0] > rgb[2] + 60:
        return "bronze", color
    if min(rgb) > 210:
        return "shell", color
    return ("structure" if dark else "metal" if finish_layer == "drives" else "plastic"), color


JOINTS = dict(mcp="knuckle", pip="middle joint", dip="end joint", spread="spread", opposition="opposition", cmc="base joint", ip="end joint")
SECTIONS = dict(palm_v04="Palm", metal_v42="Finger frames", gears_precision25="Gears", cable_c03="Cable drive", thumb_core34="Thumb")
# What is left of a CAD name once its group, finger and joint are taken out.
WORDS = {
    "seat": "seat", "motor": "drive", "lead": "motor lead", "wire_harness": "wiring", "crank_retained": "spread crank",
    "rod_retained": "spread rod", "drive_stator": "drive body", "drive_rotor": "drive output", "drive_contacts": "drive contacts",
    "ear_screw": "drive ear screw", "dowel_grub": "dowel grub screw", "bridge_dorsal": "back bridge", "bridge_palmar": "palm bridge",
    "bridge_dorsal_screw": "back bridge screw", "bridge_palmar_screw": "palm bridge screw", "proximal_body": "first link",
    "middle_body": "centre link", "carrier_body": "carrier", "distal_fork": "fingertip fork", "distal_tip": "fingertip",
    "tip": "tip", "pad": "tip pad", "blade": "end link", "centre_screw": "centre screw", "joint_gear": "output gear",
    "pinion_shim": "pinion shim", "gear_shim": "gear shim", "pin_gear": "pin, gear side", "pin_wire": "pin, wire side",
    "pin_carrier": "spread pin carrier", "drum": "cable drum", "wheel": "cable wheel", "lip": "wheel lip", "keeper_pin": "cable keeper pin", "side_plate": "side plate",
    "tension_slider": "tension slider", "tension_screw": "tension screw", "bush_n": "bush, side N", "bush_p": "bush, side P",
}
WHOLE = dict(palm_frame="Palm frame", palm_lid="Palm lid", lane_guard="Wiring lane guard", board_tray="Board tray", pcb="Circuit board, reference")


def readable(name: str) -> str:
    """A plain part name. The CAD name stays beside it in the page and in every file."""
    if name in WHOLE:
        return WHOLE[name]
    if m := re.fullmatch(r"(plug_J|loom_)(\d+)", name):
        return f"Plug J{m[2]}, reference" if m[1] == "plug_J" else f"Wire bundle {int(m[2]) + 1}, reference"
    left = re.sub(r"^(metal|gear|c03)_", "", name).split("_")
    digit = next((t for t in left if t in DIGITS), "")
    if digit:
        left.remove(digit)
    joint = next((t for t in left if t in JOINTS), "")
    if joint:
        left.remove(joint)
    tail = ""
    if left and left[-1].isdigit():
        tail = f" {int(left.pop()) + 1}"
    rest = "_".join(left)
    if m := re.fullmatch(r"(strand|stop_drum|stop_tip|eyelet)_([DP])(?:_(inner|outer))?", rest):
        what = dict(strand="cable", stop_drum="cable stop at the drum", stop_tip="cable stop at the fingertip", eyelet="cable eyelet")[m[1]]
        words = f"{m[3] + ' ' if m[3] else ''}{what}, {'back' if m[2] == 'D' else 'palm'} side"
    else:
        words = WORDS.get(rest, rest.replace("_", " "))
    where = "" if rest in ("tip", "pad", "blade") else JOINTS.get(joint, "")
    text = " ".join(t for t in (digit, where, words) if t) + tail
    return text[:1].upper() + text[1:]


# ---- Rigid transform matching across poses

def columns(t: np.ndarray) -> list[float]:
    return [round(float(x), 7) for x in np.asarray(t).T.ravel()]


def match_pose_transform(name: str, link: str, v0: np.ndarray, v1: np.ndarray,
                         cf, f0: dict, f1: dict, q1: dict, d1: dict) -> tuple[np.ndarray | None, float]:
    """Find verified rigid 4x4 transform from neutral to pose, or None if deforming."""
    if "_strand_" in name:
        return None, 999.0
    # Some exports drop the link names. Then any link of the same finger may carry the part.
    digit = classify_digit(name, link)
    candidates = [d1[link]] if link in d1 else [d1[k] for k in d1 if k == "palm" or k.startswith(digit)]
    if name.startswith("gear_") and not name.endswith("_joint_gear"):
        toks = name.split("_")
        if len(toks) >= 3:
            joint = f"{toks[1]}_{toks[2]}"
            if joint in q1:
                parent, m_local = cf.motor_mount(joint)
                m0, m1 = f0[parent] @ m_local, f1[parent] @ m_local
                inv_m0 = np.linalg.inv(m0)
                for sign in (0.0, 1.0, -1.0):
                    candidates.append(m1 @ cf.T(axis=(1, 0, 0), angle=sign * q1[joint]) @ inv_m0)
    if "_drum" in name or "_stop_drum_" in name:
        toks = name.split("_")
        if len(toks) >= 2 and toks[1] in cf.FINGERS:
            digit = toks[1]
            parent, m_local = cf.motor_mount(f"{digit}_dip")
            m0, m1 = f0[parent] @ m_local, f1[parent] @ m_local
            inv_m0 = np.linalg.inv(m0)
            ang = cf.drum_angle(digit, q1)
            for sign in (1.0, -1.0):
                candidates.append(m1 @ cf.T(axis=(1, 0, 0), angle=sign * ang) @ inv_m0)

    tree1 = cKDTree(v1)
    best_t, best_err = None, 1e9
    for T in candidates:
        vt = v0 @ T[:3, :3].T + T[:3, 3]
        if len(v0) == len(v1) and float(np.abs(vt - v1).max()) < 0.02:
            return T, float(np.abs(vt - v1).max())
        # Quick bounding-box reject before KD-tree
        bb_err = float(np.abs(np.array([vt.min(0), vt.max(0)]) - np.array([v1.min(0), v1.max(0)])).max())
        if bb_err > 0.25:
            continue
        err = float(max(tree1.query(vt)[0].max(), cKDTree(vt).query(v1)[0].max()))
        if err < best_err:
            best_t, best_err = T, err
        if best_err < 0.04:
            break
    if best_t is not None and best_err < 0.18:
        return best_t, best_err
    return None, best_err


# ---- Builder

def inline(value) -> str:
    return json.dumps(value, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")


def render_page(spec: dict, chunks: dict[str, str]) -> str:
    html = (HERE / "src/index.html").read_text()
    font = base64.b64encode((SLIM_VIEWER / "vendor/instrument-sans.woff2").read_bytes()).decode()
    licenses = "\n\n".join(
        f"{title}\n\n{(SLIM_VIEWER / 'vendor' / file).read_text().strip()}" for title, file in (
            ("three.js r187 and OrbitControls", "LICENSE-three.txt"),
            ("Instrument Sans", "LICENSE-instrument-sans.txt")))
    code = "\n".join([
        (SLIM_VIEWER / "src/mesh.js").read_text(),
        (SLIM_VIEWER / "src/stage.js").read_text(),
        (SLIM_VIEWER / "src/soft.js").read_text(),
        (HERE / "src/contour.js").read_text(),
    ])
    fields = {
        "STYLE": (HERE / "src/style.css").read_text().replace("FONT_DATA", font),
        "LICENSES": licenses.replace("&", "&amp;").replace("<", "&lt;"),
        "THREE": (SLIM_VIEWER / "vendor/three.min.js").read_text(),
        "SPEC": inline(spec),
        "CHUNKS": "\n".join(f'<script type="text/plain" id="geo-{k}">{v}</script>' for k, v in chunks.items()),
        "CODE": '(()=>{"use strict";\n' + code + "\n})()",
    }
    for name in ("THREE", "CODE"):
        if re.search(r"</script|<!--", fields[name], re.I):
            raise Rejected(f"{name} would close its script tag")
    return re.sub(r"\{\{(\w+)\}\}", lambda m: fields[m[1]], html)


# ---- The fitted glove, one shape per pose

def nail_frame(nail: np.ndarray, finger: np.ndarray) -> dict:
    """Centre, outward direction and sideways direction of a nail plate, to aim the camera."""
    c = (nail.min(0) + nail.max(0)) / 2
    axes = np.linalg.svd(nail - nail.mean(0), full_matrices=False)[2]
    out, along = axes[2], axes[0]
    if out @ (c - finger) < 0:
        out = -out
    side = np.cross(along, out)
    return dict(c=c.round(2).tolist(), n=out.round(4).tolist(), s=(side * (1 if side[0] > 0 else -1)).round(4).tolist())


def load_glove(folder: Path, pose_files: dict[str, Path], hands: dict[str, list[dict]]) -> dict[str, dict]:
    """Every fitted pose in the folder. Anything missing, renamed or made for another hand stops the build."""
    folder, out = Path(folder), {}
    drawn = {f.name.removeprefix("contour_glove_").removesuffix("_cover_only.glb") for f in folder.glob("glb/contour_glove_*_cover_only.glb")}
    listed = {f.stem.removeprefix("registration_") for f in folder.glob("registration_*.json")}
    if not drawn | listed:
        raise Rejected(f"{folder.name}: no fitted glove here")
    for pose in sorted(drawn | listed, key=lambda x: POSES_ORDER.index(x) if x in POSES_ORDER else 99):
        glb, reg_file, check_file = (folder / f for f in (f"glb/contour_glove_{pose}_cover_only.glb", f"registration_{pose}.json", f"check_{pose}.json"))
        for f in (glb, reg_file, check_file):
            if not f.is_file():
                raise Rejected(f"glove, {pose}: {f.name} is missing")
        if pose not in pose_files:
            raise Rejected(f"glove, {pose}: this hand has no such pose")
        reg, done = json.loads(reg_file.read_text()), json.loads(check_file.read_text())
        if reg.get("schema") != GLOVE_REG or reg.get("pose") != pose or done.get("pose") != pose:
            raise Rejected(f"glove, {pose}: the records are for another pose or format")
        if hashlib.sha256(glb.read_bytes()).hexdigest() != reg["files"].get(glb.name):
            raise Rejected(f"glove, {pose}: {glb.name} is not the registered file")
        if hashlib.sha256(pose_files[pose].read_bytes()).hexdigest() != reg["hand"]["sha256"]:
            raise Rejected(f"glove, {pose}: fitted to another hand file")
        hand = {p["name"]: p for p in hands[pose]}
        if not done.get("checks") or not all(done["checks"].values()) or not reg["hand"]["nodes"] == done.get("hard_parts") == len(hand):
            raise Rejected(f"glove, {pose}: not every fit check passed")
        gaps = done["gap_by_part_mm"]
        if gaps.keys() != hand.keys():
            raise Rejected(f"glove, {pose}: the gaps are for other parts")

        parts, rows = read_glb(glb, metres=True), {r["name"]: r for r in reg["added_nodes"]}
        wanted = ["contour_cover_shell", *(f"contour_nail_{d}" for d in ("index", "middle", "ring", "little", "thumb"))]
        if sorted(p["name"] for p in parts) != sorted(wanted) or sorted(rows) != sorted(wanted):
            raise Rejected(f"glove, {pose}: needs one skin and five nails, nothing else")
        for p in parts:
            r = rows[p["name"]]
            if len(p["soup"]) != r["triangles"] or np.abs(p["bounds"] - np.array(r["bounds_mm"])).max() > .02:
                raise Rejected(f"glove, {pose}: {p['name']} is not where it was registered")
        skin = next(p for p in parts if p["name"] == wanted[0])["bounds"]
        for p in hands[pose]:
            if classify_digit(p["name"], p["link"]) != "palm" and ((p["bounds"][0] < skin[0]).any() or (p["bounds"][1] > skin[1]).any()):
                raise Rejected(f"glove, {pose}: {p['name']} is outside the skin")

        spots = {t["part"]: t["at"] for t in done["tightest"]}
        touch = []
        for name, gap in sorted(((n, g) for n, g in gaps.items() if g < GLOVE_NEAR), key=lambda x: x[1]):
            at = spots.get(name)
            if at is None or (np.array(at) < hand[name]["bounds"][0] - .2).any() or (np.array(at) > hand[name]["bounds"][1] + .2).any():
                raise Rejected(f"glove, {pose}: no place given for the tight spot at {name}")
            touch.append(dict(n=name, mm=gap, at=at))
        frames = {}
        for d in DIGITS:
            nail = next(p for p in parts if p["name"] == f"contour_nail_{d}")
            tip = hand.get("thumb_ip_pad" if d == "thumb" else f"metal_{d}_distal_tip")
            if tip is None:
                raise Rejected(f"glove, {pose}: this hand has no {d} fingertip")
            frames[d] = nail_frame(nail["v"], tip["bounds"].mean(0))
        out[pose] = dict(parts=parts, touch=touch, nails=frames,
                         wall=[done["walls"]["wall_min_mm"], done["walls"]["wall_median_mm"]])
    return out


def dot(radius: float = 1.5, rings: int = 10) -> np.ndarray:
    """A small ball that marks a tight spot."""
    u, w = np.linspace(0, np.pi, rings + 1), np.linspace(0, 2 * np.pi, 2 * rings + 1)
    g = radius * np.stack([np.sin(u)[:, None] * np.cos(w), np.sin(u)[:, None] * np.sin(w), np.cos(u)[:, None] * np.ones_like(w)], -1)
    a, b, c, d = g[:-1, :-1], g[1:, :-1], g[1:, 1:], g[:-1, 1:]
    return np.concatenate([np.stack([a, b, c], 2).reshape(-1, 3, 3), np.stack([a, c, d], 2).reshape(-1, 3, 3)])


def build(glb_dir: Path, out: Path, bom_path: Path | None = None,
          envelopes_path: Path | None = None, glove: Path | None = None, unconfirmed: list[str] | None = None,
          part_budget: int = 8000, strand_budget: int = 6000) -> dict:
    started = time.time()
    from contour.layout import frames as CF

    glb_dir = Path(glb_dir)
    found = [prefix for prefix in EDITIONS if (glb_dir / f"{prefix}neutral.glb").is_file()]
    if len(found) != 1:
        raise Rejected(f"{glb_dir}: needs {' or '.join(p + 'neutral.glb' for p in EDITIONS)}, and only one of them")
    edition = EDITIONS[found[0]]
    pose_files = {pose: path for pose in POSES_ORDER if (path := glb_dir / f"{found[0]}{pose}.glb").is_file()}
    if bom_path is not None and bom_edition(Path(bom_path)) != edition["id"]:
        raise Rejected(f"{Path(bom_path).name} is not the parts list of the {edition['name']} geometry")
    if glove and not edition["cover"]:
        raise Rejected(f"the glove is fitted to the revised fork only, not {edition['name']}")

    bom_by_name, grouped_bom = load_bom(bom_path)
    envelopes, role_policy = load_envelopes(envelopes_path)

    # 1. Load neutral GLB and deduplicate identical rigid meshes
    neutral_parts = read_glb(pose_files["neutral"])
    if not neutral_parts:
        raise Rejected("neutral GLB has no mesh nodes")
    neutral_names = [p["name"] for p in neutral_parts]
    if len(neutral_names) != len(set(neutral_names)):
        raise Rejected("duplicate part names in neutral GLB")

    meshes: list[dict] = []
    chunks: dict[str, str] = {}
    base_data = bytearray()
    lib = Library()
    parts_spec = []
    neutral_mesh_info = []  # (mesh_idx, T_neutral_from_mesh)

    for p in neutral_parts:
        name = p["name"]
        meta = bom_by_name.get(name, {})
        env = envelopes.get(name)
        layer = classify_layer(name, meta, env is not None)
        digit = classify_digit(name, p["link"])
        finish, shown = surface(p["color"], layer, name, meta)

        # Deduplicate repeated rigid parts (screws, pins, shims, bearings, plugs, motors)
        # Skip dedup on deforming cable strands since they are replaced per-pose anyway
        alone = "_strand_" in name
        mesh_idx, T_world_from_mesh = lib.add(p["soup"], np.eye(4), None, alone=alone)
        if mesh_idx == len(meshes):
            budget = strand_budget if "_strand_" in name else part_budget
            crease = 55.0 if finish in ("shell", "soft") else 34.0
            blob, info = pack(p["soup"], budget, crease)
            info.update(chunk="base", at=len(base_data), size=len(blob))
            base_data += blob
            meshes.append(info)
        neutral_mesh_info.append((mesh_idx, T_world_from_mesh))
        size_mm = [round(float(x), 1) for x in (p["bounds"][1] - p["bounds"][0])]
        entry = dict(
            n=name, r=readable(name), l=p["link"], d=digit, k=layer, f=finish, c=shown,
            m=mesh_idx, t=None if np.allclose(T_world_from_mesh, np.eye(4), atol=1e-7) else columns(T_world_from_mesh),
            sz=size_mm,
            sub=SECTIONS.get(meta.get("subsystem", ""), meta.get("subsystem", "")),
            mat=meta.get("material", ""),
            proc=meta.get("process", ""),
            bkt=meta.get("bucket", ""),
            hurd=meta.get("hurdle", ""),
        )
        if shown != p["color"]:
            entry["cad"] = p["color"]
        if env is not None:
            entry["env"] = env
        parts_spec.append(entry)

    chunks["base"] = base64.b64encode(zlib.compress(bytes(base_data), 9)).decode()

    # 2. Process every other pose: reuse neutral mesh via verified rigid transform, or pack pose mesh
    f0 = CF.frames("neutral")
    hands = {"neutral": neutral_parts}
    pose_specs = {}
    pose_stats = {}
    worst_rigid_err = 0.0
    worst_bbox_err = 0.0

    for pose in pose_files:
        title, desc = POSE_META[pose]
        desc = desc or edition["pinch"]
        if pose == "neutral":
            pose_specs[pose] = dict(name=title, line=desc, chunk=None, transforms={}, overrides={})
            pose_stats[pose] = dict(reused=len(neutral_parts), overrides=0, worst_rigid_mm=0.0)
            continue
        cur_parts = read_glb(pose_files[pose])
        if [x["name"] for x in cur_parts] != neutral_names:
            raise Rejected(f"{pose} GLB part list disagrees with neutral")
        if glove:
            hands[pose] = [dict(p, v=None, soup=None) for p in cur_parts]  # places only
        f1, q1, d1 = CF.frames(pose), CF.pose(pose), CF.delta(pose)
        p_data = bytearray()
        transforms = {}
        overrides = {}
        reused = 0
        p_worst = 0.0
        for i, (p0, p1) in enumerate(zip(neutral_parts, cur_parts)):
            T_rel, err = match_pose_transform(p0["name"], p0["link"], p0["v"], p1["v"], CF, f0, f1, q1, d1)
            if T_rel is not None:
                reused += 1
                p_worst = max(p_worst, err)
                worst_rigid_err = max(worst_rigid_err, err)
                # Final world matrix for this instance: T_rel @ T_neutral_from_mesh
                T_final = T_rel @ neutral_mesh_info[i][1]
                # Verify world bbox against source GLB
                mesh_soup = lib.soups[neutral_mesh_info[i][0]]
                pts = mesh_soup.reshape(-1, 3) @ T_final[:3, :3].T + T_final[:3, 3]
                bb_err = float(np.abs(np.array([pts.min(0), pts.max(0)]) - p1["bounds"]).max())
                worst_bbox_err = max(worst_bbox_err, bb_err)
                if bb_err > 0.25:
                    raise Rejected(f"{pose}/{p0['name']}: rigid bbox drift {bb_err:.3f} mm > 0.25 mm")
                if not np.allclose(T_final, neutral_mesh_info[i][1], atol=1e-6):
                    transforms[str(i)] = columns(T_final)
            else:
                # Truly deforming or independently-placed part: pack pose mesh
                budget = strand_budget if "_strand_" in p1["name"] else part_budget
                crease = 55.0 if parts_spec[i]["f"] in ("shell", "soft") else 34.0
                blob, info = pack(p1["soup"], budget, crease)
                info.update(chunk=pose, at=len(p_data), size=len(blob))
                p_data += blob
                m_idx = len(meshes)
                meshes.append(info)
                overrides[str(i)] = m_idx
        chunk_name = None
        if p_data:
            chunks[pose] = base64.b64encode(zlib.compress(bytes(p_data), 9)).decode()
            chunk_name = pose
        pose_specs[pose] = dict(name=title, line=desc, chunk=chunk_name, transforms=transforms, overrides=overrides)
        pose_stats[pose] = dict(reused=reused, overrides=len(overrides), worst_rigid_mm=round(p_worst, 4))

    if set(unconfirmed or ()) - (set(pose_files) if glove else set()):
        raise Rejected("--glove-unconfirmed names a pose without a glove")
    # 3. The fitted glove. Each pose is its own chunk and loads only when asked for.
    glove_poses = {}
    for pose, fit in (load_glove(glove, pose_files, hands) if glove else {}).items():
        key, data, rows = f"glove_{pose}", bytearray(), []

        def add(soup, budget, crease, zone=None):
            blob, info = pack(soup, budget, crease, zone)
            info.update(chunk=key, at=len(data), size=len(blob))
            data.extend(blob)
            meshes.append(info)
            return len(meshes) - 1

        for p in fit["parts"]:
            skin = p["name"] == "contour_cover_shell"
            m = add(p["soup"], GLOVE_BUDGET if skin else NAIL_BUDGET, 65.,
                    (lambda points, _: np.zeros(len(points), np.int64)) if skin else None)  # no grip dots on this knit
            digit = "" if skin else p["name"].removeprefix("contour_nail_")
            rows.append(dict(n=p["name"], r="White knit glove" if skin else f"{digit.capitalize()} nail", c=p["color"],
                             f="knit" if skin else "nail", d=digit, m=m,
                             sz=[round(float(x), 1) for x in np.ptp(p["bounds"], axis=0)]))
        ball = add(dot(), 1000, 65.) if fit["touch"] else None
        chunks[key] = base64.b64encode(zlib.compress(bytes(data), 9)).decode()
        glove_poses[pose] = dict(chunk=key, parts=rows, ball=ball, touch=fit["touch"], nails=fit["nails"], wall=fit["wall"],
                                 confirmed=pose not in (unconfirmed or ()))

    # Overall neutral bounding box in mm
    all_lo = np.min([p["bounds"][0] for p in neutral_parts], axis=0)
    all_hi = np.max([p["bounds"][1] for p in neutral_parts], axis=0)

    spec = dict(
        schema="hand20.contour.viewer.v1",
        edition=dict(id=edition["id"], name=edition["name"], about=edition["about"]),
        # delivery/build.py reads the version and these poses from the first bytes. Keep them first.
        glove_poses=list(glove_poses),
        glove_unconfirmed=[k for k, g in glove_poses.items() if not g["confirmed"]],
        units="mm",
        part_count=len(parts_spec),
        envelope_count=sum(1 for p in parts_spec if "env" in p),
        role_policy=role_policy,
        size=dict(lo=all_lo.round(2).tolist(), hi=all_hi.round(2).tolist()),
        poses=pose_specs,
        pose_order=list(pose_files.keys()),
        parts=parts_spec,
        meshes=meshes,
        glove=dict(near=GLOVE_NEAR, poses=glove_poses) if glove_poses else None,
    )
    html = render_page(spec, chunks)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html, encoding="utf-8")

    return dict(
        file=str(out),
        edition=edition["id"],
        bytes=len(html.encode("utf-8")),
        parts=len(parts_spec),
        envelopes=spec["envelope_count"],
        unique_base_meshes=len(lib.soups),
        total_meshes=len(meshes),
        poses=pose_stats,
        glove={k: dict(touch={t["n"]: t["mm"] for t in g["touch"]},
                       triangles=sum(meshes[r["m"]]["i"] // 3 for r in g["parts"])) for k, g in glove_poses.items()},
        worst_rigid_err_mm=round(worst_rigid_err, 4),
        worst_bbox_err_mm=round(worst_bbox_err, 4),
        seconds=round(time.time() - started, 1),
    )


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--glb-dir", type=Path, required=True, help="folder with contour_fork_revision_*.glb, or an earlier version")
    ap.add_argument("--bom", type=Path, help="the parts list of the same geometry, e.g. bom_fork_revision_399.json")
    ap.add_argument("--envelopes", type=Path, help="step_envelopes_manifest.json (16 keepout envelopes)")
    ap.add_argument("--glove", type=Path, help="contour.glove output folder, with glb/, registration_*.json and check_*.json")
    ap.add_argument("--glove-unconfirmed", action="append", metavar="POSE", help="say on the page that the fit in this pose is to be confirmed")
    ap.add_argument("--out", type=Path, required=True, help="output self-contained HTML file")
    ap.add_argument("--part-budget", type=int, default=8000, help="triangle ceiling per rigid mesh")
    ap.add_argument("--strand-budget", type=int, default=6000, help="triangle ceiling per deforming cable strand")
    a = ap.parse_args(argv)
    try:
        res = build(a.glb_dir, a.out, a.bom, a.envelopes, a.glove, a.glove_unconfirmed, a.part_budget, a.strand_budget)
    except Rejected as exc:
        ap.exit(1, f"contour-viewer: {exc}\n")
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
