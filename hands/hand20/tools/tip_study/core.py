"""Select, verify, and merge bare Slim mechanism + 5 Plate graphite tips & satin dark nails into one derived GLB."""

from __future__ import annotations

import hashlib
import json
import struct
from pathlib import Path

import numpy as np

SCHEMA = "hand20.tip_study.v1"
EXPORT_SCHEMA = "hand20.export.v1"

GRAPHITE_TIP_PARTS = (
    "plate_index_dip_cup",
    "plate_middle_dip_cup",
    "plate_ring_dip_cup",
    "plate_little_dip_cup",
    "plate_thumb_ip_shell",
)
SATIN_NAIL_PARTS = (
    "plate_index_dip_nail",
    "plate_middle_dip_nail",
    "plate_ring_dip_nail",
    "plate_little_dip_nail",
    "plate_thumb_ip_nail",
)
ALLOWED_TIP_PARTS = frozenset((*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS))

# Exact canonical IDs and hardware specs for the 4 Plate palm-guard screws that
# step up from bare ISO 14581 M2x6 (grip 1.9 mm) to Plate ISO 14581 M2x8 (grip 3.9 mm)
# only when plate_shield is mounted. The derived bare+tips GLB NEVER imports M2x8.
GUARD_SCREW_IDS = (
    "palm_guard_1_screw",
    "palm_guard_2_screw",
    "palm_guard_3_screw",
    "palm_guard_4_screw",
)
BARE_GUARD_SCREW_SPEC = {
    "group": "palm", "link": "palm", "process": "buy", "material": "Steel",
    "solids": 1, "sku": "ISO 14581 M2x6", "grip_mm": 1.9,
}
PLATE_GUARD_SCREW_SPEC = {
    "group": "palm", "link": "palm", "process": "buy", "material": "Steel",
    "solids": 1, "sku": "ISO 14581 M2x8", "grip_mm": 3.9, "replaces": "ISO 14581 M2x6",
}

# Palette overrides ONLY for graphite tips and satin dark nails (sRGB hex + PBR factors).
PALETTE = {
    "graphite_tip": {"hex": "#262A2E", "metallic": 0.05, "roughness": 0.62},
    "satin_nail": {"hex": "#3A4046", "metallic": 0.08, "roughness": 0.34},
}

Z_UP = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])

RETENTION_ASSUMPTIONS = {
    "finger_cups": (
        "0.15 mm nominal slip-fit elastomer cup (TPU 95A / Shore 40A-60A cast) over bare "
        "*_dip_tip hard core (tip44); continuous >= 0.42 mm dorsal seat floor; peels off "
        "without tools to expose M1.6 tip screws; clears open DIP drive and wires."
    ),
    "finger_nails": (
        "Satin PETG nail (+0.14 mm proud) seated flush in recessed dorsal cup bed with "
        "removable 3M 9731 PSA (0.14 mm, requires ASTM D3330 coupon peel test)."
    ),
    "thumb_cap_and_nail": (
        "Soft TPU 95A dorsal cap (plate_thumb_ip_shell, treated as a clearance body) over "
        "bare thumb_ip_tip meeting bare thumb_ip_pad flush; retained solely by removable "
        "3M 9731 PSA (no mechanical clip/undercut; under thumb pinch/contact pressure, "
        "peel/shear retention requires ASTM D3330 coupon verification before production)."
    ),
    "plate_guards_excluded": (
        "All Plate palm/phalanx/spread shells (plate_shield, plate_palm, plate_palm_grip, "
        "plate_*_mcp_*, plate_*_pip_*, plate_*_spread_*, plate_thumb_mcp_*) AND the 4 longer "
        "Plate ISO 14581 M2x8 guard screws are excluded; bare palm_guard, all 4 bare "
        "ISO 14581 M2x6 guard screws, and all unmodified open MCP/PIP hardware come strictly "
        "from mechanism."
    ),
}


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _linear_rgba(hex_code: str) -> list[float]:
    c = np.array([int(hex_code[i : i + 2], 16) for i in (1, 3, 5)], float) / 255.0
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    return [round(float(x), 6) for x in lin] + [1.0]


def _read_glb(blob: bytes) -> tuple[dict, bytes, dict[str, dict]]:
    """Parse a plain trimesh glTF 2 binary and return (tree, bin_chunk, named_nodes)."""
    magic, version, size = struct.unpack_from("<4sII", blob)
    if magic != b"glTF" or version != 2 or size != len(blob):
        raise ValueError("not a complete glTF 2 binary")
    json_len, json_type = struct.unpack_from("<I4s", blob, 12)
    if json_type != b"JSON":
        raise ValueError("missing JSON chunk in GLB")
    tree = json.loads(blob[20 : 20 + json_len])
    bin_at = 20 + json_len
    bin_len, bin_type = struct.unpack_from("<I4s", blob, bin_at)
    if bin_type != b"BIN\x00":
        raise ValueError("missing BIN chunk in GLB")
    buf = blob[bin_at + 8 : bin_at + 8 + bin_len]

    def read_accessor(idx: int) -> np.ndarray:
        acc = tree["accessors"][idx]
        bv = tree["bufferViews"][acc["bufferView"]]
        dtype = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[acc["componentType"]]
        width = {"SCALAR": 1, "VEC3": 3}[acc["type"]]
        stride = bv.get("byteStride", 0)
        if stride not in (0, width * np.dtype(dtype).itemsize):
            raise ValueError("interleaved GLB buffers are not supported")
        offset = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        return np.frombuffer(buf, dtype, acc["count"] * width, offset).reshape(-1, width)

    nodes: dict[str, dict] = {}

    def visit(i: int, parent: np.ndarray):
        nd = tree["nodes"][i]
        if {"rotation", "scale", "translation"} & set(nd):
            raise ValueError(f"{nd.get('name')}: expected matrix transforms")
        mat = np.array(nd.get("matrix", np.eye(4).ravel()), float).reshape(4, 4).T
        world = parent @ mat
        if "mesh" in nd:
            (prim,) = tree["meshes"][nd["mesh"]]["primitives"]
            pos = read_accessor(prim["attributes"]["POSITION"])
            idx = read_accessor(prim["indices"]).reshape(-1, 3)
            mat_idx = prim.get("material")
            mat_def = tree["materials"][mat_idx] if mat_idx is not None else None
            nodes[nd["name"]] = {
                "positions": pos.copy(),
                "indices": idx.copy(),
                "matrix_gltf": (np.linalg.inv(Z_UP) @ world).copy(),
                "world_cad": world.copy(),
                "material": mat_def,
            }
        for child in nd.get("children", ()):
            visit(child, world)

    for root in tree["scenes"][tree.get("scene", 0)]["nodes"]:
        visit(root, Z_UP)
    return tree, buf, nodes


def _load_validated_export(folder: Path, expected_variant: str, *, allow_cover_only: bool = False) -> tuple[dict, str, dict[str, dict]]:
    folder = Path(folder).resolve()
    mpath = folder / "manifest.json"
    if not mpath.is_file():
        raise ValueError(f"{folder}: missing manifest.json")
    manifest = json.loads(mpath.read_text())
    cover_only_ok = (
        allow_cover_only
        and expected_variant == "mechanical"
        and manifest.get("modules") == ["mechanical"]
    )
    faults = {
        "not a hand20.export.v1 manifest": manifest.get("schema") != EXPORT_SCHEMA,
        f"expected variant {expected_variant!r}, got {manifest.get('variant')!r}": manifest.get("variant") != expected_variant,
        "diagnostic export": manifest.get("diagnostic") is not False,
        "export has errors": manifest.get("errors") != [],
        "not a full module='all' export": manifest.get("module") != "all" and not cover_only_ok,
        "missing glb": not manifest.get("glb"),
    }
    if bad := [msg for msg, flag in faults.items() if flag]:
        raise ValueError(f"{folder.name}: {', '.join(bad)}")
    glb_path = folder / manifest["glb"]
    if not glb_path.is_file():
        raise ValueError(f"{folder.name}: GLB file {manifest['glb']!r} is missing")
    blob = glb_path.read_bytes()
    glb_sha = sha256_bytes(blob)
    _, _, nodes = _read_glb(blob)
    rows = {r["name"]: r for r in manifest["parts"]}
    if set(rows) != set(nodes):
        raise ValueError(f"{folder.name}: GLB nodes and manifest parts differ")
    # Verify every node's geometry against its manifest (fail closed).
    for name, nd in nodes.items():
        row = rows[name]
        v, f, T = nd["positions"], nd["indices"], nd["world_cad"]
        world = v @ T[:3, :3].T + T[:3, 3]
        box = np.array([world.min(0), world.max(0)]) * 1e3
        if len(f) != row["triangles"] or not np.allclose(box, row["bounds_mm"], atol=0.02):
            raise ValueError(f"{folder.name}: {name} GLB geometry disagrees with manifest")
    return manifest, glb_sha, nodes


def _matches_guard_spec(row: dict, spec: dict) -> bool:
    meta = row.get("meta") or {}
    for k in ("group", "link", "process", "material", "solids", "sku"):
        if row.get(k) != spec[k]:
            return False
    if meta.get("sku") != spec["sku"] or meta.get("grip_mm") != spec["grip_mm"]:
        return False
    if "replaces" in spec and meta.get("replaces") != spec["replaces"]:
        return False
    return True


def _check_base_identity(mech_m: dict, plate_m: dict, strict_stl_hash: bool, *, allow_cover_only: bool = False) -> dict:
    """Verify the two exports share the exact same pose, skeleton, and unmodified bare mechanism.

    Explicitly allows ONLY the complete 4-screw Plate palm-guard substitution
    (palm_guard_{1..4}_screw: ISO 14581 M2x6 -> ISO 14581 M2x8 when plate_shield is present).
    All remaining bare mechanism parts must match identically; fails closed on incomplete,
    mixed, or non-guard substitutions. When allow_cover_only=True and plate_m has
    modules==['mechanical'], verifies skeleton/pose/world_from_body parity and cover-only
    exclusivity (triage mode; full release runs require module=='all' and --strict-stl-hash).
    """
    for key in ("profile", "pose", "skeleton_sha256", "joint_degrees"):
        if mech_m.get(key) != plate_m.get(key):
            raise ValueError(f"exports disagree on {key}")
    r_mech = {r["name"]: r for r in mech_m["parts"]}
    r_plate = {r["name"]: r for r in plate_m["parts"]}
    if allow_cover_only and plate_m.get("modules") == ["mechanical"]:
        if strict_stl_hash:
            raise ValueError("--strict-stl-hash requires a full module='all' mechanical export, not cover-only")
        if mech_m.get("world_from_body") != plate_m.get("world_from_body"):
            raise ValueError("exports disagree on world_from_body frames")
        non_cover = sorted(k for k, r in r_plate.items() if r["group"] != "mechanical")
        if non_cover:
            raise ValueError(f"cover-only mechanical export contains non-cover parts: {non_cover[:6]}")
        missing_tips = sorted(ALLOWED_TIP_PARTS - set(r_plate))
        if missing_tips:
            raise ValueError(f"mechanical export is missing required fingertip parts: {missing_tips}")
        return {
            "mode": "cover_only_triage",
            "mechanism_parts_total": len(r_mech),
            "remaining_bare_parts_verified": 0,
            "exact_stl_sha256_matches": 0,
            "excluded_plate_guard_screw_swaps": [],
            "retained_bare_guard_screws": sorted(GUARD_SCREW_IDS) if set(GUARD_SCREW_IDS) <= set(r_mech) else [],
            "excluded_plate_parts": sorted(set(r_plate) - ALLOWED_TIP_PARTS),
        }
    missing = sorted(set(r_mech) - set(r_plate))
    if missing:
        raise ValueError(f"mechanical export is missing bare hardware parts: {missing[:6]}")
    extra = {k: r_plate[k] for k in set(r_plate) - set(r_mech)}
    non_cover_extra = sorted(k for k, r in extra.items() if r["group"] != "mechanical")
    if non_cover_extra:
        raise ValueError(f"mechanical export has unexpected non-cover hardware: {non_cover_extra[:6]}")
    missing_tips = sorted(ALLOWED_TIP_PARTS - set(extra))
    if missing_tips:
        raise ValueError(f"mechanical export is missing required fingertip parts: {missing_tips}")

    guard_set = set(GUARD_SCREW_IDS)
    swapped_guards: list[str] = []
    unswapped_guards: list[str] = []
    stl_exact = 0
    remaining_verified = 0

    for name, a in r_mech.items():
        b = r_plate[name]
        if name in guard_set and a.get("sku") != b.get("sku"):
            if "plate_shield" not in extra:
                raise ValueError(f"guard screw swap on {name} refused without plate_shield in mechanical export")
            if not _matches_guard_spec(a, BARE_GUARD_SCREW_SPEC):
                raise ValueError(f"unexpected bare guard screw spec on {name}: {a.get('sku')!r}")
            if not _matches_guard_spec(b, PLATE_GUARD_SCREW_SPEC):
                raise ValueError(f"unexpected Plate guard screw spec on {name}: {b.get('sku')!r}")
            if not np.allclose(a["world_from_stl"], b["world_from_stl"], atol=1e-9):
                raise ValueError(f"guard screw swap on {name}: world_from_stl differs")
            # M2x8 adds 2 mm of M2 shank (~6.28 mm^3) over M2x6.
            if not (4.0 <= (b["volume_mm3"] - a["volume_mm3"]) <= 9.0):
                raise ValueError(f"guard screw swap on {name}: unexpected M2x8-vs-M2x6 volume delta")
            swapped_guards.append(name)
            continue

        for key in ("link", "group", "process", "material", "solids", "sku"):
            if a.get(key) != b.get(key):
                raise ValueError(f"base hardware mismatch on {name}: {key} differs")
        if not np.allclose(a["world_from_stl"], b["world_from_stl"], atol=1e-9):
            raise ValueError(f"base hardware mismatch on {name}: world_from_stl differs")
        vol_tol = max(0.001, 1e-5 * max(abs(a["volume_mm3"]), 1.0))
        if abs(a["volume_mm3"] - b["volume_mm3"]) > vol_tol:
            raise ValueError(f"base hardware mismatch on {name}: volume differs")
        if not np.allclose(a["center_mm"], b["center_mm"], atol=0.001):
            raise ValueError(f"base hardware mismatch on {name}: center_mm differs")
        if not np.allclose(a["bounds_mm"], b["bounds_mm"], atol=0.05):
            raise ValueError(f"base hardware mismatch on {name}: bounds_mm differs")
        if a["stl_sha256"] == b["stl_sha256"]:
            stl_exact += 1
        elif strict_stl_hash:
            raise ValueError(f"base hardware STL digest differs on {name} (--strict-stl-hash)")
        if name in guard_set:
            unswapped_guards.append(name)
        else:
            remaining_verified += 1

    if swapped_guards and len(swapped_guards) != len(GUARD_SCREW_IDS):
        raise ValueError(
            f"incomplete or mixed Plate guard screw swap: swapped={sorted(swapped_guards)}, "
            f"unswapped={sorted(unswapped_guards)}"
        )

    return {
        "mode": "full_assembly_verified",
        "mechanism_parts_total": len(r_mech),
        "remaining_bare_parts_verified": remaining_verified,
        "exact_stl_sha256_matches": stl_exact,
        "excluded_plate_guard_screw_swaps": sorted(swapped_guards),
        "retained_bare_guard_screws": sorted(GUARD_SCREW_IDS) if swapped_guards else [],
        "excluded_plate_parts": sorted(set(extra) - ALLOWED_TIP_PARTS),
    }


def _write_glb(path: Path, parts: list[tuple[str, dict, dict]]) -> str:
    """Pack named meshes into one portable glTF 2 binary with explicit PBR materials."""
    bin_chunks = bytearray()
    buffer_views = []
    accessors = []
    meshes = []
    nodes = []
    materials = []
    mat_index: dict[str, int] = {}

    def pad4():
        rem = len(bin_chunks) % 4
        if rem:
            bin_chunks.extend(b"\x00" * (4 - rem))

    def get_mat(mat_def: dict) -> int:
        key = json.dumps(mat_def, sort_keys=True)
        if key not in mat_index:
            mat_index[key] = len(materials)
            materials.append(mat_def)
        return mat_index[key]

    for name, nd, mat_def in parts:
        pos = np.ascontiguousarray(nd["positions"], dtype="<f4")
        idx = np.ascontiguousarray(nd["indices"].ravel(), dtype="<u4")

        pad4()
        pos_off = len(bin_chunks)
        bin_chunks.extend(pos.tobytes())
        bv_pos = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": pos_off, "byteLength": pos.nbytes, "target": 34962})
        acc_pos = len(accessors)
        accessors.append({
            "bufferView": bv_pos, "componentType": 5126, "count": len(pos), "type": "VEC3",
            "min": [float(x) for x in pos.min(0)], "max": [float(x) for x in pos.max(0)],
        })

        pad4()
        idx_off = len(bin_chunks)
        bin_chunks.extend(idx.tobytes())
        bv_idx = len(buffer_views)
        buffer_views.append({"buffer": 0, "byteOffset": idx_off, "byteLength": idx.nbytes, "target": 34963})
        acc_idx = len(accessors)
        accessors.append({
            "bufferView": bv_idx, "componentType": 5125, "count": len(idx), "type": "SCALAR",
        })

        mesh_i = len(meshes)
        meshes.append({
            "name": name,
            "primitives": [{"attributes": {"POSITION": acc_pos}, "indices": acc_idx, "material": get_mat(mat_def)}],
        })
        nodes.append({
            "name": name,
            "mesh": mesh_i,
            "matrix": [float(x) for x in nd["matrix_gltf"].T.ravel()],
        })

    pad4()
    tree = {
        "asset": {"version": "2.0", "generator": "hand20.tools.tip_study"},
        "scene": 0,
        "scenes": [{"nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"byteLength": len(bin_chunks)}],
    }
    jbytes = json.dumps(tree, separators=(",", ":"), sort_keys=True).encode("utf-8")
    jpad = (-len(jbytes)) % 4
    jbytes += b" " * jpad
    total = 12 + 8 + len(jbytes) + 8 + len(bin_chunks)
    blob = (
        struct.pack("<4sII", b"glTF", 2, total)
        + struct.pack("<I4s", len(jbytes), b"JSON")
        + jbytes
        + struct.pack("<I4s", len(bin_chunks), b"BIN\x00")
        + bytes(bin_chunks)
    )
    path.write_bytes(blob)
    return sha256_bytes(blob)


def build_tip_study(
    mechanism_dir: Path,
    mechanical_dir: Path,
    out_dir: Path,
    *,
    name: str = "p58_bare_with_graphite_tips",
    strict_stl_hash: bool = False,
    allow_cover_only: bool = False,
) -> dict:
    """Validate both exports, verify base-mesh identity, and emit one derived GLB + metadata JSON."""
    mech_m, mech_glb_sha, mech_nodes = _load_validated_export(mechanism_dir, "mechanism")
    plate_m, plate_glb_sha, plate_nodes = _load_validated_export(
        mechanical_dir, "mechanical", allow_cover_only=allow_cover_only
    )
    identity = _check_base_identity(
        mech_m, plate_m, strict_stl_hash=strict_stl_hash, allow_cover_only=allow_cover_only
    )

    graphite_mat = {
        "name": "tip_study_graphite_tip",
        "pbrMetallicRoughness": {
            "baseColorFactor": _linear_rgba(PALETTE["graphite_tip"]["hex"]),
            "metallicFactor": PALETTE["graphite_tip"]["metallic"],
            "roughnessFactor": PALETTE["graphite_tip"]["roughness"],
        },
    }
    nail_mat = {
        "name": "tip_study_satin_nail",
        "pbrMetallicRoughness": {
            "baseColorFactor": _linear_rgba(PALETTE["satin_nail"]["hex"]),
            "metallicFactor": PALETTE["satin_nail"]["metallic"],
            "roughnessFactor": PALETTE["satin_nail"]["roughness"],
        },
    }

    selected: list[tuple[str, dict, dict]] = []
    for row in mech_m["parts"]:
        pname = row["name"]
        nd = mech_nodes[pname]
        mat_def = nd["material"] or {
            "name": row["color"],
            "pbrMetallicRoughness": {
                "baseColorFactor": _linear_rgba(row["color"]),
                "metallicFactor": 0.1,
                "roughnessFactor": 0.6,
            },
        }
        selected.append((pname, nd, mat_def))

    selected_tips = []
    for pname in (*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS):
        mat_def = graphite_mat if pname in GRAPHITE_TIP_PARTS else nail_mat
        selected.append((pname, plate_nodes[pname], mat_def))
        selected_tips.append(pname)

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    glb_path = out_dir / f"{name}.glb"
    derived_sha = _write_glb(glb_path, selected)

    # Roundtrip check the written GLB (fail closed).
    _, _, check_nodes = _read_glb(glb_path.read_bytes())
    if len(check_nodes) != len(mech_m["parts"]) + len(ALLOWED_TIP_PARTS):
        glb_path.unlink()
        raise ValueError("derived GLB node count mismatch")
    if set(check_nodes) & set(identity["excluded_plate_parts"]):
        glb_path.unlink()
        raise ValueError("excluded Plate part leaked into derived GLB")

    plate_rows = {r["name"]: r for r in plate_m["parts"]}
    tip_summary = {
        pname: {
            "link": plate_rows[pname]["link"],
            "process": plate_rows[pname]["process"],
            "material": plate_rows[pname]["material"],
            "bounds_mm": plate_rows[pname]["bounds_mm"],
            "role": "graphite_tip" if pname in GRAPHITE_TIP_PARTS else "satin_nail",
        }
        for pname in selected_tips
    }

    report = {
        "schema": SCHEMA,
        "supplemental_study": True,
        "not_a_released_variant": True,
        "study_labels": {
            "study_exposed": True,
            "no_clearance_claims": True,
            "no_motion_claims": True,
            "actual_protrusions_unmodified": True,
        },
        "profile": mech_m.get("profile", "baseline"),
        "pose": mech_m["pose"],
        "skeleton_sha256": mech_m["skeleton_sha256"],
        "joint_degrees": mech_m["joint_degrees"],
        "world_from_body": mech_m.get("world_from_body", {}),
        "sources": {
            "mechanism": {"parts": len(mech_m["parts"]), "glb_sha256": mech_glb_sha},
            "mechanical": {"parts": len(plate_m["parts"]), "glb_sha256": plate_glb_sha},
        },
        "identity_check": identity,
        "selected_tip_parts": selected_tips,
        "tip_parts_detail": tip_summary,
        "palette_overrides": PALETTE,
        "retention_assumptions": RETENTION_ASSUMPTIONS,
        "output": {
            "glb": glb_path.name,
            "glb_sha256": derived_sha,
            "total_parts": len(selected),
            "mechanism_parts": len(mech_m["parts"]),
            "tip_parts": len(selected_tips),
        },
    }
    (out_dir / f"{name}.json").write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    return report
