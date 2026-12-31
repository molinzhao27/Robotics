"""Read-only mesh loaders for HAND20 surface integrity audits (STL, GLB, NPZ, export dirs).

Preserves raw triangle geometry without auto-repair. Tracks exact SHA-256 export
identifiers and source floating-point precision (float32 vs float64) so downstream
crossing checks can compute conservative quantization bounds.
"""
from __future__ import annotations

from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
import struct
from typing import Any

import numpy as np

# glTF Y-up to CAD Z-up (matches hand20/render/cad.py)
_GLTF_Z_UP = np.array(
    [[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
)


@dataclass(frozen=True)
class LoadedMesh:
    """Immutable exported triangle mesh ready for read-only integrity auditing."""

    identifier: str
    source_path: str
    sha256: str
    vertices: np.ndarray  # (N, 3) float64 in mm
    faces: np.ndarray  # (M, 3) int32
    source_dtype: str  # "float32" or "float64"
    meta: dict[str, Any]


def file_sha256(path: Path) -> str:
    h = sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_stl(path: Path, *, identifier: str | None = None) -> LoadedMesh:
    """Read binary or ASCII STL without repairing triangles.

    Binary STL stores unindexed float32 triangle soups; exact identical vertices are
    indexed via np.unique solely to reconstruct edge adjacency (zero coordinate change).
    """
    raw = path.read_bytes()
    digest = sha256(raw).hexdigest()
    ident = identifier or path.name

    if len(raw) >= 84:
        n_tri = struct.unpack_from("<I", raw, 80)[0]
        if 84 + n_tri * 50 == len(raw):
            dt = np.dtype([("normal", "<f4", (3,)), ("verts", "<f4", (3, 3)), ("attr", "<u2")])
            arr = np.frombuffer(raw, dtype=dt, offset=84, count=n_tri)
            v_f32 = arr["verts"].reshape(-1, 3)
            # Exact bitwise deduplication of identical float32 coordinates
            uniq_v, inv = np.unique(v_f32, axis=0, return_inverse=True)
            return LoadedMesh(
                identifier=ident,
                source_path=path.name,
                sha256=digest,
                vertices=uniq_v.astype(np.float64),
                faces=inv.reshape(-1, 3).astype(np.int32),
                source_dtype="float32",
                meta={"format": "binary_stl", "raw_triangles": int(n_tri)},
            )

    # ASCII STL fallback
    verts = []
    for line in raw.decode("utf-8", errors="replace").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
    v_f64 = np.asarray(verts, dtype=np.float64)
    if len(v_f64) == 0:
        return LoadedMesh(ident, path.name, digest, np.zeros((0, 3)), np.zeros((0, 3), np.int32), "float64", {"format": "ascii_stl"})
    uniq_v, inv = np.unique(v_f64, axis=0, return_inverse=True)
    return LoadedMesh(
        identifier=ident,
        source_path=path.name,
        sha256=digest,
        vertices=uniq_v,
        faces=inv.reshape(-1, 3).astype(np.int32),
        source_dtype="float64",
        meta={"format": "ascii_stl", "raw_triangles": int(len(v_f64) // 3)},
    )


def load_glb(
    path: Path,
    *,
    name_filter: tuple[str, ...] | None = None,
    manifest: dict[str, Any] | None = None,
) -> list[LoadedMesh]:
    """Read meshes from a HAND20 glTF2 binary (assembly.glb) in CAD link-local mm.

    In HAND20 assembly.glb, mesh POSITION accessors are float32 metres in each part's
    link frame; we convert metres -> mm directly without modifying topology.
    """
    blob = path.read_bytes()
    digest = sha256(blob).hexdigest()
    magic, version, size = struct.unpack_from("<4sII", blob)
    if magic != b"glTF" or version != 2 or size != len(blob):
        raise ValueError(f"{path.name}: not a valid glTF 2 binary")
    n_json, _ = struct.unpack_from("<I4s", blob, 12)
    tree = json.loads(blob[20 : 20 + n_json])
    bin_start = 20 + n_json + 8

    parts_meta = {p["name"]: p for p in (manifest or {}).get("parts", [])}

    def read_accessor(idx: int) -> np.ndarray:
        acc = tree["accessors"][idx]
        bv = tree["bufferViews"][acc["bufferView"]]
        kind = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[acc["componentType"]]
        width = {"SCALAR": 1, "VEC3": 3}[acc["type"]]
        off = bin_start + bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        arr = np.frombuffer(blob, dtype=kind, count=acc["count"] * width, offset=off)
        return arr.reshape(-1, width) if width > 1 else arr

    out: list[LoadedMesh] = []
    for node in tree.get("nodes", []):
        if "mesh" not in node or "name" not in node:
            continue
        name = str(node["name"])
        if name_filter and not any(tok in name for tok in name_filter):
            continue
        prim = tree["meshes"][node["mesh"]]["primitives"][0]
        v_raw = read_accessor(prim["attributes"]["POSITION"])
        f_raw = read_accessor(prim["indices"]).astype(np.int32).reshape(-1, 3)
        # Deduplicate exact identical float32 vertices (GLB often splits vertices for flat normals)
        uniq_v, inv = np.unique(v_raw, axis=0, return_inverse=True)
        v_mm = uniq_v.astype(np.float64) * 1e3
        f_dedup = inv[f_raw].astype(np.int32)
        pmeta = parts_meta.get(name, {})
        out.append(
            LoadedMesh(
                identifier=name,
                source_path=f"{path.name}:{name}",
                sha256=digest,
                vertices=v_mm,
                faces=f_dedup,
                source_dtype="float32",
                meta={
                    "format": "glb_node",
                    "group": pmeta.get("group"),
                    "link": pmeta.get("link"),
                    "material": pmeta.get("material"),
                    "pose": (manifest or {}).get("pose"),
                    "variant": (manifest or {}).get("variant"),
                },
            )
        )
    return out


def load_mesh_file(path: Path, *, name_filter: tuple[str, ...] | None = None) -> list[LoadedMesh]:
    """Load one mesh file (.stl, .glb, or .npz) into a list of LoadedMesh objects."""
    suf = path.suffix.lower()
    if suf == ".stl":
        return [load_stl(path)]
    if suf == ".glb":
        manifest = None
        mp = path.parent / "manifest.json"
        if mp.is_file():
            manifest = json.loads(mp.read_text())
        return load_glb(path, name_filter=name_filter, manifest=manifest)
    if suf == ".npz":
        digest = file_sha256(path)
        data = np.load(path, allow_pickle=False)
        if "v" in data and "f" in data:
            v = np.asarray(data["v"])
            f = np.asarray(data["f"], dtype=np.int32)
            return [
                LoadedMesh(
                    identifier=path.stem,
                    source_path=path.name,
                    sha256=digest,
                    vertices=v.astype(np.float64),
                    faces=f,
                    source_dtype=str(v.dtype),
                    meta={"format": "npz"},
                )
            ]
        raise ValueError(f"{path.name}: expected 'v' and 'f' arrays in .npz")
    raise ValueError(f"Unsupported mesh extension: {path.suffix}")


# The four Plate cast-elastomer finger contact cups exported under reference/ (fb68e4fc+).
_FALLBACK_REFERENCE_CAST_CUPS: tuple[str, ...] = (
    "plate_index_dip_cup.stl",
    "plate_middle_dip_cup.stl",
    "plate_ring_dip_cup.stl",
    "plate_little_dip_cup.stl",
)


def discover_export_meshes(
    root: Path,
    *,
    cover_only: bool = True,
    name_filter: tuple[str, ...] | None = None,
) -> list[LoadedMesh]:
    """Discover real exported bodies from an export directory (manifest.json + assembly.glb / stl/ + reference/ cups)."""
    if root.is_file():
        return load_mesh_file(root, name_filter=name_filter)
    if not root.is_dir():
        raise FileNotFoundError(f"Export path does not exist: {root}")

    cover_groups = {"balanced", "organic", "mechanical"}
    cover_tokens = ("glove", "skin", "shell", "pearl", "contour", "balanced", "plate", "nail", "pad", "cuff")

    manifest_path = root / "manifest.json"
    glb_path = root / "assembly.glb"
    if manifest_path.is_file() and glb_path.is_file():
        manifest = json.loads(manifest_path.read_text())
        all_nodes = load_glb(glb_path, name_filter=name_filter, manifest=manifest)
        if cover_only and not name_filter:
            selected = [
                m
                for m in all_nodes
                if (m.meta.get("group") in cover_groups)
                or any(tok in m.identifier.lower() for tok in cover_tokens)
            ]
            return selected
        return all_nodes

    # Otherwise scan stl/ subdirectory (or direct *.stl files) plus ONLY the four
    # intended cast contact cup bodies under reference/ (retaining all other reference/
    # exclusions and avoiding duplicates if already present in stl/).
    stl_dir = root / "stl" if (root / "stl").is_dir() else root
    stls = sorted(stl_dir.glob("*.stl"))
    seen_names: set[str] = set()
    out: list[LoadedMesh] = []
    for sp in stls:
        seen_names.add(sp.name)
        if name_filter and not any(tok in sp.name for tok in name_filter):
            continue
        out.append(load_stl(sp))

    ref_dir = root / "reference"
    if ref_dir.is_dir():
        for cup_name in _FALLBACK_REFERENCE_CAST_CUPS:
            if cup_name in seen_names:
                continue
            cp = ref_dir / cup_name
            if not cp.is_file():
                continue
            if name_filter and not any(tok in cp.name for tok in name_filter):
                continue
            seen_names.add(cup_name)
            out.append(load_stl(cp))
    return out
