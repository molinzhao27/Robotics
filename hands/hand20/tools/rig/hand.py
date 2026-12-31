"""Read one HAND20 export (manifest.json + its GLB) and pose its links. NumPy only.

Supports 355-part rigid exports, and 412-part mechanism and 416-part working-hand exports
containing posed_world electronics (fixed board/band, rigid rear taps, and 25 wire looms).
Lengths are metres here, angles degrees.
"""
from __future__ import annotations

import hashlib
import json
import struct
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath

import numpy as np

SCHEMA = "hand20.export.v1"
# glTF is Y up. This turns it back to CAD axes: +X little finger, +Y distal, +Z back of hand.
Z_UP = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
# Positive angles turn about these link axes. Contract sign convention.
SWING, BEND = (0.0, 0.0, -1.0), (-1.0, 0.0, 0.0)
# Base to tip per digit. Used explicitly by name so manifest/JSON key order never matters.
CHAINS = {
    **{d: ("spread", "mcp", "pip", "dip") for d in ("index", "middle", "ring", "little")},
    "thumb": ("opposition", "cmc", "mcp", "ip"),
}


@dataclass(frozen=True)
class Joint:
    name: str
    digit: str
    parent: str
    axis: tuple[float, float, float]
    limits: tuple[float, float]


@dataclass
class Hand:
    path: Path
    manifest: dict
    glb_sha256: str
    manifest_sha256: str
    joints: tuple[Joint, ...]
    neutral: dict[str, np.ndarray]  # link -> 4x4 world frame, metres
    meshes: dict[str, tuple[np.ndarray, np.ndarray]] = field(repr=False)

    @property
    def parts(self):
        return self.manifest["parts"]

    @property
    def joints_by_name(self) -> dict[str, Joint]:
        return {j.name: j for j in self.joints}

    def frames(self, degrees):
        """World frame of every link at the given angles (by joint name)."""
        out = {"palm": self.neutral["palm"].copy()}
        for j in self.joints:
            step = np.linalg.inv(self.neutral[j.parent]) @ self.neutral[j.name]
            out[j.name] = out[j.parent] @ step @ turn(j.axis, degrees.get(j.name, 0.0))
        return out


def turn(axis, degrees):
    x, y, z = axis
    a = np.radians(degrees)
    K = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    T = np.eye(4)
    T[:3, :3] += np.sin(a) * K + (1.0 - np.cos(a)) * (K @ K)
    return T


def world_to_link(v: np.ndarray, frame: np.ndarray) -> np.ndarray:
    """Convert neutral world-space vertices (metres) into a link-local frame without double transform."""
    return (v - frame[:3, 3]) @ frame[:3, :3]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def inside(root, name):
    """A file named by the manifest must be a plain relative path inside the export."""
    p = PurePosixPath(name)
    if p.is_absolute() or ".." in p.parts or "\\" in name or ":" in name:
        raise ValueError(f"manifest path {name!r} is not relative to the export")
    full = Path(root) / p
    if not full.resolve().is_relative_to(Path(root).resolve()) or not full.is_file():
        raise ValueError(f"{name!r} is missing or leaves the export directory")
    return full


def _chain(manifest):
    frames, limits = manifest["world_from_body"], manifest["joint_limits_degrees"]
    joints = []
    for digit, names in CHAINS.items():
        parent = "palm"
        for kind in names:
            name = f"{digit}_{kind}"
            if name not in limits:
                raise ValueError(f"missing joint limits for {name!r}")
            axis = SWING if parent == "palm" else BEND
            joints.append(Joint(name, digit, parent, axis, tuple(map(float, limits[name]))))
            parent = name
    if {j.name for j in joints} != set(limits) or set(frames) != {"palm", *limits}:
        raise ValueError("expected a palm and the 20 named joints with limits")
    return tuple(joints)


def _glb(blob):
    """name -> (vertices, triangles, world matrix) of a plain one-primitive-per-node GLB."""
    if len(blob) < 28 or struct.unpack_from("<4sII", blob) != (b"glTF", 2, len(blob)):
        raise ValueError("not a complete glTF 2 binary")
    n = struct.unpack_from("<I", blob, 12)[0]
    tree, start = json.loads(blob[20:20 + n]), 20 + n + 8
    if any("uri" in b for b in (*tree["buffers"], *tree.get("images", ()))):
        raise ValueError("the GLB refers to external files")

    def array(i):
        a = tree["accessors"][i]
        view = tree["bufferViews"][a["bufferView"]]
        kind = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[a["componentType"]]
        width = {"SCALAR": 1, "VEC3": 3}[a["type"]]
        if view.get("byteStride", 0) not in (0, width * np.dtype(kind).itemsize):
            raise ValueError("interleaved buffers are not supported")
        at = start + view.get("byteOffset", 0) + a.get("byteOffset", 0)
        return np.frombuffer(blob, kind, a["count"] * width, at).reshape(-1, width)

    out = {}

    def visit(i, above):
        node = tree["nodes"][i]
        if {"rotation", "scale", "translation"} & set(node):
            raise ValueError("expected matrix transforms")
        T = above @ np.array(node.get("matrix", np.eye(4).ravel()), float).reshape(4, 4).T
        if "mesh" in node:
            (p,) = tree["meshes"][node["mesh"]]["primitives"]
            if node["name"] in out:
                raise ValueError(f"duplicate node {node['name']}")
            out[node["name"]] = array(p["attributes"]["POSITION"]), array(p["indices"]).reshape(-1, 3), T
        for child in node.get("children", ()):
            visit(child, T)

    for root in tree["scenes"][tree.get("scene", 0)]["nodes"]:
        visit(root, Z_UP)
    return out


def load(path, *, allow_posed=False):
    """Read and verify a strict export. Refuses anything it cannot place exactly."""
    path = Path(path)
    file = path / "manifest.json"
    m = json.loads(file.read_text())
    if m.get("schema") != SCHEMA:
        raise ValueError(f"{path} is not a {SCHEMA} export")
    if m["diagnostic"] or m["errors"]:
        raise ValueError("diagnostic or failed exports are refused")
    if not allow_posed and any(abs(v) > 1e-9 for v in m["joint_degrees"].values()):
        raise ValueError("export the neutral pose, the rig supplies all others")
    glb = inside(path, m["glb"])
    blob = glb.read_bytes()
    nodes, rows = _glb(blob), {r["name"]: r for r in m["parts"]}
    if set(nodes) != set(rows) or len(rows) != len(m["parts"]):
        raise ValueError("GLB and manifest list different parts")
    neutral = {k: np.array(T, float) for k, T in m["world_from_body"].items()}
    for T in neutral.values():
        T[:3, 3] *= 1e-3
    meshes = {}
    for name, (v, f, T) in nodes.items():
        r = rows[name]
        world = v @ T[:3, :3].T + T[:3, 3]
        box = np.array([world.min(0), world.max(0)]) * 1e3
        if len(f) != r["triangles"] or not np.allclose(box, r["bounds_mm"], atol=0.002, rtol=0):
            raise ValueError(f"{name} is not the geometry the manifest describes")
        if r["pose_mode"] in ("rigid", "posed_world"):
            if not np.allclose(T, neutral[r["link"]], atol=2e-8, rtol=0):
                raise ValueError(f"{name} is not placed by its link frame")
            meshes[name] = v, f
        else:
            raise ValueError(f"unsupported pose_mode {r['pose_mode']!r} on {name}")
    return Hand(path, m, hashlib.sha256(blob).hexdigest(), sha256(file), _chain(m), neutral, meshes)
