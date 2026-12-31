"""Real B-rep and triangle-mesh geometry loaders, local DIP/IP transforms, exact sectioning,
and true 3D distance / wall-thickness / printability metrology for HAND20 Slim fingertips.

Works from live CadQuery/OCCT builders (slim.links, slim.thumb, slim.assembly),
implicit/mesh glove builders (docs/design/slim/shell.py), or frozen exports
(STEP, STL, GLB, NPZ + manifest.json). Read-only: never modifies CAD models.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import struct
from typing import Any

for _var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
    "NUMEXPR_NUM_THREADS",
    "VTK_SMP_MAX_THREADS",
    "TBB_NUM_THREADS",
):
    os.environ.setdefault(_var, "1")

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GCPnts import GCPnts_UniformDeflection
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from OCP.OSD import OSD_Parallel, OSD_ThreadPool
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from scipy.spatial import cKDTree

from handcad.core import place
from slim import links as slim_links
from slim import profile as slim_profile
from slim import thumb as slim_thumb

DIGITS = slim_profile.DIGITS  # ("index", "middle", "ring", "little", "thumb")
FINGERS = slim_profile.FINGERS

# glTF Y-up to CAD Z-up (same as render/cad.py)
_GLTF_Z_UP = np.array(
    [[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
)


def limit_occt() -> None:
    """Constrain OCCT process-local thread pool to 1 thread."""
    OSD_Parallel.SetUseOcctThreads_s(True)
    pool = OSD_ThreadPool.DefaultPool_s(1)
    if pool.NbThreads() != 1:
        pool.Init(1)
    pool.SetNbDefaultThreadsToLaunch(1)


def terminal_joint(digit: str) -> str:
    return "thumb_ip" if digit == "thumb" else f"{digit}_dip"


def transform_points(pts: np.ndarray, T: np.ndarray) -> np.ndarray:
    """Apply a 4x4 rigid transform to (N, 3) points."""
    p = np.asarray(pts, dtype=float)
    if p.size == 0:
        return p.reshape(0, 3)
    return p @ T[:3, :3].T + T[:3, 3]


@dataclass
class TriangleMesh:
    """Watertight or open triangle mesh in local DIP/IP mm coordinates."""

    vertices: np.ndarray  # (N, 3) float64
    faces: np.ndarray  # (M, 3) int32
    nail_mask: np.ndarray | None = None  # (N,) bool or float (nail <= 0 is inside nail)
    source: str = ""

    def transformed(self, T: np.ndarray) -> TriangleMesh:
        return TriangleMesh(
            vertices=transform_points(self.vertices, T),
            faces=self.faces.copy(),
            nail_mask=None if self.nail_mask is None else self.nail_mask.copy(),
            source=self.source,
        )

    def face_normals(self) -> np.ndarray:
        v0 = self.vertices[self.faces[:, 0]]
        v1 = self.vertices[self.faces[:, 1]]
        v2 = self.vertices[self.faces[:, 2]]
        n = np.cross(v1 - v0, v2 - v0)
        norm = np.linalg.norm(n, axis=1, keepdims=True)
        return n / np.maximum(norm, 1e-12)

    def vertex_normals(self) -> np.ndarray:
        fn = self.face_normals()
        vn = np.zeros_like(self.vertices, dtype=float)
        for k in range(3):
            np.add.at(vn, self.faces[:, k], fn)
        norm = np.linalg.norm(vn, axis=1, keepdims=True)
        return vn / np.maximum(norm, 1e-12)

    def clip_box(
        self,
        xlim: tuple[float, float],
        ylim: tuple[float, float],
        zlim: tuple[float, float],
    ) -> TriangleMesh:
        """Keep triangles with at least one vertex inside the local bounding box."""
        v = self.vertices
        inside = (
            (v[:, 0] >= xlim[0])
            & (v[:, 0] <= xlim[1])
            & (v[:, 1] >= ylim[0])
            & (v[:, 1] <= ylim[1])
            & (v[:, 2] >= zlim[0])
            & (v[:, 2] <= zlim[1])
        )
        keep_f = inside[self.faces].any(axis=1)
        if not keep_f.any():
            return TriangleMesh(
                np.zeros((0, 3), float), np.zeros((0, 3), np.int32), None, self.source
            )
        sub_f = self.faces[keep_f]
        uniq, inv = np.unique(sub_f.ravel(), return_inverse=True)
        new_v = v[uniq]
        new_f = inv.reshape(-1, 3).astype(np.int32)
        new_nm = None if self.nail_mask is None else self.nail_mask[uniq]
        return TriangleMesh(new_v, new_f, new_nm, self.source)


@dataclass
class DigitGeometry:
    """All real terminal parts for one digit transformed into local DIP/IP frame (mm).

    Local frame: origin at DIP/IP pivot, +X lateral/output, +Y distal, +Z dorsal UP.
    """

    digit: str
    joint: str
    L3_mm: float
    world_from_local: np.ndarray
    hard_tip: cq.Shape | None = None
    tongue: cq.Shape | None = None
    screws: list[cq.Shape] = field(default_factory=list)
    thumb_pad: cq.Shape | None = None
    cover_solids: list[cq.Shape] = field(default_factory=list)
    glove_mesh: TriangleMesh | None = None
    nail_mesh: TriangleMesh | None = None
    provenance: dict[str, Any] = field(default_factory=dict)


# ---- Tessellation & Mesh I/O -----------------------------------------------


def tessellate_shape(shape: cq.Shape, tolerance: float = 0.05, angular: float = 0.15) -> TriangleMesh:
    """Tessellate a CadQuery B-rep shape into a TriangleMesh."""
    verts, tris = shape.tessellate(tolerance, angular)
    v = np.array([(p.x, p.y, p.z) for p in verts], dtype=float)
    f = np.array(tris, dtype=np.int32)
    return TriangleMesh(v, f, source="occt_tessellation")


def load_stl(path: Path) -> TriangleMesh:
    """Read binary or ASCII STL into a TriangleMesh (pure numpy, no external deps)."""
    raw = path.read_bytes()
    if len(raw) >= 84:
        n_tri = struct.unpack_from("<I", raw, 80)[0]
        if 84 + n_tri * 50 == len(raw):
            dt = np.dtype(
                [("normal", "<f4", (3,)), ("verts", "<f4", (3, 3)), ("attr", "<u2")]
            )
            arr = np.frombuffer(raw, dtype=dt, offset=84, count=n_tri)
            v_flat = arr["verts"].reshape(-1, 3).astype(np.float64)
            # Deduplicate vertices to clean manifold mesh
            v_round = np.round(v_flat, 6)
            _, idx, inv = np.unique(v_round, axis=0, return_index=True, return_inverse=True)
            return TriangleMesh(v_flat[idx], inv.reshape(-1, 3).astype(np.int32), source=str(path.name))
    # Fallback ASCII STL
    verts = []
    for line in raw.decode("utf-8", errors="replace").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
    v_flat = np.asarray(verts, dtype=float)
    f = np.arange(len(v_flat), dtype=np.int32).reshape(-1, 3)
    return TriangleMesh(v_flat, f, source=str(path.name))


def load_glb_nodes(path: Path) -> dict[str, TriangleMesh]:
    """Read a HAND20 glTF2 binary (assembly.glb) into {node_name: TriangleMesh} in CAD mm.

    Uses the exact same glTF accessor/Z-up convention as hand20/render/cad.py.
    """
    blob = path.read_bytes()
    magic, version, size = struct.unpack_from("<4sII", blob)
    if magic != b"glTF" or version != 2 or size != len(blob):
        raise ValueError(f"{path.name}: not a complete glTF 2 binary")
    n_json, _ = struct.unpack_from("<I4s", blob, 12)
    tree = json.loads(blob[20 : 20 + n_json])
    bin_start = 20 + n_json + 8

    def read_accessor(idx: int) -> np.ndarray:
        acc = tree["accessors"][idx]
        bv = tree["bufferViews"][acc["bufferView"]]
        kind = {5126: "<f4", 5125: "<u4", 5123: "<u2"}[acc["componentType"]]
        width = {"SCALAR": 1, "VEC3": 3}[acc["type"]]
        off = bin_start + bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        arr = np.frombuffer(blob, dtype=kind, count=acc["count"] * width, offset=off)
        return arr.reshape(-1, width) if width > 1 else arr

    out: dict[str, TriangleMesh] = {}
    for node in tree.get("nodes", []):
        if "mesh" not in node or "name" not in node:
            continue
        prim = tree["meshes"][node["mesh"]]["primitives"][0]
        v = read_accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        f = read_accessor(prim["indices"]).astype(np.int32).reshape(-1, 3)
        # In HAND20 assembly.glb, mesh vertices are already in CAD link-local (X,Y,Z) metres;
        # the glTF Y-up transform lives on the node matrix. Convert metres -> mm directly.
        v_cad = v * 1e3
        out[node["name"]] = TriangleMesh(v_cad, f, source=f"{path.name}:{node['name']}")
    return out


def load_step_shape(path: Path) -> cq.Shape:
    """Import a STEP file as a CadQuery Shape (single-threaded OCCT)."""
    limit_occt()
    wp = cq.importers.importStep(str(path))
    vals = wp.vals()
    if len(vals) == 1:
        return vals[0]
    return cq.Compound.makeCompound(vals)


# ---- Live CAD & Shell Builders ---------------------------------------------


def load_from_slim_cad(
    pose: str | dict[str, float] = "neutral",
    digits: tuple[str, ...] = DIGITS,
) -> dict[str, DigitGeometry]:
    """Build genuine HAND20 Slim terminal B-rep solids and transform to local DIP/IP frames.

    Supports any named pose or custom joint-angle mapping; every posed world solid is
    transformed back via inv(slim.profile.frames(pose)[joint]).
    """
    limit_occt()
    q = slim_profile.pose(pose)
    F = slim_profile.frames(q)
    D = slim_profile.delta(q)
    pose_name = pose if isinstance(pose, str) else "custom"

    out: dict[str, DigitGeometry] = {}
    for digit in digits:
        joint = terminal_joint(digit)
        T_wl = F[joint]
        T_lw = np.linalg.inv(T_wl)
        L3 = float(slim_profile.lengths(digit)[2])

        raw_parts = slim_thumb.terminal() if digit == "thumb" else slim_links.terminal(joint)
        dg = DigitGeometry(
            digit=digit,
            joint=joint,
            L3_mm=L3,
            world_from_local=T_wl,
            provenance={"source": "slim_cad_builder", "pose": pose_name, "parts": []},
        )
        for part in raw_parts:
            posed_shape = place(part.shape, D[part.link])
            local_shape = place(posed_shape, T_lw)
            dg.provenance["parts"].append(part.name)
            if part.name.endswith("_tip"):
                dg.hard_tip = local_shape
            elif part.name.endswith("_link") or part.name.endswith("_blade"):
                dg.tongue = local_shape
            elif "_tip_screw_" in part.name:
                dg.screws.append(local_shape)
            elif part.name.endswith("_pad"):
                dg.thumb_pad = local_shape
        out[digit] = dg
    return out


def build_shell_glove_mesh(
    pose: str = "zero",
    tier: str = "slim",
    step: float = 0.75,
    refine: int = 1,
    digits: tuple[str, ...] = DIGITS,
) -> dict[str, TriangleMesh]:
    """Generate the real marching-cubes outer glove + nail surface from docs/design/slim/shell.py
    and transform each digit's distal region into local DIP/IP coordinates.
    """
    import importlib.util

    shell_path = Path(__file__).resolve().parents[2] / "docs" / "design" / "slim" / "shell.py"
    spec = importlib.util.spec_from_file_location("_hand20_slim_shell", shell_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load shell builder at {shell_path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    h = mod.Hand(pose, tier)
    v, f = mod.surface(h, step)
    v = mod.project(h, mod.relax(v, f, 4), 2)
    for _ in range(refine):
        v, f = mod.subdivide(v, f)
        v = mod.project(h, v, 1)
    g = mod.grad(h, v, 0.12)
    g /= np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-9)
    fields = mod.fields(h, v, f, g)
    v = mod.nails(v, g, fields)

    full_mesh = TriangleMesh(
        vertices=v.astype(np.float64),
        faces=f.astype(np.int32),
        nail_mask=(fields["nail"] <= 0.0),
        source=f"shell.py:{pose}:{tier}:step={step}:refine={refine}",
    )
    return split_glove_mesh_to_digits(full_mesh, h, digits=digits)


def split_glove_mesh_to_digits(
    world_mesh: TriangleMesh,
    shell_hand: Any | None = None,
    *,
    world_from_local_map: dict[str, np.ndarray] | None = None,
    digits: tuple[str, ...] = DIGITS,
) -> dict[str, TriangleMesh]:
    """Transform a world-space connected glove mesh into each digit's local DIP/IP frame
    and clip to its distal bounding volume."""
    out: dict[str, TriangleMesh] = {}
    for digit in digits:
        joint = terminal_joint(digit)
        L3 = float(slim_profile.lengths(digit)[2])
        if world_from_local_map is not None and joint in world_from_local_map:
            T_wl = world_from_local_map[joint]
        elif shell_hand is not None:
            d = shell_hand.d[digit]
            s_dip = float(d.L[0] + d.L[1])
            origin = d.point(s_dip)
            t = d.point(s_dip + 0.3) - d.point(s_dip - 0.3)
            t = t / np.linalg.norm(t)
            x_ax = d.X / np.linalg.norm(d.X)
            z_ax = np.cross(x_ax, t)
            z_ax = z_ax / np.linalg.norm(z_ax)
            T_wl = np.eye(4)
            T_wl[:3, 0] = x_ax
            T_wl[:3, 1] = t
            T_wl[:3, 2] = z_ax
            T_wl[:3, 3] = origin
        else:
            T_wl = slim_profile.frames("neutral")[joint]

        T_lw = np.linalg.inv(T_wl)
        local = world_mesh.transformed(T_lw)
        clipped = local.clip_box((-15.0, 15.0), (-3.0, L3 + 5.0), (-15.0, 15.0))
        out[digit] = clipped
    return out


def load_glove_npz(
    npz_path: Path,
    *,
    world_from_local_map: dict[str, np.ndarray] | None = None,
    digits: tuple[str, ...] = DIGITS,
) -> dict[str, TriangleMesh]:
    """Load a saved shell.py .npz glove mesh (keys v, f, optional nail) into per-digit local frames."""
    data = np.load(npz_path, allow_pickle=False)
    v = np.asarray(data["v"], dtype=np.float64)
    f = np.asarray(data["f"], dtype=np.int32)
    nail_mask = (np.asarray(data["nail"], dtype=float) <= 0.0) if "nail" in data else None
    mesh = TriangleMesh(v, f, nail_mask=nail_mask, source=npz_path.name)
    return split_glove_mesh_to_digits(mesh, world_from_local_map=world_from_local_map, digits=digits)


def load_nails_npz(
    npz_path: Path,
    *,
    world_from_local_map: dict[str, np.ndarray] | None = None,
    digits: tuple[str, ...] = DIGITS,
) -> dict[str, TriangleMesh]:
    """Load per-digit nail meshes from an .npz (keys '{digit}_v', '{digit}_f') into local DIP/IP frames."""
    data = np.load(npz_path, allow_pickle=False)
    out: dict[str, TriangleMesh] = {}
    for digit in digits:
        vk, fk = f"{digit}_v", f"{digit}_f"
        if vk not in data or fk not in data:
            continue
        joint = terminal_joint(digit)
        T_wl = (
            world_from_local_map[joint]
            if world_from_local_map is not None and joint in world_from_local_map
            else slim_profile.frames("neutral")[joint]
        )
        T_lw = np.linalg.inv(T_wl)
        mesh = TriangleMesh(
            vertices=np.asarray(data[vk], dtype=np.float64),
            faces=np.asarray(data[fk], dtype=np.int32),
            nail_mask=np.ones(len(data[vk]), dtype=bool),
            source=f"{npz_path.name}:{digit}",
        )
        out[digit] = mesh.transformed(T_lw)
    return out


def load_from_export_dir(
    export_dir: Path,
    digits: tuple[str, ...] = DIGITS,
) -> dict[str, DigitGeometry]:
    """Load terminal geometry from a frozen HAND20 export directory (manifest.json + assembly.glb / stl / step)."""
    manifest_path = export_dir / "manifest.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(f"Export directory missing manifest.json: {export_dir}")
    manifest = json.loads(manifest_path.read_text())
    wfb = {k: np.asarray(v, dtype=float) for k, v in manifest["world_from_body"].items()}

    glb_path = export_dir / "assembly.glb"
    glb_nodes = load_glb_nodes(glb_path) if glb_path.is_file() else {}
    parts_meta = {p["name"]: p for p in manifest.get("parts", [])}

    out: dict[str, DigitGeometry] = {}
    for digit in digits:
        joint = terminal_joint(digit)
        T_wl = wfb[joint]
        L3 = float(slim_profile.lengths(digit)[2])
        dg = DigitGeometry(
            digit=digit,
            joint=joint,
            L3_mm=L3,
            world_from_local=T_wl,
            provenance={
                "source": f"frozen_export:{export_dir.name}",
                "pose": manifest.get("pose", "unknown"),
                "variant": manifest.get("variant", "unknown"),
                "profile": manifest.get("profile", "unknown"),
                "parts": [],
            },
        )
        # Note: in assembly.glb, each node's vertices are in its link frame (already local for rigid parts on joint!)
        # If a part is on a different link, transform from its link -> world -> joint.
        T_lw = np.linalg.inv(T_wl)
        for name, mesh in glb_nodes.items():
            meta = parts_meta.get(name, {})
            link = meta.get("link", "")
            if link != joint and not name.startswith(f"{joint}_") and f"_{joint}_" not in name:
                continue
            if link in wfb and link != joint:
                mesh = mesh.transformed(T_lw @ wfb[link])
            if name == f"{joint}_tip":
                dg.provenance["parts"].append(name)
                dg.provenance["hard_tip_mesh"] = mesh
            elif name in (f"{joint}_link", f"{joint}_blade"):
                dg.provenance["parts"].append(name)
                dg.provenance["tongue_mesh"] = mesh
            elif name.startswith(f"{joint}_tip_screw_"):
                dg.provenance["parts"].append(name)
                dg.provenance.setdefault("screw_meshes", []).append(mesh)
            elif name == f"{joint}_pad":
                dg.provenance["parts"].append(name)
                dg.provenance["thumb_pad_mesh"] = mesh
            elif name.endswith(f"_{joint}_cup") or name.endswith(f"_{joint}_shell"):
                dg.provenance["parts"].append(name)
                dg.glove_mesh = mesh
            elif name.endswith(f"_{joint}_nail"):
                dg.provenance["parts"].append(name)
                dg.nail_mesh = mesh
        # Also check per-part STEP files if present under step/
        step_dir = export_dir / "step"
        if step_dir.is_dir():
            for suffix, attr in (("_tip.step", "hard_tip"), ("_link.step", "tongue"), ("_blade.step", "tongue")):
                sp = step_dir / f"{joint}{suffix}"
                if sp.is_file():
                    setattr(dg, attr, load_step_shape(sp))
        out[digit] = dg
    return out


# ---- Exact Planar Sectioning -----------------------------------------------


def _chain_segments(segments: list[tuple[np.ndarray, np.ndarray]], tol: float = 1e-3) -> list[np.ndarray]:
    """Chain 2D line segments [(p0, p1), ...] into ordered polylines (K, 2)."""
    if not segments:
        return []
    unused = list(range(len(segments)))
    chains: list[np.ndarray] = []
    # Spatial adjacency via rounded endpoints
    def key(pt: np.ndarray) -> tuple[int, int]:
        return (int(round(pt[0] / tol)), int(round(pt[1] / tol)))

    adj: dict[tuple[int, int], list[tuple[int, int]]] = {}
    for i, (a, b) in enumerate(segments):
        adj.setdefault(key(a), []).append((i, 0))
        adj.setdefault(key(b), []).append((i, 1))

    visited = [False] * len(segments)
    for start_idx in unused:
        if visited[start_idx]:
            continue
        visited[start_idx] = True
        a, b = segments[start_idx]
        pts = [a, b]
        # Extend forward
        while True:
            k = key(pts[-1])
            nxt = None
            for seg_i, end_i in adj.get(k, ()):
                if not visited[seg_i]:
                    nxt = (seg_i, end_i)
                    break
            if nxt is None:
                break
            seg_i, end_i = nxt
            visited[seg_i] = True
            sa, sb = segments[seg_i]
            pts.append(sb if end_i == 0 else sa)
        # Extend backward
        while True:
            k = key(pts[0])
            nxt = None
            for seg_i, end_i in adj.get(k, ()):
                if not visited[seg_i]:
                    nxt = (seg_i, end_i)
                    break
            if nxt is None:
                break
            seg_i, end_i = nxt
            visited[seg_i] = True
            sa, sb = segments[seg_i]
            pts.insert(0, sb if end_i == 0 else sa)
        chains.append(np.asarray(pts, dtype=float))
    return chains


def _chain_polylines(polylines: list[np.ndarray], tol: float = 0.05) -> list[np.ndarray]:
    """Merge discretized B-rep edge polylines into continuous loops/chains."""
    if not polylines:
        return []
    remaining = [np.asarray(p, dtype=float) for p in polylines if len(p) >= 2]
    merged: list[np.ndarray] = []
    while remaining:
        cur = remaining.pop(0)
        changed = True
        while changed:
            changed = False
            for i, cand in enumerate(remaining):
                if np.linalg.norm(cur[-1] - cand[0]) <= tol:
                    cur = np.vstack([cur, cand[1:]])
                elif np.linalg.norm(cur[-1] - cand[-1]) <= tol:
                    cur = np.vstack([cur, cand[-2::-1]])
                elif np.linalg.norm(cur[0] - cand[-1]) <= tol:
                    cur = np.vstack([cand[:-1], cur])
                elif np.linalg.norm(cur[0] - cand[0]) <= tol:
                    cur = np.vstack([cand[:0:-1], cur])
                else:
                    continue
                remaining.pop(i)
                changed = True
                break
        merged.append(cur)
    return merged


def _polygon_area(pts: np.ndarray) -> float:
    if len(pts) < 3:
        return 0.0
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * float(np.abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def slice_shape_yz(shape: cq.Shape, x0: float = 0.0, deflection: float = 0.02) -> list[np.ndarray]:
    """Exact OCCT B-rep intersection of `shape` with the plane X = x0.

    Returns list of 2D polylines in (Y, Z) mm, sorted largest-area first.
    """
    limit_occt()
    pln = gp_Pln(gp_Pnt(float(x0), 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0))
    sec = BRepAlgoAPI_Section(shape.wrapped, pln, False)
    sec.Approximation(True)
    sec.Build()
    if not sec.IsDone():
        return []
    res = sec.Shape()
    exp = TopExp_Explorer(res, TopAbs_EDGE)
    edge_polys: list[np.ndarray] = []
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        adaptor = BRepAdaptor_Curve(edge)
        disc = GCPnts_UniformDeflection(adaptor, deflection)
        if disc.IsDone() and disc.NbPoints() >= 2:
            pts = []
            for idx in range(1, disc.NbPoints() + 1):
                p = disc.Value(idx)
                pts.append((p.Y(), p.Z()))
            edge_polys.append(np.asarray(pts, dtype=float))
        exp.Next()
    loops = _chain_polylines(edge_polys, tol=0.05)
    loops.sort(key=_polygon_area, reverse=True)
    return loops


def _split_open_mouth_pocket(loop: np.ndarray) -> tuple[np.ndarray, np.ndarray | None]:
    """Split a single closed X=0 hard-tip section loop that has an open proximal pocket
    mouth at Y = y_min into (exterior_chain, interior_pocket_chain).

    On a tip with an open proximal mouth, the closed section visits Y ~= y_min twice
    (at the dorsal collar and palmar collar) and dips inward into +Y between them to form
    the tongue pocket. Splitting at the two outermost mouth vertices cleanly separates the
    exterior silhouette from the internal pocket cavity.
    """
    if len(loop) < 8:
        return loop, None
    # Remove duplicate closing point if present
    pts = loop[:-1] if np.linalg.norm(loop[0] - loop[-1]) < 1e-4 else loop
    n = len(pts)
    y_min = float(pts[:, 0].min())
    y_max = float(pts[:, 0].max())
    if y_max - y_min < 2.0:
        return loop, None

    at_mouth = np.nonzero(pts[:, 0] <= y_min + 0.12)[0]
    if len(at_mouth) < 2:
        return loop, None

    # Find outermost dorsal and palmar mouth vertices
    i_dor = int(at_mouth[np.argmax(pts[at_mouth, 1])])
    i_pal = int(at_mouth[np.argmin(pts[at_mouth, 1])])
    if i_dor == i_pal:
        return loop, None

    # Walk the cyclic loop in both directions between i_dor and i_pal
    def slice_cyc(start: int, end: int) -> np.ndarray:
        if start <= end:
            return pts[start : end + 1]
        return np.vstack([pts[start:], pts[: end + 1]])

    chain_a = slice_cyc(i_dor, i_pal)
    chain_b = slice_cyc(i_pal, i_dor)

    # Whichever chain reaches y_max is the exterior silhouette; the other is the pocket/mouth
    if float(chain_a[:, 0].max()) >= float(chain_b[:, 0].max()):
        ext, inner = chain_a, chain_b
    else:
        ext, inner = chain_b, chain_a

    # Only classify `inner` as an internal pocket if it actually recesses into +Y (> 1.5 mm)
    if float(inner[:, 0].max()) > y_min + 1.5:
        return ext, inner
    return loop, None


def classify_section_loops(
    loops: list[np.ndarray], *, split_open_mouth: bool = False
) -> tuple[list[np.ndarray], list[np.ndarray]]:
    """Separate exterior boundary loop(s) from interior cavity/pocket loops.

    A loop whose bounding box lies strictly inside a larger loop is classified as an
    interior physical intersection (closed cavity/hole). When `split_open_mouth=True`,
    an open-mouth proximal pocket connected to the outer loop is also split out.
    """
    if not loops:
        return [], []
    ordered = sorted(loops, key=_polygon_area, reverse=True)
    outer = ordered[0]
    exterior: list[np.ndarray] = []
    interior: list[np.ndarray] = []

    if split_open_mouth:
        ext_c, int_c = _split_open_mouth_pocket(outer)
        exterior.append(ext_c)
        if int_c is not None:
            interior.append(int_c)
    else:
        exterior.append(outer)

    outer_bb = (
        outer[:, 0].min(),
        outer[:, 0].max(),
        outer[:, 1].min(),
        outer[:, 1].max(),
    )
    for lp in ordered[1:]:
        bb = (lp[:, 0].min(), lp[:, 0].max(), lp[:, 1].min(), lp[:, 1].max())
        inside_outer = (
            bb[0] >= outer_bb[0] - 0.15
            and bb[1] <= outer_bb[1] + 0.15
            and bb[2] >= outer_bb[2] - 0.15
            and bb[3] <= outer_bb[3] + 0.15
        )
        if inside_outer:
            interior.append(lp)
        else:
            exterior.append(lp)
    return exterior, interior


def slice_mesh_yz(
    mesh: TriangleMesh, x0: float = 0.0
) -> tuple[list[np.ndarray], np.ndarray]:
    """Exact triangle-plane intersection of `mesh` with X = x0.

    Returns (polylines [(K,2) in (Y,Z)], nail_points (M,2) in (Y,Z) where nail_mask is True).
    """
    if len(mesh.faces) == 0:
        return [], np.zeros((0, 2), float)
    v = mesh.vertices
    f = mesh.faces
    dx = v[:, 0] - float(x0)
    # Perturb exact-zero vertices microscopically to avoid degenerate double edges
    dx = np.where(dx == 0.0, 1e-9, dx)
    d0, d1, d2 = dx[f[:, 0]], dx[f[:, 1]], dx[f[:, 2]]
    s0, s1, s2 = d0 > 0, d1 > 0, d2 > 0
    cross = ~((s0 == s1) & (s1 == s2))
    idx_f = np.nonzero(cross)[0]
    if len(idx_f) == 0:
        return [], np.zeros((0, 2), float)

    segments: list[tuple[np.ndarray, np.ndarray]] = []
    nail_pts: list[np.ndarray] = []
    nm = mesh.nail_mask

    for fi in idx_f:
        tri = f[fi]
        pts_hit = []
        nail_hit = []
        for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            da, db = dx[a], dx[b]
            if (da > 0) != (db > 0):
                t = da / (da - db)
                p = v[a] + t * (v[b] - v[a])
                pts_hit.append(np.array([p[1], p[2]], dtype=float))
                if nm is not None:
                    nail_hit.append(bool(nm[a]) or bool(nm[b]))
        if len(pts_hit) == 2:
            if np.linalg.norm(pts_hit[1] - pts_hit[0]) > 1e-7:
                segments.append((pts_hit[0], pts_hit[1]))
            if nm is not None and any(nail_hit):
                nail_pts.append(0.5 * (pts_hit[0] + pts_hit[1]))

    chains = _chain_segments(segments, tol=2e-3)
    chains.sort(key=lambda c: len(c), reverse=True)
    nail_arr = np.asarray(nail_pts, dtype=float) if nail_pts else np.zeros((0, 2), float)
    if len(nail_arr) > 0:
        nail_arr = nail_arr[np.argsort(nail_arr[:, 0])]
    return chains, nail_arr


def extract_envelope_yz(
    loops: list[np.ndarray], y_grid: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Evaluate exact upper (z_dorsal) and lower (z_palmar) envelope of 2D (Y, Z) polylines at y_grid."""
    y_q = np.asarray(y_grid, dtype=float)
    z_hi = np.full_like(y_q, np.nan)
    z_lo = np.full_like(y_q, np.nan)
    if not loops:
        return z_hi, z_lo

    segs_y0, segs_y1, segs_z0, segs_z1 = [], [], [], []
    for lp in loops:
        if len(lp) < 2:
            continue
        segs_y0.append(lp[:-1, 0])
        segs_y1.append(lp[1:, 0])
        segs_z0.append(lp[:-1, 1])
        segs_z1.append(lp[1:, 1])
    if not segs_y0:
        return z_hi, z_lo
    y0 = np.concatenate(segs_y0)
    y1 = np.concatenate(segs_y1)
    z0 = np.concatenate(segs_z0)
    z1 = np.concatenate(segs_z1)
    ylo = np.minimum(y0, y1)
    yhi = np.maximum(y0, y1)
    dy = y1 - y0

    for i, yv in enumerate(y_q):
        mask = (ylo <= yv) & (yhi >= yv) & (np.abs(dy) > 1e-9)
        if not mask.any():
            continue
        t = (yv - y0[mask]) / dy[mask]
        zv = z0[mask] + t * (z1[mask] - z0[mask])
        z_hi[i] = float(np.max(zv))
        z_lo[i] = float(np.min(zv))
    return z_hi, z_lo


def extract_plan_envelope_yx(
    mesh: TriangleMesh, y_grid: np.ndarray, *, z_min: float | None = None
) -> tuple[np.ndarray, np.ndarray]:
    """Compute exact orthographic dorsal plan lateral envelope (x_min(Y), x_max(Y))
    by intersecting all mesh triangles with transverse planes Y = y_q."""
    y_q = np.asarray(y_grid, dtype=float)
    x_min = np.full_like(y_q, np.nan)
    x_max = np.full_like(y_q, np.nan)
    if len(mesh.faces) == 0:
        return x_min, x_max

    v = mesh.vertices
    f = mesh.faces
    vy = v[f, 1]  # (M, 3)
    vx = v[f, 0]
    vz = v[f, 2]
    f_ylo = vy.min(axis=1)
    f_yhi = vy.max(axis=1)
    if z_min is not None:
        z_ok = vz.max(axis=1) >= z_min
    else:
        z_ok = np.ones(len(f), dtype=bool)

    for i, yv in enumerate(y_q):
        cand = np.nonzero(z_ok & (f_ylo <= yv) & (f_yhi >= yv))[0]
        if len(cand) == 0:
            continue
        xs = []
        for fi in cand:
            ty = vy[fi]
            tx = vx[fi]
            tz = vz[fi]
            for a, b in ((0, 1), (1, 2), (2, 0)):
                da, db = ty[a] - yv, ty[b] - yv
                if (da <= 0 <= db) or (db <= 0 <= da):
                    denom = da - db
                    if abs(denom) < 1e-12:
                        if z_min is None or tz[a] >= z_min:
                            xs.append(tx[a])
                    else:
                        t = da / denom
                        if z_min is None or (tz[a] + t * (tz[b] - tz[a])) >= z_min:
                            xs.append(tx[a] + t * (tx[b] - tx[a]))
        if xs:
            x_min[i] = float(min(xs))
            x_max[i] = float(max(xs))
    return x_min, x_max


# ---- True 3D Distances, Wall Thickness & Printability ----------------------


def min_distance_3d_shapes(a: cq.Shape, b: cq.Shape) -> dict[str, Any]:
    """Exact 3D minimum distance between two OCCT B-rep shapes via BRepExtrema_DistShapeShape."""
    limit_occt()
    q = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    if not q.IsDone() or q.NbSolution() == 0:
        return {"distance_mm": float("nan"), "point_a_mm": None, "point_b_mm": None}
    pa = q.PointOnShape1(1).Coord()
    pb = q.PointOnShape2(1).Coord()
    return {
        "distance_mm": float(q.Value()),
        "point_a_mm": [round(float(c), 4) for c in pa],
        "point_b_mm": [round(float(c), 4) for c in pb],
    }


def _ray_hits_mesh_within(
    origins: np.ndarray,
    dirs: np.ndarray,
    v0: np.ndarray,
    e1: np.ndarray,
    e2: np.ndarray,
    tri_bb_min: np.ndarray,
    tri_bb_max: np.ndarray,
    max_dist: float = 12.0,
) -> np.ndarray:
    """Moller-Trumbore ray-triangle hit test (returns bool per ray for hit in (0.05, max_dist))."""
    n_rays = len(origins)
    hits = np.zeros(n_rays, dtype=bool)
    eps = 1e-7
    for i in range(n_rays):
        o = origins[i]
        d = dirs[i]
        # Ray AABB quick reject against segment [o, o + max_dist * d]
        p_end = o + max_dist * d
        r_min = np.minimum(o, p_end) - 1e-4
        r_max = np.maximum(o, p_end) + 1e-4
        cand = np.nonzero(
            (tri_bb_max[:, 0] >= r_min[0])
            & (tri_bb_min[:, 0] <= r_max[0])
            & (tri_bb_max[:, 1] >= r_min[1])
            & (tri_bb_min[:, 1] <= r_max[1])
            & (tri_bb_max[:, 2] >= r_min[2])
            & (tri_bb_min[:, 2] <= r_max[2])
        )[0]
        if len(cand) == 0:
            continue
        ce1 = e1[cand]
        ce2 = e2[cand]
        cv0 = v0[cand]
        h = np.cross(d, ce2)
        a = np.einsum("ij,ij->i", ce1, h)
        valid = np.abs(a) > eps
        if not valid.any():
            continue
        f_inv = 1.0 / a[valid]
        s = o - cv0[valid]
        u = f_inv * np.einsum("ij,ij->i", s, h[valid])
        ok = (u >= 0.0) & (u <= 1.0)
        if not ok.any():
            continue
        q = np.cross(s[ok], ce1[valid][ok])
        v = f_inv[ok] * (q @ d)
        ok2 = (v >= 0.0) & (u[ok] + v <= 1.0)
        if not ok2.any():
            continue
        t = f_inv[ok][ok2] * np.einsum("ij,ij->i", ce2[valid][ok][ok2], q[ok2])
        if np.any((t > 0.05) & (t < max_dist)):
            hits[i] = True
    return hits


def measure_hard_tip_wall_3d(
    hard_tip: cq.Shape,
    tongue: cq.Shape | None,
    L3_mm: float,
    digit: str,
) -> dict[str, Any]:
    """Measure true 3D local wall thickness of the printed hard tip around its internal
    tongue pocket, 46-degree roof, and screw bores (NOT just Z-only!).

    Classifies triangles on the tessellated hard_tip into internal cavity faces vs
    exterior faces via outward-normal self-intersection raycasting, then computes
    true 3D Euclidean distance from internal cavity samples to the exterior surface.
    """
    mesh = tessellate_shape(hard_tip, tolerance=0.06, angular=0.18)
    v = mesh.vertices
    f = mesh.faces
    if len(f) == 0:
        return {"error": "empty hard_tip tessellation"}

    v0 = v[f[:, 0]]
    v1 = v[f[:, 1]]
    v2 = v[f[:, 2]]
    centers = (v0 + v1 + v2) / 3.0
    e1 = v1 - v0
    e2 = v2 - v0
    normals = np.cross(e1, e2)
    areas = 0.5 * np.linalg.norm(normals, axis=1)
    normals = normals / np.maximum(2.0 * areas[:, None], 1e-12)

    tri_bb_min = np.minimum(np.minimum(v0, v1), v2)
    tri_bb_max = np.maximum(np.maximum(v0, v1), v2)

    # Identify internal cavity triangles: outward normal hits another triangle of hard_tip
    # within 10 mm. Exclude the shallow proximal skin-retention groove (Y in [12.7, 13.8],
    # near exterior perimeter).
    is_internal = _ray_hits_mesh_within(
        centers + 0.03 * normals,
        normals,
        v0,
        e1,
        e2,
        tri_bb_min,
        tri_bb_max,
        max_dist=10.0,
    )
    # Exclude proximal perimeter groove on fingers (|X|>5.8 or |Z|>4.6 near Y=12.8..13.7)
    if digit != "thumb":
        prox_groove = (
            (centers[:, 1] >= 12.6)
            & (centers[:, 1] <= 13.85)
            & ((np.abs(centers[:, 0]) > 5.7) | (np.abs(centers[:, 2]) > 4.5))
        )
        is_internal = is_internal & (~prox_groove)

    # Exclude the flat open mouth at Y = y_min and any internal screw-bore/pocket walls
    # from exterior wall targets. True exterior skin faces point away from the centerline
    # (0, y, 0) or distally (+Y) at the nose; screw bores sit near the fastener axes.
    y_min = float(v[:, 1].min())
    is_mouth = (centers[:, 1] <= y_min + 0.15) & (normals[:, 1] < -0.95)
    # Exclude downward/inward-facing screw bores & counterbores from exterior skin targets
    if digit == "thumb":
        screw_xy = ((-2.4, 17.0), (3.2, 17.0))
        screw_r = 2.35
    else:
        sy = float(slim_links._tip_screw_y(L3_mm))
        screw_xy = ((-slim_links.TIP_SCREW_X, sy), (slim_links.TIP_SCREW_X, sy))
        screw_r = 1.65
    in_screw_bore = np.zeros(len(centers), dtype=bool)
    for sx, sy_c in screw_xy:
        # Triangles inside screw bore / counterbore radius whose normal is mostly horizontal
        # or facing inward toward the screw axis (not the top exterior dorsal surface)
        d_xy = np.hypot(centers[:, 0] - sx, centers[:, 1] - sy_c)
        in_screw_bore |= (d_xy <= screw_r) & (normals[:, 2] < 0.75)
    # Also exclude any interior pocket cavity faces whose radial XZ dot product is negative
    radial_xz = centers[:, 0] * normals[:, 0] + centers[:, 2] * normals[:, 2]
    inward_cavity = (radial_xz < -0.15) & (centers[:, 1] < float(v[:, 1].max()) - 1.5)
    is_exterior = (~is_internal) & (~is_mouth) & (~in_screw_bore) & (~inward_cavity)

    if not is_internal.any() or not is_exterior.any():
        return {"error": "could not separate internal cavity from exterior faces"}

    # Dense sample points on exterior triangles (vertices + centers + edge midpoints)
    ext_f = f[is_exterior]
    ext_pts = np.vstack(
        [
            v[ext_f[:, 0]],
            v[ext_f[:, 1]],
            v[ext_f[:, 2]],
            centers[is_exterior],
            0.5 * (v[ext_f[:, 0]] + v[ext_f[:, 1]]),
            0.5 * (v[ext_f[:, 1]] + v[ext_f[:, 2]]),
            0.5 * (v[ext_f[:, 2]] + v[ext_f[:, 0]]),
        ]
    )
    ext_tree = cKDTree(ext_pts)

    int_centers = centers[is_internal]
    int_normals = normals[is_internal]
    # Keep only pocket/slot interior (exclude upper screw counterbore opening near exterior dorsal)
    # Screw counterbore rim meets exterior at z_dorsal -> zero distance right at the hole lip;
    # separate tongue-pocket faces from screw-hole faces cleanly.
    if digit == "thumb":
        pocket_y_end = 20.0
        roof_y_end = 20.4
        in_pocket = (
            (int_centers[:, 1] >= y_min + 0.35)
            & (int_centers[:, 1] <= roof_y_end + 0.25)
            & (int_centers[:, 2] >= -3.2)
            & (int_centers[:, 2] <= 1.2)
        )
    else:
        _, _, _, tongue_end = slim_links._tip_sizes(L3_mm)
        h = slim_links.TONGUE_Z + slim_links.SLIDE
        pocket_y_end = tongue_end + slim_links.SLIDE
        roof_y_end = pocket_y_end + h * math.tan(math.radians(46.0))
        # Pocket faces sit within Z in [-h - 0.1, +h + 0.1] and Y in [TIP_START+0.35, roof_y_end+0.15]
        in_pocket = (
            (int_centers[:, 1] >= y_min + 0.35)
            & (int_centers[:, 1] <= roof_y_end + 0.15)
            & (int_centers[:, 2] >= -(h + 0.15))
            & (int_centers[:, 2] <= (h + 0.15))
        )

    def _zone_min(mask: np.ndarray) -> dict[str, Any] | None:
        if not mask.any():
            return None
        pts = int_centers[mask]
        dists, _ = ext_tree.query(pts)
        idx = int(np.argmin(dists))
        return {
            "min_3d_mm": round(float(dists[idx]), 4),
            "at_xyz_mm": [round(float(c), 3) for c in pts[idx]],
        }

    palmar_pocket = in_pocket & (int_centers[:, 2] <= 0.05) & (int_normals[:, 2] > -0.2)
    palmar_under_tongue = palmar_pocket & (int_centers[:, 1] <= pocket_y_end + 0.05)
    palmar_under_roof = (
        in_pocket
        & (int_centers[:, 1] > pocket_y_end + 0.05)
        & (int_centers[:, 1] <= roof_y_end + 0.15)
        & (int_centers[:, 2] <= 0.15)
    )
    dorsal_pocket = in_pocket & (int_centers[:, 2] >= 0.05)
    lateral_pocket = in_pocket & (np.abs(int_normals[:, 0]) > 0.7)

    result: dict[str, Any] = {
        "method": "true_3d_euclidean_cavity_to_exterior",
        "pocket_y_end_mm": round(float(pocket_y_end), 3),
        "roof_y_end_mm": round(float(roof_y_end), 3),
        "overall_pocket_min_3d": _zone_min(in_pocket),
        "palmar_under_tongue_3d": _zone_min(palmar_under_tongue),
        "palmar_under_roof_3d": _zone_min(palmar_under_roof),
        "dorsal_above_pocket_3d": _zone_min(dorsal_pocket),
        "lateral_pocket_wall_3d": _zone_min(lateral_pocket),
    }

    if tongue is not None:
        result["tongue_to_hard_tip_3d"] = min_distance_3d_shapes(tongue, hard_tip)
    return result


def check_printability(hard_tip: cq.Shape, print_up: tuple[float, float, float] = (0.0, 1.0, 0.0)) -> dict[str, Any]:
    """Check downward-facing overhangs and undercuts along the print build direction (+Y)."""
    mesh = tessellate_shape(hard_tip, tolerance=0.08, angular=0.2)
    v, f = mesh.vertices, mesh.faces
    if len(f) == 0:
        return {"printable_ok": False, "error": "empty tessellation"}
    up = np.asarray(print_up, dtype=float)
    up = up / np.linalg.norm(up)
    v0, v1, v2 = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    centers = (v0 + v1 + v2) / 3.0
    n = np.cross(v1 - v0, v2 - v0)
    areas = 0.5 * np.linalg.norm(n, axis=1)
    n = n / np.maximum(2.0 * areas[:, None], 1e-12)

    proj = centers @ up
    bed_min = float((v @ up).min())
    # Ignore flat bed contact face (within 0.15 mm of bed) and tiny fillet slivers (< 0.02 mm^2)
    above_bed = (proj > bed_min + 0.20) & (areas > 0.02)
    ndot = n @ up  # negative means downward-facing overhang
    down = above_bed & (ndot < -1e-4)
    if not down.any():
        return {
            "print_up_local": list(print_up),
            "max_overhang_from_vertical_deg": 0.0,
            "severe_overhang_area_mm2": 0.0,
            "has_undercut_over_55deg": False,
        }
    # Angle from vertical (0 deg = vertical wall, 45 deg = 45 deg chamfer, 90 deg = horizontal ceiling)
    overhang_deg = np.degrees(np.arcsin(np.clip(-ndot[down], 0.0, 1.0)))
    worst_i = int(np.argmax(overhang_deg))
    down_centers = centers[down]
    down_areas = areas[down]
    severe_mask = overhang_deg > 55.0
    return {
        "print_up_local": list(print_up),
        "max_overhang_from_vertical_deg": round(float(overhang_deg[worst_i]), 2),
        "worst_overhang_xyz_mm": [round(float(c), 3) for c in down_centers[worst_i]],
        "overhang_over_50deg_area_mm2": round(float(down_areas[overhang_deg > 50.0].sum()), 3),
        "severe_overhang_over_55deg_area_mm2": round(float(down_areas[severe_mask].sum()), 3),
        "has_undercut_over_55deg": bool(down_areas[severe_mask].sum() > 0.5),
    }


def measure_cover_clearance_3d(
    hard_tip: cq.Shape,
    glove_mesh: TriangleMesh,
    *,
    y_min_cut: float = 12.6,
) -> dict[str, Any]:
    """Compute true 3D signed distance from the hard tip exterior to the connected outer glove mesh.

    Positive = hard tip lies inside the outer glove (mm of glove/cover wall).
    Negative = hard tip pokes OUT through the outer glove (interference/violation).
    """
    if len(glove_mesh.faces) == 0:
        return {"error": "empty glove mesh"}
    tip_mesh = tessellate_shape(hard_tip, tolerance=0.08, angular=0.2)
    if len(tip_mesh.faces) == 0:
        return {"error": "empty hard_tip mesh"}

    # Sample hard tip vertices & face centers distal of collar mouth
    v_tip = tip_mesh.vertices
    c_tip = v_tip[tip_mesh.faces].mean(axis=1)
    pts = np.vstack([v_tip, c_tip])
    pts = pts[pts[:, 1] >= y_min_cut]
    if len(pts) == 0:
        return {"error": "no hard_tip points distal of collar"}

    # Dense glove surface samples with outward normals
    gv = glove_mesh.vertices
    gf = glove_mesh.faces
    gvn = glove_mesh.vertex_normals()
    gfc = gv[gf].mean(axis=1)
    gfn = glove_mesh.face_normals()
    # Ensure outward orientation (normals point away from digit centerline (0, y, 0))
    radial = gfc.copy()
    radial[:, 1] = 0.0
    if float(np.median(np.einsum("ij,ij->i", radial, gfn))) < 0.0:
        gvn = -gvn
        gfn = -gfn
    g_pts = np.vstack([gv, gfc])
    g_nrm = np.vstack([gvn, gfn])

    tree = cKDTree(g_pts)
    dists, idx = tree.query(pts)
    # Vector from nearest glove point to hard-tip point:
    # if dot(p_tip - p_glove, n_outward) < 0 -> tip is INSIDE glove (+clearance)
    # if dot(p_tip - p_glove, n_outward) > 0 -> tip is OUTSIDE glove (-poke-through)
    diff = pts - g_pts[idx]
    dot = np.einsum("ij,ij->i", diff, g_nrm[idx])
    signed = np.where(dot <= 0.0, dists, -dists)

    i_min = int(np.argmin(signed))
    palmar_mask = pts[:, 2] < 0.0
    dorsal_mask = pts[:, 2] >= 0.0

    def _stat(mask: np.ndarray) -> dict[str, Any] | None:
        if not mask.any():
            return None
        s = signed[mask]
        p = pts[mask]
        k = int(np.argmin(s))
        return {
            "min_signed_3d_mm": round(float(s[k]), 4),
            "at_xyz_mm": [round(float(c), 3) for c in p[k]],
        }

    return {
        "method": "true_3d_signed_hard_tip_to_glove_mesh",
        "min_signed_3d_mm": round(float(signed[i_min]), 4),
        "worst_xyz_mm": [round(float(c), 3) for c in pts[i_min]],
        "poke_through": bool(signed[i_min] < 0.0),
        "poke_through_max_mm": round(float(max(0.0, -signed[i_min])), 4),
        "palmar_min_3d": _stat(palmar_mask),
        "dorsal_min_3d": _stat(dorsal_mask),
    }


def build_synthetic_approved_meshes(
    target: Any,
    n_y: int = 120,
    n_phi: int = 72,
) -> tuple[TriangleMesh, cq.Shape]:
    """Construct an exact 3D synthetic glove mesh (with nail_mask) and hard-tip loft
    directly from the frozen ApprovedTarget curves, for zero/tiny-error reference testing.
    """
    # 1) Outer glove mesh from outer_y, outer_z_dorsal, outer_z_palmar, outer_half_width
    y_vals = np.linspace(0.0, float(target.outer_y[-1]), n_y)
    # Exclude exact tip singularity from ring, close with apex vertex
    y_rings = y_vals[:-1]
    zd, zp = target.eval_outer(y_rings)
    hw = target.eval_outer_half_width(y_rings)
    zc = 0.5 * (zd + zp)
    dz = 0.5 * (zd - zp)

    phi = np.linspace(0.0, 2.0 * np.pi, n_phi, endpoint=False)
    c_phi, s_phi = np.cos(phi), np.sin(phi)
    exp = np.where(s_phi > 0.0, 2.18, 2.05)
    ux = np.sign(c_phi) * (np.abs(c_phi) ** (2.0 / exp))
    uz = np.sign(s_phi) * (np.abs(s_phi) ** (2.0 / exp))

    ny_min = float(target.constants["nail_y_range_mm"][0])
    ny_max = float(target.constants["nail_y_range_mm"][1])
    proud = float(target.constants["nail_proud_mm"])
    phi_deg = np.degrees(phi)
    in_wrap = (phi_deg >= 31.0) & (phi_deg <= 149.0)

    verts_list = []
    nail_flags = []
    for i, yv in enumerate(y_rings):
        xs = hw[i] * ux
        zs = zc[i] + dz[i] * uz
        is_nail = in_wrap & (yv >= ny_min) & (yv <= ny_max)
        # Apply +0.14 mm nail proudness ONLY on the nail dorsal arc (matches approved curve!)
        zs = np.where(is_nail, zs + proud, zs)
        ring = np.column_stack([xs, np.full(n_phi, yv), zs])
        verts_list.append(ring)
        nail_flags.append(is_nail)

    # Add distal apex vertex and proximal cap center
    apex_pt = np.array([[0.0, float(target.outer_y[-1]), float(target.outer_z_dorsal[-1])]])
    prox_pt = np.array([[0.0, 0.0, 0.5 * (float(target.outer_z_dorsal[0]) + float(target.outer_z_palmar[0]))]])
    verts = np.vstack([*verts_list, apex_pt, prox_pt])
    nail_mask = np.concatenate([*nail_flags, np.array([False, False])])

    faces = []
    n_rings = len(y_rings)
    for r in range(n_rings - 1):
        b0 = r * n_phi
        b1 = (r + 1) * n_phi
        for j in range(n_phi):
            jn = (j + 1) % n_phi
            # Outward-facing CCW winding when viewed from outside (+X/+Z/+Y)
            faces.append((b0 + j, b1 + jn, b0 + jn))
            faces.append((b0 + j, b1 + j, b1 + jn))
    apex_idx = n_rings * n_phi
    prox_idx = apex_idx + 1
    last_base = (n_rings - 1) * n_phi
    for j in range(n_phi):
        jn = (j + 1) % n_phi
        faces.append((last_base + j, apex_idx, last_base + jn))
        faces.append((0 + jn, prox_idx, 0 + j))

    glove_mesh = TriangleMesh(
        vertices=verts,
        faces=np.asarray(faces, dtype=np.int32),
        nail_mask=nail_mask,
        source="synthetic_approved_reference",
    )

    # 2) Hard tip synthetic B-rep solid from hard_y, hard_z_dorsal, hard_z_palmar
    limit_occt()
    hy_st = np.linspace(float(target.hard_y[0]), float(target.hard_y[-1]) - 0.05, 18)
    hzd, hzp = target.eval_hard(hy_st)
    hw_h = np.maximum(0.4, target.eval_outer_half_width(hy_st) - 1.5)
    wires = []
    for yv, zd_v, zp_v, w_v in zip(hy_st, hzd, hzp, hw_h):
        zc_v = 0.5 * (zd_v + zp_v)
        dz_v = max(0.15, 0.5 * (zd_v - zp_v))
        pts = [
            cq.Vector(float(w_v * np.cos(a)), float(yv), float(zc_v + dz_v * np.sin(a)))
            for a in np.linspace(0.0, 2.0 * np.pi, 32, endpoint=False)
        ]
        wires.append(cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)]))
    hard_solid = cq.Solid.makeLoft(wires, ruled=False)
    return glove_mesh, hard_solid
