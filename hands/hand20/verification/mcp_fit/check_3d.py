"""Stage 2: Real 3D mesh & BRep/STEP solid clearance audit for the 5 MCP crossings.

Measures exact 3D jacket-surface gaps (d_3d_centerline_to_solid - R_wire, R_wire = 0.315 mm)
for converged no-phantom MCP wire equilibria (and +-0.10 mm trim variants) against:
  1. Frozen 412-part mechanism STLs (excluding loom_*), grouped into own-digit metal/cheeks,
     palm & electronics, neighbor-digit metal, and own motor/seat contacts.
  2. Provisional base154 Plate covers (slim.mechanical.build()), via 3D FCL mesh BVH plus
     exact OCP BRepExtrema_DistShapeShape cross-check on critical cases.
  3. All other wire bundles (3D jacket-to-jacket gap = d_center - OD) across single-joint
     sweeps and full multi-joint named/staged poses (neutral, hero, rest, fist, pinch_*).
  4. Frozen Pearl (organic_skin) and Seam (balanced_glove) 3D meshes at neutral and hero,
     including local -X inner-wall probing behind each MCP motor back.

No host paths are written into output JSON.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import time

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ[_v] = "1"

import cadquery as cq
import fcl
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import trimesh

from handcad.core import place
from slim import mechanical, profile as P
from slim.wiring import check as wcheck, routes, shapes as wshapes

from .solve_mcps import MCP_CROSSINGS, FINGER_PROBE, THUMB_PROBE

WIRE_R = routes.OD / 2.0  # 0.315 mm
NAMED_POSES_CHECK = (
    "neutral", "hero", "rest", "fist",
    "pinch_index", "pinch_middle", "pinch_ring", "pinch_little",
)


def _mesh_to_bvh(verts: np.ndarray, faces: np.ndarray) -> fcl.BVHModel:
    m = fcl.BVHModel()
    m.beginModel(len(faces), len(verts))
    m.addSubModel(np.ascontiguousarray(verts, dtype=np.float64), np.ascontiguousarray(faces, dtype=np.int32))
    m.endModel()
    return m


def _shape_to_bvh(shape, tol: float = 0.03) -> tuple[fcl.BVHModel, np.ndarray, np.ndarray]:
    verts, tris = shape.tessellate(tol)
    V = np.array([(v.x, v.y, v.z) for v in verts], dtype=np.float64)
    F = np.array(tris, dtype=np.int32)
    return _mesh_to_bvh(V, F), V.min(axis=0), V.max(axis=0)


def _wire_centerline_bvh(x_world: np.ndarray, eps: float = 1e-4) -> fcl.BVHModel:
    """Build an exact continuous-polyline FCL BVH (1e-4 mm degenerate ribbon) for 4 wire centerlines."""
    verts = []
    faces = []
    idx = 0
    for w in range(x_world.shape[0]):
        pts = x_world[w]
        for i in range(len(pts) - 1):
            p0, p1 = pts[i], pts[i + 1]
            d = p1 - p0
            # Pick a tiny perpendicular offset so triangles are non-degenerate
            if abs(d[0]) < 0.9 * np.linalg.norm(d):
                u = np.cross(d, (1.0, 0.0, 0.0))
            else:
                u = np.cross(d, (0.0, 1.0, 0.0))
            nu = np.linalg.norm(u)
            u = (u / nu * eps) if nu > 1e-12 else np.array([eps, 0.0, 0.0])
            verts.extend([p0, p1, p0 + u])
            faces.append([idx, idx + 1, idx + 2])
            idx += 3
    return _mesh_to_bvh(np.asarray(verts, dtype=np.float64), np.asarray(faces, dtype=np.int32))


def _aabb_transformed(lo: np.ndarray, hi: np.ndarray, T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    corners = np.array([
        [lo[0], lo[1], lo[2]], [lo[0], lo[1], hi[2]],
        [lo[0], hi[1], lo[2]], [lo[0], hi[1], hi[2]],
        [hi[0], lo[1], lo[2]], [hi[0], lo[1], hi[2]],
        [hi[0], hi[1], lo[2]], [hi[0], hi[1], hi[2]],
    ], dtype=np.float64)
    w = corners @ T[:3, :3].T + T[:3, 3]
    return w.min(axis=0), w.max(axis=0)


def _aabb_dist(lo1: np.ndarray, hi1: np.ndarray, lo2: np.ndarray, hi2: np.ndarray) -> float:
    d = np.maximum(0.0, np.maximum(lo1 - hi2, lo2 - hi1))
    return float(np.linalg.norm(d))


def _to_world(x_drive: np.ndarray, crossing: str, pose_dict: dict[str, float]) -> np.ndarray:
    F = P.drive_frame(crossing, pose_dict)
    return x_drive @ F[:3, :3].T + F[:3, 3]


def _classify_mech_part(part_name: str, group: str, crossing: str) -> str:
    digit = crossing.split("_")[0]
    a, b = routes.following(crossing)
    if part_name.startswith(f"drive_{a.name}_") or part_name.startswith(f"drive_{b.name}_"):
        return "own_drives_and_seats"
    if group in ("palm", "electronics"):
        return "palm_and_electronics"
    if part_name.startswith(f"{digit}_") or part_name.startswith(f"drive_{digit}_"):
        return "own_digit_metal"
    return "neighbor_digit_metal"


class FrozenMeshCatalog:
    """Lazy-cached FCL BVH loader for a frozen manifest.json + STL directory."""

    def __init__(self, root_dir: Path, exclude_prefixes: tuple[str, ...] = ("loom_",)):
        self.root_dir = root_dir
        manifest = json.loads((root_dir / "manifest.json").read_text())
        self.parts = [
            p for p in manifest["parts"]
            if not any(p["name"].startswith(pre) for pre in exclude_prefixes)
        ]
        self._cache: dict[str, tuple[fcl.BVHModel, np.ndarray, np.ndarray]] = {}

    def get_bvh(self, row: dict) -> tuple[fcl.BVHModel, np.ndarray, np.ndarray]:
        name = row["name"]
        if name not in self._cache:
            mesh = trimesh.load(str(self.root_dir / row["stl"]), force="mesh")
            V = np.asarray(mesh.vertices, dtype=np.float64)
            F = np.asarray(mesh.faces, dtype=np.int32)
            self._cache[name] = (_mesh_to_bvh(V, F), V.min(axis=0), V.max(axis=0))
        return self._cache[name]


def _fcl_min_gap(wire_obj: fcl.CollisionObject, solid_bvh: fcl.BVHModel, T: np.ndarray) -> tuple[float, bool]:
    req = fcl.DistanceRequest(enable_nearest_points=False)
    res = fcl.DistanceResult()
    sobj = fcl.CollisionObject(solid_bvh, fcl.Transform(T[:3, :3], T[:3, 3]))
    d_center = float(fcl.distance(wire_obj, sobj, req, res))
    # Subtract WIRE_R (0.315 mm); note centerline ribbon has 1e-4 mm half-width
    gap = d_center - WIRE_R
    return gap, (d_center <= 2e-4)


def _brep_exact_gap(x_world: np.ndarray, shape, T: np.ndarray) -> float:
    moved = place(shape, T)
    edges = [
        cq.Edge.makeSpline([cq.Vector(*map(float, p)) for p in w[::2]])
        for w in x_world
    ]
    wire_comp = cq.Compound.makeCompound(edges)
    ext = BRepExtrema_DistShapeShape(wire_comp.wrapped, moved.wrapped)
    return float(ext.Value() - WIRE_R)


def _query_mechanism(
    x_world: np.ndarray,
    crossing: str,
    pose_dict: dict[str, float],
    catalog: FrozenMeshCatalog,
    cull_mm: float = 5.0,
) -> dict:
    D = P.delta(pose_dict)
    w_lo = x_world.reshape(-1, 3).min(axis=0)
    w_hi = x_world.reshape(-1, 3).max(axis=0)
    wire_bvh = _wire_centerline_bvh(x_world)
    wire_obj = fcl.CollisionObject(wire_bvh, fcl.Transform())

    by_cat: dict[str, list[tuple[float, str, bool]]] = {
        "own_digit_metal": [],
        "palm_and_electronics": [],
        "neighbor_digit_metal": [],
        "own_drives_and_seats": [],
    }
    for row in catalog.parts:
        T_stl = np.asarray(row["world_from_stl"], dtype=np.float64)
        T = D[row["link"]] @ T_stl if row["pose_mode"] == "rigid" else T_stl
        # Fast neutral-bounds AABB cull using manifest bounds transformed by D[link]
        b0, b1 = np.asarray(row["bounds_mm"][0], float), np.asarray(row["bounds_mm"][1], float)
        if row["pose_mode"] == "rigid":
            p_lo, p_hi = _aabb_transformed(b0, b1, D[row["link"]])
        else:
            p_lo, p_hi = b0, b1
        if _aabb_dist(w_lo, w_hi, p_lo, p_hi) > cull_mm + WIRE_R:
            continue
        bvh, _, _ = catalog.get_bvh(row)
        gap, cl_hit = _fcl_min_gap(wire_obj, bvh, T)
        cat = _classify_mech_part(row["name"], row["group"], crossing)
        by_cat[cat].append((gap, row["name"], cl_hit))

    out = {}
    for cat, items in by_cat.items():
        items.sort(key=lambda t: t[0])
        out[cat] = [
            {"part": n, "jacket_gap_mm": round(g, 4), "centerline_inside_or_touch": h}
            for g, n, h in items[:3]
        ]
    return out


def _query_plate(
    x_world: np.ndarray,
    pose_dict: dict[str, float],
    plate_entries: list[tuple],
    cull_mm: float = 6.0,
) -> list[dict]:
    D = P.delta(pose_dict)
    w_lo = x_world.reshape(-1, 3).min(axis=0)
    w_hi = x_world.reshape(-1, 3).max(axis=0)
    wire_bvh = _wire_centerline_bvh(x_world)
    wire_obj = fcl.CollisionObject(wire_bvh, fcl.Transform())

    hits = []
    for part, bvh, b0, b1 in plate_entries:
        T = D[part.link]
        p_lo, p_hi = _aabb_transformed(b0, b1, T)
        if _aabb_dist(w_lo, w_hi, p_lo, p_hi) > cull_mm + WIRE_R:
            continue
        gap, cl_hit = _fcl_min_gap(wire_obj, bvh, T)
        hits.append((gap, part.name, cl_hit))
    hits.sort(key=lambda t: t[0])
    return [
        {"part": n, "jacket_gap_mm": round(g, 4), "centerline_inside_or_touch": h}
        for g, n, h in hits[:4]
    ]


def _query_other_wires(
    x_world_full: np.ndarray,
    crossing: str,
    pose_dict: dict[str, float],
) -> list[dict]:
    _, b_joint = routes.following(crossing)
    own_loom = f"loom_{b_joint.name}"
    all_w = wshapes.world(pose_dict, tails=True)
    rows = []
    for lname, other in all_w.items():
        if lname == own_loom:
            continue
        g = wcheck.lines_gap(x_world_full, other)
        if g < 5.0:
            rows.append((g, lname))
    rows.sort(key=lambda t: t[0])
    return [{"loom": n, "jacket_gap_mm": round(g, 4)} for g, n in rows[:3]]


def _probe_shell_local_neg_x(
    shell_verts_world: np.ndarray,
    x_drive_free: np.ndarray,
    crossing: str,
    pose_dict: dict[str, float],
) -> dict:
    """Measure exact local -X inner-wall position of a shell behind the MCP wire footprint."""
    F = P.drive_frame(crossing, pose_dict)
    pts_d = (shell_verts_world - F[:3, 3]) @ F[:3, :3]
    y_lo, y_hi = float(x_drive_free[..., 1].min() - 1.5), float(x_drive_free[..., 1].max() + 1.5)
    z_lo, z_hi = float(x_drive_free[..., 2].min() - 1.5), float(x_drive_free[..., 2].max() + 1.5)
    mask = (
        (pts_d[:, 1] >= y_lo) & (pts_d[:, 1] <= y_hi) &
        (pts_d[:, 2] >= z_lo) & (pts_d[:, 2] <= z_hi) &
        (pts_d[:, 0] < routes.WIRE_X)
    )
    sub = pts_d[mask]
    if len(sub) == 0:
        return {"vertex_count_behind_wire": 0, "inner_wall_max_x_mm": None}
    # Inner surface of shell is the vertices with the LARGEST (least negative) X < WIRE_X
    inner_x = float(sub[:, 0].max())
    p95_x = float(np.percentile(sub[:, 0], 95))
    return {
        "vertex_count_behind_wire": int(len(sub)),
        "inner_wall_max_x_mm": round(inner_x, 3),
        "inner_wall_p95_x_mm": round(p95_x, 3),
        "clearance_from_outer_x_10p85_mm": round(routes.OUTER_X - inner_x, 3),
    }


def _check_frozen_shells(
    curves: dict[str, np.ndarray],
    shell_dirs: dict[str, tuple[str, Path]],
) -> dict:
    out = {}
    for label, (pose_name, sdir) in shell_dirs.items():
        if not (sdir / "manifest.json").exists():
            out[label] = {"available": False}
            continue
        q_pose = P.pose(pose_name)
        manifest = json.loads((sdir / "manifest.json").read_text())
        shell_rows = [p for p in manifest["parts"] if p["group"] in ("organic", "balanced")]
        loaded = []
        for row in shell_rows:
            mesh = trimesh.load(str(sdir / row["stl"]), force="mesh")
            V = np.asarray(mesh.vertices, dtype=np.float64)
            F = np.asarray(mesh.faces, dtype=np.int32)
            loaded.append((row["name"], _mesh_to_bvh(V, F), V, V.min(axis=0), V.max(axis=0)))

        per_mcp = {}
        for name in MCP_CROSSINGS:
            # At neutral and hero, MCP wires have 0.000 mm phantom protrusion; use exact base154 crossing
            x_d = wshapes.crossing(name, float(q_pose[name]))
            x_free_w = _to_world(x_d[:, 2:-2], name, q_pose)
            w_lo = x_free_w.reshape(-1, 3).min(axis=0)
            w_hi = x_free_w.reshape(-1, 3).max(axis=0)
            wire_obj = fcl.CollisionObject(_wire_centerline_bvh(x_free_w), fcl.Transform())
            hits = []
            skin_probe = None
            for sname, sbvh, sV, slo, shi in loaded:
                if _aabb_dist(w_lo, w_hi, slo, shi) <= 8.0 + WIRE_R:
                    gap, cl_hit = _fcl_min_gap(wire_obj, sbvh, np.eye(4))
                    hits.append((gap, sname, cl_hit))
                if sname in ("organic_skin", "balanced_glove"):
                    skin_probe = _probe_shell_local_neg_x(sV, x_d[:, 2:-2], name, q_pose)
            hits.sort(key=lambda t: t[0])
            per_mcp[name] = {
                "q_deg": round(float(q_pose[name]), 2),
                "closest_shell_parts": [
                    {"part": n, "jacket_gap_mm": round(g, 4), "centerline_inside_or_touch": h}
                    for g, n, h in hits[:3]
                ],
                "skin_neg_x_probe": skin_probe,
            }
        out[label] = {"available": True, "pose": pose_name, "mcps": per_mcp}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--curves", type=Path, required=True)
    ap.add_argument("--solver-summary", type=Path, required=True)
    ap.add_argument("--core-dir", type=Path, required=True)
    ap.add_argument("--plate-dir", type=Path, required=True)
    ap.add_argument("--pearl-slim-dir", type=Path, required=True)
    ap.add_argument("--pearl-hero-dir", type=Path, required=True)
    ap.add_argument("--seam-slim-dir", type=Path, required=True)
    ap.add_argument("--seam-hero-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    curves = dict(np.load(args.curves))
    solver_summary = json.loads(args.solver_summary.read_text())

    print("Loading frozen mechanism catalog (412 parts minus looms)...", flush=True)
    mech_cat = FrozenMeshCatalog(args.core_dir, exclude_prefixes=("loom_",))

    print("Loading provisional Plate STL catalog (34 plate_* parts)...", flush=True)
    plate_manifest = json.loads((args.plate_dir / "manifest.json").read_text())
    plate_cat = FrozenMeshCatalog(args.plate_dir, exclude_prefixes=())
    plate_cat.parts = [p for p in plate_manifest["parts"] if p["name"].startswith("plate_")]
    print(f"  Loaded {len(plate_cat.parts)} Plate parts in {time.monotonic() - t0:.1f}s", flush=True)

    def _query_plate_cat(x_world: np.ndarray, pose_dict: dict[str, float], cull_mm: float = 6.0) -> list[dict]:
        D = P.delta(pose_dict)
        w_lo = x_world.reshape(-1, 3).min(axis=0)
        w_hi = x_world.reshape(-1, 3).max(axis=0)
        wire_obj = fcl.CollisionObject(_wire_centerline_bvh(x_world), fcl.Transform())
        hits = []
        for row in plate_cat.parts:
            T_stl = np.asarray(row["world_from_stl"], dtype=np.float64)
            T = D[row["link"]] @ T_stl if row["pose_mode"] == "rigid" else T_stl
            b0, b1 = np.asarray(row["bounds_mm"][0], float), np.asarray(row["bounds_mm"][1], float)
            p_lo, p_hi = _aabb_transformed(b0, b1, D[row["link"]]) if row["pose_mode"] == "rigid" else (b0, b1)
            if _aabb_dist(w_lo, w_hi, p_lo, p_hi) > cull_mm + WIRE_R:
                continue
            bvh, _, _ = plate_cat.get_bvh(row)
            gap, cl_hit = _fcl_min_gap(wire_obj, bvh, T)
            hits.append((gap, row["name"], cl_hit))
        hits.sort(key=lambda t: t[0])
        return [
            {"part": n, "jacket_gap_mm": round(g, 4), "centerline_inside_or_touch": h}
            for g, n, h in hits[:4]
        ]

    # 1. Single-joint 3D clearance sweeps for all 5 MCPs across key angles & branches
    sweeps_3d = {}
    worst_plate_by_crossing = {}

    for name in MCP_CROSSINGS:
        t_c = time.monotonic()
        probe = THUMB_PROBE if name == "thumb_mcp" else FINGER_PROBE
        rows = []
        worst_plate_info = None  # (gap, q, branch, part_name, x_world_free, pose_dict)

        for q in probe:
            qtag = f"{q:.2f}".replace(".", "p")
            pose_dict = P.pose({name: float(q)})
            branch_checks = {}
            for btag in ("walled_fwd", "cons_neg", "cons_pos", "trim_p10", "trim_m10", "trim_alt10"):
                key = f"{name}__q{qtag}__{btag}"
                if key not in curves:
                    continue
                x_d = curves[key]
                x_free_w = _to_world(x_d[:, 2:-2], name, pose_dict)
                x_full_w = _to_world(wshapes._tails(x_d), name, pose_dict)

                mech_res = _query_mechanism(x_free_w, name, pose_dict, mech_cat)
                plate_res = _query_plate_cat(x_free_w, pose_dict)
                wire_res = _query_other_wires(x_full_w, name, pose_dict)

                branch_checks[btag] = {
                    "mechanism": mech_res,
                    "plate_provisional": plate_res,
                    "other_wires": wire_res,
                }
                if plate_res and btag in ("cons_neg", "trim_p10", "trim_alt10"):
                    top = plate_res[0]
                    if worst_plate_info is None or top["jacket_gap_mm"] < worst_plate_info[0]:
                        worst_plate_info = (top["jacket_gap_mm"], q, btag, top["part"], x_free_w, pose_dict)

            rows.append({"q_deg": round(float(q), 2), "branches": branch_checks})

        if worst_plate_info is not None:
            worst_plate_by_crossing[name] = worst_plate_info
            print(f"  {name:12s} 3D sweep done in {time.monotonic() - t_c:.1f}s (worst Plate: {worst_plate_info[3]} = {worst_plate_info[0]:.4f} mm @ {worst_plate_info[1]}° {worst_plate_info[2]})", flush=True)
        else:
            print(f"  {name:12s} 3D sweep done in {time.monotonic() - t_c:.1f}s", flush=True)
        sweeps_3d[name] = rows

    # Live base154 OCP BRepExtrema cross-check on index_mcp, thumb_mcp, and palm Plate covers
    print("Running live base154 OCP BRepExtrema cross-check on representative Plate parts...", flush=True)
    from slim import mechanical_digits as md, mechanical_palm as mp
    live_brep_parts = {}
    for p in mp.build_palm() + md.phalanx_parts("index_mcp", "index_pip") + md._thumb_mcp_parts():
        live_brep_parts[p.name] = p
    brep_crosschecks = []
    for name in ("index_mcp", "thumb_mcp"):
        info = worst_plate_by_crossing.get(name)
        if info is not None and info[3] in live_brep_parts:
            fcl_gap, wq, wb, wpart, wx_w, wpose = info
            p_obj = live_brep_parts[wpart]
            brep_gap = _brep_exact_gap(wx_w, p_obj.shape, P.delta(wpose)[p_obj.link])
            brep_crosschecks.append({
                "crossing": name,
                "q_deg": round(float(wq), 2),
                "branch": wb,
                "plate_part": wpart,
                "fcl_mesh_jacket_gap_mm": round(float(fcl_gap), 4),
                "ocp_brep_jacket_gap_mm": round(float(brep_gap), 4),
                "mesh_minus_brep_mm": round(float(fcl_gap - brep_gap), 4),
            })

    # 2. Full multi-joint named/staged poses check (mechanism + Plate + other wires)
    print("Checking full multi-joint named/staged poses...", flush=True)
    named_pose_3d = {}
    for pname in NAMED_POSES_CHECK:
        q_pose = P.pose(pname)
        per_mcp = {}
        for name in MCP_CROSSINGS:
            qv = float(q_pose[name])
            qtag = f"{qv:.2f}".replace(".", "p")
            key = f"{name}__q{qtag}__cons_neg"
            x_d = curves[key] if key in curves else wshapes.crossing(name, qv)
            x_free_w = _to_world(x_d[:, 2:-2], name, q_pose)
            x_full_w = _to_world(wshapes._tails(x_d), name, q_pose)
            per_mcp[name] = {
                "q_deg": round(qv, 2),
                "source_curve": "cons_neg_solved" if key in curves else "base154_shapes",
                "mechanism": _query_mechanism(x_free_w, name, q_pose, mech_cat),
                "plate_provisional": _query_plate_cat(x_free_w, q_pose),
                "other_wires": _query_other_wires(x_full_w, name, q_pose),
            }
        named_pose_3d[pname] = per_mcp

    # 3. Frozen Pearl & Seam 3D shell checks at neutral & hero
    print("Checking frozen Pearl (organic) and Seam (balanced) 3D meshes...", flush=True)
    shells_3d = _check_frozen_shells(
        curves,
        {
            "pearl_neutral": ("neutral", args.pearl_slim_dir),
            "pearl_hero": ("hero", args.pearl_hero_dir),
            "seam_neutral": ("neutral", args.seam_slim_dir),
            "seam_hero": ("hero", args.seam_hero_dir),
        },
    )

    payload = {
        "schema": "hand20.mcp_fit.3d_clearance.v1",
        "distance_definition": {
            "wire_to_solid_gap_mm": "min 3D Euclidean distance from continuous piecewise-linear 4-wire free-span centerline (nodes 2:-2) to 3D solid mesh (FCL BVH) or exact BRep (OCP BRepExtrema), minus wire outer radius R = 0.315 mm (OD = 0.63 mm). Negative values down to -0.315 mm indicate jacket penetration; centerline_inside_or_touch=True indicates >= 0.315 mm overlap.",
            "wire_to_wire_gap_mm": "min 3D Euclidean distance between dense-sampled (0.3 mm) full-span (with straight clamped tails) wire centerlines of two distinct looms, minus OD = 0.63 mm.",
            "mechanism_source": "frozen final-core93 slim mechanism (412 parts minus loom_*)",
            "plate_source": "provisional base154 slim.mechanical.build() (rigid covers tessellated tol=0.03 mm + OCP BRepExtrema cross-check)",
            "pearl_source": "frozen final-pearl141 slim/hero organic (posed_world organic_skin + cuff + nails)",
            "seam_source": "frozen final-seam137 slim/hero balanced (posed_world balanced_glove + cuff + pads/nails)",
        },
        "total_elapsed_s": round(time.monotonic() - t0, 2),
        "brep_crosschecks": brep_crosschecks,
        "sweeps_3d": sweeps_3d,
        "named_poses_3d": named_pose_3d,
        "frozen_shells_3d": shells_3d,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2) + "\n")
    print(f"Wrote {args.out.name} in {payload['total_elapsed_s']}s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
