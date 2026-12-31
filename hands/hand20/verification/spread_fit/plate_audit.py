"""Plate cover, wire-to-wire, mixed-trim, and biarc-length audit for HAND20 Slim *_spread leads.

Evaluates the 4x4 `*_spread` moving crossings (`index_spread`, `middle_spread`,
`ring_spread`, `little_spread`) at candidate `(slack=1.16, skew=0.30)` with the
non-physical phantom `OUTER_X` wall removed (`rod.relax`, `tol=1e-6`, `iters=4000`)
against:
  1. Isolated `base158` Plate covers (`plate_shield`, `plate_palm`, `plate_palm_grip`,
     all 4 updated 545904d `plate_*_spread_cap` petals, and `plate_*_mcp_back`/`_palm`)
     across all real named poses plus peak/opposing staged joint sweeps.
  2. All other 3D wire looms (neighboring `*_spread`, palm feeds `loom_*_spread`,
     wrist feeds `loom_j*`, distal `loom_*_pip`/`_dip`, thumb looms).
  3. Mixed per-wire trim error patterns (uniform +/-0.10/+/-0.20 mm, alternating
     short/long neighbors, linear tilt, outer/inner short) for min pairwise jacket
     clearance (`0.63 mm` OD, `r=0.315 mm`), bend radius, and Plate clearance.
  4. Wire length definitions (`L_free`, `CLAMP`, `LAND`, `END`), lead-exit axial/plane
     tolerance sensitivity, and exact OCCT `_moving_arcs` biarc arc-length delta.

All distances are reported relative to the 0.63 mm OD wire jacket surface (`r=0.315 mm`).
No host paths are written into output JSON. Non-certifying nominal CAD analysis only.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from dataclasses import replace
from pathlib import Path

for _v in (
    "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS",
):
    os.environ[_v] = "1"

import fcl
import numpy as np

from slim import electronics, mechanical_digits, mechanical_palm, profile as P
from slim.wiring import rod, routes, shapes, simulate

SPREADS = ("index_spread", "middle_spread", "ring_spread", "little_spread")
FINGERS = ("index", "middle", "ring", "little")
OD = float(routes.OD)
R_WIRE = OD / 2.0


def _make_fcl_bvh(V: np.ndarray, F: np.ndarray) -> fcl.BVHModel:
    m = fcl.BVHModel()
    m.beginModel(len(V), len(F))
    m.addSubModel(np.asarray(V, dtype=np.float64), np.asarray(F, dtype=np.int32))
    m.endModel()
    return m


def _shape_to_vf(shape, chord: float = 0.06) -> tuple[np.ndarray, np.ndarray]:
    verts, tris = shape.tessellate(chord)
    V = np.array([(v.x, v.y, v.z) for v in verts], dtype=np.float64)
    F = np.asarray(tris, dtype=np.int32)
    return V, F


def _wire_tube_vf(x_free: np.ndarray, radius: float = R_WIRE, sides: int = 10) -> tuple[np.ndarray, np.ndarray]:
    """Build triangulated tube for one or more wires (shape (N,3) or (W,N,3))."""
    arr = np.asarray(x_free, dtype=np.float64)
    if arr.ndim == 2:
        arr = arr[None, :, :]
    turn = np.linspace(0.0, 2.0 * np.pi, sides, endpoint=False)
    k = np.arange(sides)
    V_all, F_all, base = [], [], 0
    for w in range(arr.shape[0]):
        x = arr[w]
        t = np.gradient(x, axis=0)
        t /= np.linalg.norm(t, axis=1)[:, None]
        ref = np.linalg.svd(t, full_matrices=True)[2][-1]
        u = ref - (t @ ref)[:, None] * t
        un = np.linalg.norm(u, axis=1)[:, None]
        if np.any(un < 1e-9):
            ref2 = np.array([1.0, 0.0, 0.0]) if abs(ref[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
            u = ref2 - (t @ ref2)[:, None] * t
            un = np.linalg.norm(u, axis=1)[:, None]
        u /= un
        v = np.cross(t, u)
        rings = x[:, None] + radius * (
            np.cos(turn)[None, :, None] * u[:, None] + np.sin(turn)[None, :, None] * v[:, None]
        )
        V_all.append(rings.reshape(-1, 3))
        n = len(x)
        i = (np.arange(n - 1)[:, None] * sides + k).ravel() + base
        j = (np.arange(n - 1)[:, None] * sides + (k + 1) % sides).ravel() + base
        F_all += [np.c_[i, j, i + sides], np.c_[j, j + sides, i + sides]]
        base += n * sides
    return np.vstack(V_all), np.vstack(F_all).astype(np.int32)


def _wire_fcl_obj(x_world: np.ndarray, radius: float = R_WIRE, sides: int = 10):
    V, F = _wire_tube_vf(x_world, radius=radius, sides=sides)
    return fcl.CollisionObject(_make_fcl_bvh(V, F)), V.min(0), V.max(0)


def _interp_stored(angles: np.ndarray, curves: np.ndarray, q: float) -> np.ndarray:
    if q <= angles[0]:
        return curves[0]
    if q >= angles[-1]:
        return curves[-1]
    i = int(np.searchsorted(angles, q)) - 1
    t = (q - angles[i]) / (angles[i + 1] - angles[i])
    return (1.0 - t) * curves[i] + t * curves[i + 1]


def build_isolated_plate_parts(chord: float = 0.06, cache_path: Path | None = None) -> tuple[list[dict], float]:
    """Build only the relevant base158 Plate covers (palm + 4 spread petals + 4 MCP phalanges)."""
    t0 = time.time()
    if cache_path is not None and cache_path.exists():
        meta_path = cache_path.with_suffix(".json")
        if meta_path.exists():
            meta = json.loads(meta_path.read_text())
            npz = np.load(cache_path)
            out = []
            for row in meta["parts"]:
                V = np.asarray(npz[f"{row['name']}.V"], dtype=np.float64)
                F = np.asarray(npz[f"{row['name']}.F"], dtype=np.int32)
                out.append({
                    "name": row["name"],
                    "link": row["link"],
                    "material": row["material"],
                    "V_neutral": V,
                    "F": F,
                    "bvh": _make_fcl_bvh(V, F),
                    "n_tris": int(len(F)),
                    "neutral_bounds_mm": row["neutral_bounds_mm"],
                })
            return out, round(time.time() - t0, 2)

    print("[plate_audit] building isolated base158 Plate parts...", file=sys.stderr, flush=True)
    parts = list(mechanical_palm.build_palm())
    print(f"[plate_audit] palm built ({len(parts)} parts, {time.time() - t0:.1f}s)", file=sys.stderr, flush=True)
    for d in FINGERS:
        parts.extend(mechanical_digits.spread_parts(f"{d}_spread"))
        parts.extend(mechanical_digits.phalanx_parts(f"{d}_mcp", f"{d}_pip"))
        print(f"[plate_audit] {d} spread+mcp built ({time.time() - t0:.1f}s)", file=sys.stderr, flush=True)
    out = []
    arrays = {}
    meta_parts = []
    for p in parts:
        V, F = _shape_to_vf(p.shape, chord=chord)
        bnds = [V.min(0).round(3).tolist(), V.max(0).round(3).tolist()]
        out.append({
            "name": p.name,
            "link": p.link,
            "material": p.material,
            "V_neutral": V,
            "F": F,
            "bvh": _make_fcl_bvh(V, F),
            "n_tris": int(len(F)),
            "neutral_bounds_mm": bnds,
        })
        arrays[f"{p.name}.V"] = V.astype(np.float32)
        arrays[f"{p.name}.F"] = F.astype(np.int32)
        meta_parts.append({"name": p.name, "link": p.link, "material": p.material, "neutral_bounds_mm": bnds})
    if cache_path is not None:
        cache_path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(cache_path, **arrays)
        cache_path.with_suffix(".json").write_text(json.dumps({"chord": chord, "parts": meta_parts}, indent=2) + "\n")
    elapsed = round(time.time() - t0, 2)
    print(f"[plate_audit] tessellated {len(out)} Plate parts in {elapsed}s", file=sys.stderr, flush=True)
    return out, elapsed


def solve_crossing(
    name: str,
    q: float,
    *,
    slack: float = 1.16,
    skew: float = 0.30,
    delta_L: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0),
    with_phantom: bool = False,
    wire_x_shift: float = 0.0,
    iters: int = 4000,
    tol: float = 1e-6,
    stored_cache: dict | None = None,
) -> dict:
    """Solve one *_spread crossing at angle q with custom slack/skew/per-wire delta_L."""
    base_r = routes.route(name)
    r = replace(base_r, slack=float(slack), skew=float(skew))
    L = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS], dtype=np.float64) + np.asarray(delta_L, float)
    h = L / 43.0
    s_strip = routes.start_strip(r)
    e_strip = routes.ends(name, q, r)
    if wire_x_shift != 0.0:
        s_strip = [(p + np.array([wire_x_shift, 0.0, 0.0]), t) for p, t in s_strip]
        T_rel = routes._relative(name, float(q))
        dx_end = T_rel[:3, :3] @ np.array([wire_x_shift, 0.0, 0.0])
        e_strip = [(p + dx_end, t) for p, t in e_strip]

    if stored_cache is None or name not in stored_cache:
        data = np.load(simulate.SHAPES)
        st_angles = np.asarray(data[f"{name}.angles"], dtype=np.float64)
        st_nodes = np.asarray(data[f"{name}.nodes"], dtype=np.float64)
        if stored_cache is not None:
            stored_cache[name] = (st_angles, st_nodes)
    else:
        st_angles, st_nodes = stored_cache[name]

    obs = list(routes.obstacles(name, q, include_outer_x=bool(with_phantom)))
    x0 = rod.pin(_interp_stored(st_angles, st_nodes, q), s_strip, e_strip, h)
    x, info = rod.relax(x0, h, OD, obs, iters=iters, tol=tol)
    k = rod.curvature(x)
    min_R = float(1.0 / np.linalg.norm(k, axis=2).max())
    wgap = float(rod.spacing(x) - OD)
    strain = float(np.abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) / L - 1.0).max())
    protr = float(max(0.0, routes.OUTER_X - (x[:, 2:-2, 0].min() - R_WIRE)))
    return {
        "x": x,
        "L": L,
        "iters": int(info.get("steps", info.get("iters", 0))),
        "res": float(info["residual"]),
        "min_R_mm": min_R,
        "wire_gap_mm": wgap,
        "max_strain": strain,
        "outer_x_protrusion_mm": protr,
    }


def _build_pose_suite() -> dict[str, dict[str, float]]:
    """All real named poses from profile.json plus critical staged spread/MCP sweeps."""
    suite: dict[str, dict[str, float]] = {}
    for pname in P.POSES:
        suite[pname] = P.pose(pname)

    limits = {j.name: j.limits for j in P.joints()}

    def _custom(**overrides):
        q = P.pose("neutral")
        q.update(overrides)
        return q

    suite["sweep_all_spread_lo"] = _custom(**{f"{d}_spread": float(limits[f"{d}_spread"][0]) for d in FINGERS})
    suite["sweep_all_spread_hi"] = _custom(**{f"{d}_spread": float(limits[f"{d}_spread"][1]) for d in FINGERS})
    suite["sweep_all_spread_lo_mcp_hi"] = _custom(
        **{f"{d}_spread": float(limits[f"{d}_spread"][0]) for d in FINGERS},
        **{f"{d}_mcp": float(limits[f"{d}_mcp"][1]) for d in FINGERS},
    )
    suite["sweep_all_spread_hi_mcp_hi"] = _custom(
        **{f"{d}_spread": float(limits[f"{d}_spread"][1]) for d in FINGERS},
        **{f"{d}_mcp": float(limits[f"{d}_mcp"][1]) for d in FINGERS},
    )
    # Opposing adjacent fingers (worst inter-finger spread loom & petal convergence)
    suite["sweep_opp_idx_mid"] = _custom(
        index_spread=float(limits["index_spread"][1]),
        middle_spread=float(limits["middle_spread"][0]),
    )
    suite["sweep_opp_mid_rng"] = _custom(
        middle_spread=float(limits["middle_spread"][1]),
        ring_spread=float(limits["ring_spread"][0]),
    )
    suite["sweep_opp_rng_lit"] = _custom(
        ring_spread=float(limits["ring_spread"][1]),
        little_spread=float(limits["little_spread"][0]),
    )
    suite["sweep_converge_all_mid"] = _custom(
        index_spread=float(limits["index_spread"][1]),
        middle_spread=0.0,
        ring_spread=float(limits["ring_spread"][0]),
        little_spread=float(limits["little_spread"][0]),
    )
    return suite


def _check_under_edge(x_world: np.ndarray, plate_parts: list[dict], mv: dict[str, np.ndarray], digit: str) -> dict:
    """Check whether any free-span wire node slips under/inside the petal or shield Z/XY footprint."""
    # Evaluate in world (palm) frame against plate_shield and in digit_spread drive frame against own petal
    pts = x_world[:, 2:-2, :].reshape(-1, 3)
    F_drv = P.drive_frame(f"{digit}_spread")  # neutral palm->spread drive
    # Actually plate_{digit}_spread_cap is on link {digit}_spread, so transform to posed spread drive frame:
    T_link = mv[f"{digit}_spread"] @ F_drv
    T_inv = np.linalg.inv(T_link)
    pts_drv = pts @ T_inv[:3, :3].T + T_inv[:3, 3]

    # Petal bounding box in posed spread drive frame:
    cap = next(p for p in plate_parts if p["name"] == f"plate_{digit}_spread_cap")
    cap_drv = cap["V_neutral"] @ np.linalg.inv(F_drv)[:3, :3].T + np.linalg.inv(F_drv)[:3, 3]
    # Note: cap moves rigidly with link {digit}_spread, so in posed drive frame its coords equal neutral drive frame!
    # Check if any wire jacket surface (pts_drv +/- R_WIRE) enters the petal's Y-Z bounding box while X < cap_drv.max(X)
    cmin, cmax = cap_drv.min(0), cap_drv.max(0)
    in_yz = (
        (pts_drv[:, 1] >= cmin[1] - R_WIRE) & (pts_drv[:, 1] <= cmax[1] + R_WIRE) &
        (pts_drv[:, 2] >= cmin[2] - R_WIRE) & (pts_drv[:, 2] <= cmax[2] + R_WIRE)
    )
    # In drive frame, dorsal is +Z? Let's check exact X/Y/Z ranges!
    # In spread drive frame, wire lies near X = WIRE_X = -10.365 (motor rear).
    # Record min/max X, Y, Z of wire vs petal in spread drive frame.
    wmin, wmax = pts_drv.min(0), pts_drv.max(0)
    return {
        "wire_drv_x_range": [round(float(wmin[0] - R_WIRE), 3), round(float(wmax[0] + R_WIRE), 3)],
        "cap_drv_x_range": [round(float(cmin[0]), 3), round(float(cmax[0]), 3)],
        "wire_drv_z_range": [round(float(wmin[2] - R_WIRE), 3), round(float(wmax[2] + R_WIRE), 3)],
        "cap_drv_z_range": [round(float(cmin[2]), 3), round(float(cmax[2]), 3)],
        "nodes_in_cap_yz_box": int(in_yz.sum()),
    }


def _biarc_length_and_deviation(x_local: np.ndarray) -> dict:
    """Measure exact OCCT _moving_arcs length vs rod polyline length and true perpendicular 3D deviation."""
    import cadquery as cq
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    tails = shapes._tails(x_local, shapes.END, shapes.END)
    poly_free = np.linalg.norm(np.diff(x_local, axis=1), axis=2).sum(1)
    poly_tails = np.linalg.norm(np.diff(tails, axis=1), axis=2).sum(1)
    cad_lengths = []
    max_devs = []
    for w in range(x_local.shape[0]):
        wire_obj, _, _ = electronics.wire_path(tails[w], moving=True)
        cad_lengths.append(float(wire_obj.Length()))
        dmax = 0.0
        for p in x_local[w, 1:-1]:
            v = cq.Vertex.makeVertex(*map(float, p))
            ex = BRepExtrema_DistShapeShape(v.wrapped, wire_obj.wrapped)
            dmax = max(dmax, float(ex.Value()))
        max_devs.append(dmax)
    cad_arr = np.array(cad_lengths)
    return {
        "poly_free_mm": [round(float(v), 4) for v in poly_free],
        "poly_with_tails_mm": [round(float(v), 4) for v in poly_tails],
        "biarc_cad_mm": [round(float(v), 4) for v in cad_arr],
        "biarc_minus_poly_mm": [round(float(v), 4) for v in (cad_arr - poly_tails)],
        "max_abs_biarc_delta_mm": round(float(np.abs(cad_arr - poly_tails).max()), 4),
        "max_centerline_dev_mm": round(float(max(max_devs)), 5),
    }


def run_plate_audit(
    slack: float = 1.16,
    skew: float = 0.30,
    out_json: Path | None = None,
    cache_path: Path | None = None,
) -> dict:
    t_start = time.time()
    plate_parts, build_s = build_isolated_plate_parts(chord=0.06, cache_path=cache_path)
    pose_suite = _build_pose_suite()
    stored_cache: dict = {}

    # 1. Solve each *_spread crossing at all unique angles needed across pose_suite
    print("[plate_audit] solving *_spread crossings across pose suite...", file=sys.stderr, flush=True)
    solved_by_name_q: dict[tuple[str, float], dict] = {}
    for pname, q in pose_suite.items():
        for name in SPREADS:
            qv = round(float(q[name]), 6)
            key = (name, qv)
            if key not in solved_by_name_q:
                solved_by_name_q[key] = solve_crossing(
                    name, qv, slack=slack, skew=skew, with_phantom=False, stored_cache=stored_cache
                )

    # 2. Evaluate Plate cover clearances & other-wire 3D clearances across ALL poses
    req = fcl.DistanceRequest(enable_nearest_points=False)
    plate_results: dict[str, dict] = {}
    wire_results: dict[str, dict] = {}
    worst_plate = {"gap_mm": 1e9}
    worst_other_wire = {"gap_mm": 1e9}
    worst_neighbor_spread = {"gap_mm": 1e9}

    # Pre-cache static shapes.world(q) per pose
    for pname, q in pose_suite.items():
        mv = P.delta(q)
        # Build posed FCL objects for all Plate parts (instant via Transform!)
        plate_objs = []
        for p in plate_parts:
            T = mv[p["link"]]
            tf = fcl.Transform(T[:3, :3], T[:3, 3])
            obj = fcl.CollisionObject(p["bvh"], tf)
            plate_objs.append((p["name"], p["link"], obj))

        # Build posed world coordinates for all 4 solved *_spread crossings
        spread_world: dict[str, np.ndarray] = {}
        spread_fcl: dict[str, tuple] = {}
        for d, name in zip(FINGERS, SPREADS):
            qv = round(float(q[name]), 6)
            sol = solved_by_name_q[(name, qv)]
            F = P.drive_frame(name, q)
            xw = sol["x"] @ F[:3, :3].T + F[:3, 3]
            spread_world[name] = xw
            # Use full free span (nodes 2:-2) for FCL tube
            spread_fcl[name] = _wire_fcl_obj(xw[:, 2:-2, :], radius=R_WIRE, sides=10)

        # Build other looms from shapes.world(q, tails=True) — exclude the 4 *_mcp looms we replaced
        other_world = shapes.world(q, tails=True)
        replaced_names = {f"loom_{d}_mcp" for d in FINGERS}
        other_fcl: list[tuple[str, fcl.CollisionObject, np.ndarray, np.ndarray]] = []
        for lname, arr in other_world.items():
            if lname in replaced_names:
                continue
            # Use all nodes for palm/wrist feeds, nodes 2:-2 for moving crossings
            pts = arr if (lname.startswith("loom_j") or lname.endswith("_spread") or lname.endswith("_opposition")) else arr[:, 2:-2, :]
            obj, bmin, bmax = _wire_fcl_obj(pts, radius=R_WIRE, sides=8)
            other_fcl.append((lname, obj, bmin, bmax))

        p_pose = {}
        w_pose = {}
        for d, name in zip(FINGERS, SPREADS):
            w_obj, wmin, wmax = spread_fcl[name]
            # Plate hits
            hits = []
            for part_name, part_link, p_obj in plate_objs:
                res = fcl.DistanceResult()
                gap = float(fcl.distance(w_obj, p_obj, req, res))
                hits.append({"gap_mm": round(gap, 4), "part": part_name, "link": part_link})
            hits.sort(key=lambda h: h["gap_mm"])
            edge_info = _check_under_edge(spread_world[name], plate_parts, mv, d)
            p_pose[name] = {
                "q_deg": round(float(q[name]), 2),
                "min_gap_mm": hits[0]["gap_mm"],
                "nearest_part": hits[0]["part"],
                "top3": hits[:3],
                "edge_check": edge_info,
            }
            if hits[0]["gap_mm"] < worst_plate["gap_mm"]:
                worst_plate = {"pose": pname, "crossing": name, "q_deg": round(float(q[name]), 2), **hits[0]}

            # Neighboring *_spread looms
            nbr_hits = []
            for oname in SPREADS:
                if oname == name:
                    continue
                o_obj, omin, omax = spread_fcl[oname]
                res = fcl.DistanceResult()
                gap = float(fcl.distance(w_obj, o_obj, req, res))
                nbr_hits.append({"gap_mm": round(gap, 4), "loom": f"solved_{oname}"})
            nbr_hits.sort(key=lambda h: h["gap_mm"])
            if nbr_hits[0]["gap_mm"] < worst_neighbor_spread["gap_mm"]:
                worst_neighbor_spread = {"pose": pname, "crossing": name, **nbr_hits[0]}

            # All other looms (palm feeds, distal crossings, wrist feeds)
            oth_hits = []
            for lname, o_obj, omin, omax in other_fcl:
                if np.any(omax < wmin - 5.0) or np.any(omin > wmax + 5.0):
                    continue
                res = fcl.DistanceResult()
                gap = float(fcl.distance(w_obj, o_obj, req, res))
                oth_hits.append({"gap_mm": round(gap, 4), "loom": lname})
            oth_hits.sort(key=lambda h: h["gap_mm"])
            if oth_hits and oth_hits[0]["gap_mm"] < worst_other_wire["gap_mm"]:
                worst_other_wire = {"pose": pname, "crossing": name, **oth_hits[0]}

            w_pose[name] = {
                "min_neighbor_spread_mm": nbr_hits[0]["gap_mm"],
                "nearest_neighbor_spread": nbr_hits[0]["loom"],
                "min_other_loom_mm": oth_hits[0]["gap_mm"] if oth_hits else None,
                "nearest_other_loom": oth_hits[0]["loom"] if oth_hits else None,
                "top3_other": oth_hits[:3],
            }
        plate_results[pname] = p_pose
        wire_results[pname] = w_pose

    # 3. Mixed trim error sweep (around slack=1.16, skew=0.30)
    trim_patterns = {
        "nominal": (0.0, 0.0, 0.0, 0.0),
        "unif_-0.10": (-0.10, -0.10, -0.10, -0.10),
        "unif_+0.10": (0.10, 0.10, 0.10, 0.10),
        "unif_-0.20": (-0.20, -0.20, -0.20, -0.20),
        "unif_+0.20": (0.20, 0.20, 0.20, 0.20),
        "alt_0.10_short_first": (-0.10, 0.10, -0.10, 0.10),
        "alt_0.10_long_first": (0.10, -0.10, 0.10, -0.10),
        "alt_0.20_short_first": (-0.20, 0.20, -0.20, 0.20),
        "alt_0.20_long_first": (0.20, -0.20, 0.20, -0.20),
        "tilt_0.20_pos": (-0.20, -0.067, 0.067, 0.20),
        "tilt_0.20_neg": (0.20, 0.067, -0.067, -0.20),
        "outer_short_0.20": (-0.20, 0.20, 0.20, -0.20),
        "inner_short_0.20": (0.20, -0.20, -0.20, 0.20),
    }

    # Pre-build Plate FCL objects at neutral, lo, hi per finger for fast mixed-trim Plate gap check
    mixed_trim_results: dict[str, dict] = {}
    for pat_name, dL in trim_patterns.items():
        min_pair_gap = 1e9
        min_pair_fcl = 1e9
        min_R = 1e9
        max_res = 0.0
        max_protr = 0.0
        min_plate_gap = 1e9
        worst_case = {}
        for d, name in zip(FINGERS, SPREADS):
            lo, hi = routes.following(name)[0].limits
            q_hero = float(P.POSES["hero"][name])
            for q_val in sorted({float(lo), 0.0, q_hero, float(hi)}):
                sol = solve_crossing(
                    name, q_val, slack=slack, skew=skew, delta_L=dL,
                    with_phantom=False, stored_cache=stored_cache,
                )
                if sol["wire_gap_mm"] < min_pair_gap:
                    min_pair_gap = sol["wire_gap_mm"]
                    worst_case = {"crossing": name, "q_deg": round(q_val, 2), "wire_gap_mm": round(min_pair_gap, 4)}
                min_R = min(min_R, sol["min_R_mm"])
                max_res = max(max_res, sol["res"])
                max_protr = max(max_protr, sol["outer_x_protrusion_mm"])
                # Independent FCL pairwise jacket check between adjacent wires w and w+1 (free span 2:-2)
                w_objs = [_wire_fcl_obj(sol["x"][w, 2:-2, :], radius=R_WIRE, sides=8)[0] for w in range(4)]
                for w in range(3):
                    res_d = fcl.DistanceResult()
                    g_fcl = float(fcl.distance(w_objs[w], w_objs[w + 1], req, res_d))
                    if g_fcl < min_pair_fcl:
                        min_pair_fcl = g_fcl
                # Check Plate gap at this pose
                q_pose = P.pose("neutral")
                q_pose[name] = q_val
                mv = P.delta(q_pose)
                F = P.drive_frame(name, q_pose)
                xw = sol["x"] @ F[:3, :3].T + F[:3, 3]
                w_all, _, _ = _wire_fcl_obj(xw[:, 2:-2, :], radius=R_WIRE, sides=8)
                for p in plate_parts:
                    if p["link"] not in ("palm", name, f"{d}_mcp"):
                        continue
                    T = mv[p["link"]]
                    p_obj = fcl.CollisionObject(p["bvh"], fcl.Transform(T[:3, :3], T[:3, 3]))
                    res_p = fcl.DistanceResult()
                    gp = float(fcl.distance(w_all, p_obj, req, res_p))
                    if gp < min_plate_gap:
                        min_plate_gap = gp
        mixed_trim_results[pat_name] = {
            "delta_L_mm": list(dL),
            "min_pairwise_jacket_rod_mm": round(min_pair_gap, 4),
            "min_pairwise_jacket_fcl_mm": round(min_pair_fcl, 4),
            "min_R_mm": round(min_R, 3),
            "max_res": float(f"{max_res:.3e}"),
            "max_outer_x_protrusion_mm": round(max_protr, 4),
            "min_plate_gap_mm": round(min_plate_gap, 4),
            "worst_pair": worst_case,
        }

    # 4. Wire length definitions, lead-exit tolerance shift, and exact OCCT biarc smoothing audit
    length_audit = {
        "definitions": {
            "L_free_basis": "routes.wire_length(name, r, offset): free moving span between clamped exits (start_strip to ends, 44 nodes / 43 segments)",
            "CLAMP_mm_per_end": float(routes.CLAMP),
            "LAND_mm_per_end": float(routes.LAND),
            "physical_strip_both_ends_mm": round(2.0 * (routes.CLAMP + routes.LAND), 3),
            "drawn_END_mm_per_end": float(shapes.END),
            "drawn_tails_both_ends_mm": round(2.0 * shapes.END, 3),
            "WIRE_X_mm": round(float(routes.WIRE_X), 4),
            "OUTER_X_mm": round(float(routes.OUTER_X), 4),
            "OD_mm": OD,
            "PITCH_mm": float(routes.PITCH),
        },
        "crossings": {},
        "lead_exit_x_shift_sensitivity": {},
    }
    for name in SPREADS:
        lo, hi = routes.following(name)[0].limits
        r = replace(routes.route(name), slack=float(slack), skew=float(skew))
        L_free = [round(float(routes.wire_length(name, r, o)), 3) for o in routes.OFFSETS]
        L_cut_physical = [round(v + 2.0 * (routes.CLAMP + routes.LAND), 3) for v in L_free]
        L_drawn = [round(v + 2.0 * shapes.END, 3) for v in L_free]
        biarc_by_q = {}
        for tag, qv in (("lo", float(lo)), ("neutral", 0.0), ("hi", float(hi))):
            sol = solved_by_name_q[(name, round(qv, 6))]
            biarc_by_q[tag] = _biarc_length_and_deviation(sol["x"])
        length_audit["crossings"][name] = {
            "L_free_mm": L_free,
            "L_drawn_poly_mm": L_drawn,
            "L_cut_physical_clamp_plus_land_mm": L_cut_physical,
            "biarc_smoothing": biarc_by_q,
        }

    # Check WIRE_X plane shift (+/-0.10, +/-0.20 mm) on index_spread (representative)
    for dx in (-0.20, -0.10, 0.10, 0.20):
        lo, hi = routes.following("index_spread")[0].limits
        min_pair = 1e9
        min_R = 1e9
        max_res = 0.0
        for qv in (float(lo), 0.0, float(hi)):
            sol = solve_crossing(
                "index_spread", qv, slack=slack, skew=skew,
                wire_x_shift=dx, with_phantom=False, stored_cache=stored_cache,
            )
            min_pair = min(min_pair, sol["wire_gap_mm"])
            min_R = min(min_R, sol["min_R_mm"])
            max_res = max(max_res, sol["res"])
        length_audit["lead_exit_x_shift_sensitivity"][f"dx_{dx:+.2f}mm"] = {
            "min_pairwise_jacket_mm": round(min_pair, 4),
            "min_R_mm": round(min_R, 3),
            "max_res": float(f"{max_res:.3e}"),
        }

    # 5. Contingency sweep if any Plate gap < 0.15 mm, real jacket penetration (< -0.005 mm), or minR < 3.0 mm
    needs_contingency = (
        worst_plate["gap_mm"] < 0.15
        or any(v["min_pairwise_jacket_rod_mm"] < -0.005 for v in mixed_trim_results.values())
        or any(v["min_plate_gap_mm"] < 0.15 for v in mixed_trim_results.values())
        or any(v["min_R_mm"] < 3.0 for v in mixed_trim_results.values())
    )
    contingency = {"triggered": needs_contingency, "candidates": []}
    if needs_contingency:
        for c_slack, c_skew in ((1.16, 0.20), (1.16, 0.40), (1.26, 0.30), (1.36, 0.30), (1.06, 0.30)):
            c_min_plate = 1e9
            c_min_pair_alt20 = 1e9
            c_min_R = 1e9
            for d, name in zip(FINGERS, SPREADS):
                lo, hi = routes.following(name)[0].limits
                for qv in (float(lo), 0.0, float(hi)):
                    sol = solve_crossing(name, qv, slack=c_slack, skew=c_skew, with_phantom=False, stored_cache=stored_cache)
                    c_min_R = min(c_min_R, sol["min_R_mm"])
                    q_pose = P.pose("neutral")
                    q_pose[name] = qv
                    mv = P.delta(q_pose)
                    F = P.drive_frame(name, q_pose)
                    xw = sol["x"] @ F[:3, :3].T + F[:3, 3]
                    w_all, _, _ = _wire_fcl_obj(xw[:, 2:-2, :], radius=R_WIRE, sides=8)
                    for p in plate_parts:
                        if p["link"] not in ("palm", name, f"{d}_mcp"):
                            continue
                        T = mv[p["link"]]
                        p_obj = fcl.CollisionObject(p["bvh"], fcl.Transform(T[:3, :3], T[:3, 3]))
                        res_p = fcl.DistanceResult()
                        c_min_plate = min(c_min_plate, float(fcl.distance(w_all, p_obj, req, res_p)))
                    sol_alt = solve_crossing(
                        name, qv, slack=c_slack, skew=c_skew, delta_L=(-0.20, 0.20, -0.20, 0.20),
                        with_phantom=False, stored_cache=stored_cache,
                    )
                    c_min_pair_alt20 = min(c_min_pair_alt20, sol_alt["wire_gap_mm"])
            contingency["candidates"].append({
                "slack": c_slack,
                "skew": c_skew,
                "min_plate_gap_mm": round(c_min_plate, 4),
                "min_pair_alt20_mm": round(c_min_pair_alt20, 4),
                "min_R_mm": round(c_min_R, 3),
            })

    report = {
        "schema": "hand20.spreadfit162.plate_audit.v1",
        "status": "NON_CERTIFYING_NOMINAL_CAD_ONLY",
        "candidate": {"slack": slack, "skew": skew, "trim_vs_base158_mm": round(slack - 1.76, 3), "phantom_outer_x": False},
        "distance_basis": {
            "wire_od_mm": OD,
            "wire_radius_mm": R_WIRE,
            "measurement": "Exact 3D FCL BVH triangle-to-tube surface gap from 0.63 mm OD wire jacket",
            "plate_tessellation_chord_mm": 0.06,
        },
        "plate_parts_built": [
            {"name": p["name"], "link": p["link"], "material": p["material"], "n_tris": p["n_tris"]}
            for p in plate_parts
        ],
        "plate_build_seconds": build_s,
        "poses_evaluated": list(pose_suite.keys()),
        "summary": {
            "worst_plate_gap": worst_plate,
            "worst_neighbor_spread_gap": worst_neighbor_spread,
            "worst_other_wire_gap": worst_other_wire,
            "min_mixed_trim_pair_rod_mm": min(v["min_pairwise_jacket_rod_mm"] for v in mixed_trim_results.values()),
            "min_mixed_trim_pair_fcl_mm": min(v["min_pairwise_jacket_fcl_mm"] for v in mixed_trim_results.values()),
            "min_mixed_trim_plate_mm": min(v["min_plate_gap_mm"] for v in mixed_trim_results.values()),
            "max_biarc_arc_length_delta_mm": max(
                length_audit["crossings"][n]["biarc_smoothing"][t]["max_abs_biarc_delta_mm"]
                for n in SPREADS for t in ("lo", "neutral", "hi")
            ),
            "max_biarc_centerline_dev_mm": max(
                length_audit["crossings"][n]["biarc_smoothing"][t]["max_centerline_dev_mm"]
                for n in SPREADS for t in ("lo", "neutral", "hi")
            ),
            "total_seconds": round(time.time() - t_start, 2),
        },
        "plate_clearances_by_pose": plate_results,
        "wire_clearances_by_pose": wire_results,
        "mixed_trim_sweep": mixed_trim_results,
        "length_and_biarc_audit": length_audit,
        "contingency": contingency,
    }
    if out_json is not None:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(json.dumps(report, indent=2) + "\n")
    return report


def main() -> int:
    ap = argparse.ArgumentParser(description="HAND20 Slim *_spread Plate + wire + mixed-trim + biarc audit.")
    ap.add_argument("--slack", type=float, default=1.16)
    ap.add_argument("--skew", type=float, default=0.30)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cache", type=Path, default=None, help="Optional local npz cache for Plate meshes.")
    args = ap.parse_args()
    rep = run_plate_audit(slack=args.slack, skew=args.skew, out_json=args.out, cache_path=args.cache)
    print(json.dumps(rep["summary"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
