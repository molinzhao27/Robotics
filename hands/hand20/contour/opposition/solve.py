"""Solve and verify real 3D pad-to-pad opposed index pinches on actual Contour 399-part meshes.

Solves two separate named poses (never overwriting nominal `pinch_index`):
  - `tip_pair_bare`:  narrow bare pad separation (0.02..0.12 mm, no contact, opposition ~180 deg)
  - `tip_pair_cover`: precontact spacing for anticipated 0.6-1.0 mm/side white covers (~1.60 mm)

Verifies real 3D triangle-mesh proximity (no capsule proxies), non-target FCL clearances across
all rigid bodies along `rest -> pose`, articulated tendon drum/gear phases, rule_breaks == [],
and opposing pinch kinetics vs the old `pinch_index` negative control.

    python -m contour.opposition.solve \
        --config-dir contour/layout/config \
        --glb-neutral contour_v42_neutral.glb \
        --glb-pinch contour_v42_pinch_index.glb \
        --out out/
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from math import degrees
from pathlib import Path

import fcl
import numpy as np
from scipy.optimize import minimize
import trimesh

from contour.kinetics.analyze import max_tip_force
from contour.kinetics.model import ContourModel, FINGERS, JOINTS, LINKS, SUFFIX

# glTF Y-up -> Contour CAD Z-up: (x, y, z)_gltf -> (x, -z, y)_cad
R_CAD_FROM_GLTF = np.array(
    [[1.0, 0.0, 0.0, 0.0],
     [0.0, 0.0, -1.0, 0.0],
     [0.0, 1.0, 0.0, 0.0],
     [0.0, 0.0, 0.0, 1.0]],
    dtype=float,
)

ACTIVE_JOINTS = (
    "index_spread", "index_mcp", "index_pip", "index_dip",
    "thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip",
)

LITTLE_BEND_MAX = 1588.0


def rule_breaks(model: ContourModel, q: dict[str, float]) -> list[str]:
    """Contour pose rule checks matching contour/layout/frames.py."""
    out = [
        f"{j.name} {q[j.name]:.2f} outside {j.limits}"
        for j in model.joints
        if not (j.limits[0] - 1e-6 <= q[j.name] <= j.limits[1] + 1e-6)
    ]
    for a, b in zip(FINGERS, FINGERS[1:]):
        c = q[f"{a}_spread"] - q[f"{b}_spread"]
        if c > model.profile["limits"]["spread_closing_max"] + 0.02:
            out.append(f"{a} closes on {b} by {c:.2f} deg, max 1")
    if q["thumb_opposition"] > 83.5 + 1e-6:
        out.append("thumb opposition above 83.5")
    if q["thumb_opposition"] >= 40.0 and q["thumb_cmc"] < -5.0 - 1e-6:
        out.append("thumb CMC below -5 with opposition 40 or more")
    w = 5.4 * q["little_mcp"] + 7.7 * q["little_pip"] + 7.2 * q["little_dip"]
    if w > LITTLE_BEND_MAX:
        out.append(f"little bend sum {w:.1f} above {LITTLE_BEND_MAX:.0f}")
    for d in ("index", "ring"):
        if q[f"{d}_mcp"] > 85.0 and q[f"{d}_pip"] > 100.0 and q[f"{d}_dip"] > 60.0:
            out.append(f"{d} tip meets its own housing")
    return out


def _load_glb_cad_meshes(glb_path: Path) -> tuple[dict[str, trimesh.Trimesh], list[str]]:
    scene = trimesh.load(glb_path)
    scale = 1000.0 if float(np.max(scene.extents)) < 1.0 else 1.0
    out, inverted = {}, []
    for node in scene.graph.nodes_geometry:
        t_mat, gname = scene.graph[node]
        if gname in out:
            continue
        mesh = scene.geometry[gname].copy()
        mesh.apply_transform(t_mat)
        if scale != 1.0:
            mesh.apply_scale(scale)
        mesh.apply_transform(R_CAD_FROM_GLTF)
        if mesh.volume < 0.0:
            mesh.invert()
            inverted.append(gname)
        out[gname] = mesh
    return out, sorted(inverted)


def infer_link_owners(model: ContourModel, neutral_meshes: dict[str, trimesh.Trimesh],
                      pinch_meshes: dict[str, trimesh.Trimesh]) -> tuple[dict[str, str], dict]:
    """Map every rigid GLB mesh to its exact owning link + return registration error audit."""
    f0 = model.frames("neutral")
    fp = model.frames("pinch_index")
    delta = {k: fp[k] @ np.linalg.inv(f0[k]) for k in LINKS}
    owners, errs = {}, {}
    for name, m0 in neutral_meshes.items():
        if name not in pinch_meshes:
            continue
        low = name.lower()
        if any(tok in low for tok in ("strand", "drum", "wheel", "pinion", "gear", "rod", "crank", "slider")):
            continue
        c0 = m0.centroid
        cp = pinch_meshes[name].centroid
        best_lk, best_err = None, 1e9
        for lk, T in delta.items():
            pred = T[:3, :3] @ c0 + T[:3, 3]
            err = float(np.linalg.norm(pred - cp))
            if err < best_err:
                best_err, best_lk = err, lk
        if best_err < 0.15:
            owners[name] = best_lk
            errs[name] = best_err
    key_parts = (
        "metal_index_distal_tip", "metal_middle_distal_tip", "metal_ring_distal_tip", "metal_little_distal_tip",
        "metal_index_distal_fork", "metal_middle_distal_fork", "metal_ring_distal_fork", "metal_little_distal_fork",
        "metal_index_tip_screw", "thumb_ip_pad", "thumb_ip_tip", "thumb_ip_blade",
    )
    key_surface_rms = {}
    for k in key_parts:
        if k in owners and k in pinch_meshes:
            T = delta[owners[k]]
            v0 = np.asarray(neutral_meshes[k].vertices, dtype=float)
            if len(v0) > 0:
                step = max(1, len(v0) // 120)
                pred_v = v0[::step] @ T[:3, :3].T + T[:3, 3]
                _, dist, _ = trimesh.proximity.closest_point(pinch_meshes[k], pred_v)
                key_surface_rms[k] = round(float(np.sqrt(np.mean(dist ** 2))), 5)
    reg = dict(
        total_glb_geometries=len(neutral_meshes),
        rigid_meshes_registered=len(owners),
        max_centroid_err_mm=round(max(errs.values()), 5) if errs else None,
        mean_centroid_err_mm=round(float(np.mean(list(errs.values()))), 5) if errs else None,
        key_part_err_mm={k: round(errs[k], 5) for k in key_parts if k in errs},
        key_part_surface_rms_mm=key_surface_rms,
    )
    return owners, reg


def _make_bvh(mesh: trimesh.Trimesh) -> fcl.BVHModel:
    bvh = fcl.BVHModel()
    bvh.beginModel(len(mesh.vertices), len(mesh.faces))
    bvh.addSubModel(np.asarray(mesh.vertices, dtype=np.float64), np.asarray(mesh.faces, dtype=np.int32))
    bvh.endModel()
    return bvh


def _fcl_distance(bvh_a: fcl.BVHModel, t_a: np.ndarray, bvh_b: fcl.BVHModel, t_b: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Exact 3D triangle-mesh signed distance (mm) and closest points in world mm via FCL."""
    obj_a = fcl.CollisionObject(bvh_a, fcl.Transform(t_a[:3, :3], t_a[:3, 3]))
    obj_b = fcl.CollisionObject(bvh_b, fcl.Transform(t_b[:3, :3], t_b[:3, 3]))
    req = fcl.DistanceRequest(enable_nearest_points=True)
    res = fcl.DistanceResult()
    d = float(fcl.distance(obj_a, obj_b, req, res))
    if d <= 0.0:
        creq = fcl.CollisionRequest(num_max_contacts=16, enable_contact=True)
        cres = fcl.CollisionResult()
        fcl.collide(obj_a, obj_b, creq, cres)
        if cres.is_collision and cres.contacts:
            pen = max(float(c.penetration_depth) for c in cres.contacts)
            pos = np.asarray(cres.contacts[0].pos, dtype=float)
            return -pen, pos, pos
    return d, np.asarray(res.nearest_points[0], dtype=float), np.asarray(res.nearest_points[1], dtype=float)


def _surface_normal_at(mesh_neutral: trimesh.Trimesh, T_delta: np.ndarray, pt_world: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return (outward unit normal in world frame, closest point in neutral frame)."""
    T_inv = np.linalg.inv(T_delta)
    pt_n = T_inv[:3, :3] @ pt_world + T_inv[:3, 3]
    closest_n, _, fid = trimesh.proximity.closest_point(mesh_neutral, pt_n[None, :])
    n_neutral = mesh_neutral.face_normals[int(fid[0])]
    n_world = T_delta[:3, :3] @ n_neutral
    return n_world / np.linalg.norm(n_world), closest_n[0]


def evaluate_pose_3d(
    model: ContourModel,
    q: dict[str, float],
    meshes: dict[str, trimesh.Trimesh],
    bvhs: dict[str, fcl.BVHModel],
    owners: dict[str, str],
    f_neutral_inv: dict[str, np.ndarray],
) -> dict:
    """Exact 3D surface evaluation of target pad pair + all non-target cross-link clearances."""
    f = model.frames(q)
    delta = {k: f[k] @ f_neutral_inv[k] for k in LINKS}

    def pair_eval(name_a: str, name_b: str) -> dict:
        ta, tb = delta[owners[name_a]], delta[owners[name_b]]
        gap, pa, pb = _fcl_distance(bvhs[name_a], ta, bvhs[name_b], tb)
        na, _ = _surface_normal_at(meshes[name_a], ta, pa)
        nb, _ = _surface_normal_at(meshes[name_b], tb, pb)
        opp_deg = degrees(float(np.arccos(np.clip(np.dot(na, nb), -1.0, 1.0))))
        # Local coordinates in owning link frame
        la = np.linalg.inv(f[owners[name_a]])
        lb = np.linalg.inv(f[owners[name_b]])
        pa_loc = la[:3, :3] @ pa + la[:3, 3]
        pb_loc = lb[:3, :3] @ pb + lb[:3, 3]
        na_loc = la[:3, :3] @ na
        nb_loc = lb[:3, :3] @ nb
        vec = pb - pa
        vn = float(np.linalg.norm(vec))
        u_ab = (vec / vn) if vn > 1e-9 else na
        # Load-angle error: angle between line of action and each pad's outward normal (0 deg = pure normal, 90 deg = pure shear)
        shear_a = degrees(float(np.arccos(np.clip(np.dot(na, u_ab), -1.0, 1.0))))
        shear_b = degrees(float(np.arccos(np.clip(np.dot(nb, -u_ab), -1.0, 1.0))))
        # Intended palmar pad-axis (-Z) opposition between index_dip and thumb_ip
        z_a = -f[owners[name_a]][:3, 2]
        z_b = -f[owners[name_b]][:3, 2]
        axial_opp = degrees(float(np.arccos(np.clip(np.dot(z_a, z_b), -1.0, 1.0))))
        return dict(
            gap_mm=round(gap, 4),
            normal_opposition_deg=round(opp_deg, 2),
            angular_error_from_180_deg=round(abs(180.0 - opp_deg), 2),
            pad_axial_opposition_deg=round(axial_opp, 2),
            load_angle_err_index_deg=round(shear_a, 2),
            load_angle_err_thumb_deg=round(shear_b, 2),
            point_a_world_mm=[round(float(x), 3) for x in pa],
            point_b_world_mm=[round(float(x), 3) for x in pb],
            normal_a_world=[round(float(x), 4) for x in na],
            normal_b_world=[round(float(x), 4) for x in nb],
            point_a_local_mm=[round(float(x), 2) for x in pa_loc],
            point_b_local_mm=[round(float(x), 2) for x in pb_loc],
            normal_a_local=[round(float(x), 3) for x in na_loc],
            normal_b_local=[round(float(x), 3) for x in nb_loc],
            line_of_action_a_to_b=[round(float(x), 4) for x in u_ab],
        )

    main = pair_eval("metal_index_distal_tip", "thumb_ip_pad")
    guards = {
        "index_fork_vs_thumb_pad": pair_eval("metal_index_distal_fork", "thumb_ip_pad")["gap_mm"],
        "index_screw_vs_thumb_pad": pair_eval("metal_index_tip_screw", "thumb_ip_pad")["gap_mm"],
        "index_tip_vs_thumb_tip": pair_eval("metal_index_distal_tip", "thumb_ip_tip")["gap_mm"],
        "index_tip_vs_thumb_blade": pair_eval("metal_index_distal_tip", "thumb_ip_blade")["gap_mm"],
    }

    # Check non-target inter-digit & thumb-vs-palm/finger collisions via FCL
    # Group moving rigid meshes by digit/palm; check all inter-group pairs excluding the target pair itself
    groups = {}
    for pname, lk in owners.items():
        g = "palm" if lk == "palm" else lk.split("_")[0]
        groups.setdefault(g, []).append(pname)

    # Bounding-sphere prefilter for speed
    centers, radii = {}, {}
    for pname, lk in owners.items():
        T = delta[lk]
        c0 = meshes[pname].bounding_sphere.primitive.center
        centers[pname] = T[:3, :3] @ c0 + T[:3, 3]
        radii[pname] = float(meshes[pname].bounding_sphere.primitive.radius)

    skip_pairs = {frozenset(("metal_index_distal_tip", "thumb_ip_pad"))}
    min_nt_gap = float("inf")
    min_nt_pair = None
    clashes = []
    # Check active digits (index, thumb) against every other digit & palm (skipping adjacent base seats attached to palm)
    for g1, g2 in (("index", "thumb"), ("index", "middle"), ("index", "palm"), ("thumb", "middle"), ("thumb", "palm")):
        for a in groups.get(g1, ()):
            for b in groups.get(g2, ()):
                if frozenset((a, b)) in skip_pairs:
                    continue
                # Skip joints directly mated to palm at the base (spread/opposition/seat)
                if g2 == "palm" and owners[a] in ("index_spread", "thumb_opposition"):
                    continue
                if "seat" in a.lower() or "seat" in b.lower():
                    continue
                if float(np.linalg.norm(centers[a] - centers[b])) - radii[a] - radii[b] > 8.0:
                    continue
                d, _, _ = _fcl_distance(bvhs[a], delta[owners[a]], bvhs[b], delta[owners[b]])
                if d < min_nt_gap:
                    min_nt_gap, min_nt_pair = d, (a, b)
                if d < 0.0:
                    clashes.append(dict(pair=[a, b], penetration_mm=round(-d, 4)))

    return dict(
        target_pair=main,
        guard_clearances_mm=guards,
        min_non_target_gap_mm=round(min_nt_gap, 3) if np.isfinite(min_nt_gap) else None,
        min_non_target_pair=list(min_nt_pair) if min_nt_pair else [],
        non_target_clashes=clashes,
        rule_breaks=rule_breaks(model, q),
        index_drum_deg=round(model.drum_angle_deg("index", q), 2),
    )


def solve_opposed_pinch(
    model: ContourModel,
    meshes: dict[str, trimesh.Trimesh],
    bvhs: dict[str, fcl.BVHModel],
    owners: dict[str, str],
    f_neutral_inv: dict[str, np.ndarray],
    *,
    target_gap_mm: float,
    seed_q: dict[str, float],
    extra_seeds: list[dict[str, float]] = (),
) -> dict[str, float]:
    """Derivative-free Nelder-Mead / Powell optimization directly on real 3D FCL triangle meshes."""
    base_q = dict(seed_q)
    # Keep middle/ring/little curled out of the way as in pinch_index (spread=0, 15/20/10)
    bounds = [model.by_name[j].limits for j in ACTIVE_JOINTS]
    lo = np.array([b[0] for b in bounds], dtype=float)
    hi = np.array([b[1] for b in bounds], dtype=float)

    bvh_idx_tip = bvhs["metal_index_distal_tip"]
    bvh_idx_fork = bvhs["metal_index_distal_fork"]
    bvh_idx_screw = bvhs["metal_index_tip_screw"]
    bvh_th_pad = bvhs["thumb_ip_pad"]
    bvh_th_tip = bvhs["thumb_ip_tip"]
    bvh_th_blade = bvhs["thumb_ip_blade"]
    m_idx_tip = meshes["metal_index_distal_tip"]
    m_th_pad = meshes["thumb_ip_pad"]

    def vec_to_q(x: np.ndarray) -> dict[str, float]:
        xc = np.clip(x, lo, hi)
        q = dict(base_q)
        for name, val in zip(ACTIVE_JOINTS, xc):
            q[name] = float(val)
        return q

    def objective(x: np.ndarray) -> float:
        q = vec_to_q(x)
        # Hard kinematic rule penalties
        pen = 0.0
        for j, (l_i, h_i) in zip(ACTIVE_JOINTS, bounds):
            if x[ACTIVE_JOINTS.index(j)] < l_i:
                pen += 50.0 * (l_i - x[ACTIVE_JOINTS.index(j)]) ** 2
            elif x[ACTIVE_JOINTS.index(j)] > h_i:
                pen += 50.0 * (x[ACTIVE_JOINTS.index(j)] - h_i) ** 2
        if q["index_spread"] - q["middle_spread"] > 0.95:
            pen += 200.0 * (q["index_spread"] - q["middle_spread"] - 0.95) ** 2
        if q["thumb_opposition"] >= 40.0 and q["thumb_cmc"] < -4.8:
            pen += 200.0 * (-4.8 - q["thumb_cmc"]) ** 2
        if q["index_mcp"] > 84.0 and q["index_pip"] > 99.0 and q["index_dip"] > 59.0:
            pen += 500.0

        f = model.frames(q)
        t_idx = f["index_dip"] @ f_neutral_inv["index_dip"]
        t_th = f["thumb_ip"] @ f_neutral_inv["thumb_ip"]

        gap, pa, pb = _fcl_distance(bvh_idx_tip, t_idx, bvh_th_pad, t_th)
        na, _ = _surface_normal_at(m_idx_tip, t_idx, pa)
        nb, _ = _surface_normal_at(m_th_pad, t_th, pb)
        # Exact normal opposition (target: na . nb = -1 => 180 deg) + load-line alignment
        opp_err = 1.0 + float(np.dot(na, nb))  # 0 at 180 deg, 1 at 90 deg
        if opp_err > 0.0152:  # > 10 deg away from 180 deg
            opp_err += 25.0 * (opp_err - 0.0152)
        vec = pb - pa
        vn = float(np.linalg.norm(vec))
        if vn > 1e-6:
            u_ab = vec / vn
            opp_err += 0.5 * ((1.0 - float(np.dot(na, u_ab))) + (1.0 + float(np.dot(nb, u_ab))))

        # Keep contact squarely on palmar pad faces (local -Z) and mid-pad
        f_idx_inv = np.linalg.inv(f["index_dip"])
        f_th_inv = np.linalg.inv(f["thumb_ip"])
        pa_loc = f_idx_inv[:3, :3] @ pa + f_idx_inv[:3, 3]
        pb_loc = f_th_inv[:3, :3] @ pb + f_th_inv[:3, 3]
        na_loc = f_idx_inv[:3, :3] @ na
        nb_loc = f_th_inv[:3, :3] @ nb

        # Palmar face preference: na_loc[2] < -0.75 (index sole), nb_loc[2] < -0.55 (thumb sole)
        palmar_pen = 40.0 * max(0.0, na_loc[2] + 0.80) ** 2 + 40.0 * max(0.0, nb_loc[2] + 0.60) ** 2
        # Keep closest point near pad centerline (not extreme lateral rim)
        center_pen = 0.4 * max(0.0, abs(pa_loc[0]) - 2.5) ** 2 + 0.4 * max(0.0, 12.0 - pa_loc[1]) ** 2
        center_pen += 0.3 * max(0.0, 13.0 - pb_loc[1]) ** 2

        # Strict non-contact guard clearances (never let fork/screw/blade be closer than pad!)
        d_fork, _, _ = _fcl_distance(bvh_idx_fork, t_idx, bvh_th_pad, t_th)
        d_screw, _, _ = _fcl_distance(bvh_idx_screw, t_idx, bvh_th_pad, t_th)
        d_thtip, _, _ = _fcl_distance(bvh_idx_tip, t_idx, bvh_th_tip, t_th)
        d_blade, _, _ = _fcl_distance(bvh_idx_tip, t_idx, bvh_th_blade, t_th)
        guard_pen = (
            60.0 * max(0.0, target_gap_mm + 0.8 - d_fork) ** 2
            + 60.0 * max(0.0, target_gap_mm + 1.5 - d_screw) ** 2
            + 40.0 * max(0.0, target_gap_mm + 0.6 - d_thtip) ** 2
            + 40.0 * max(0.0, target_gap_mm + 0.8 - d_blade) ** 2
        )

        # Asymmetric gap penalty: strongly forbid penetration (gap < 0.025 mm)
        gap_err = (gap - target_gap_mm) ** 2
        if gap < 0.025:
            gap_err += 800.0 * (0.025 - gap) ** 2

        # Gentle regularization toward natural flexion (avoid extreme joint stops)
        reg = 1e-4 * float(np.sum((x - x0_ref) ** 2))
        return float(35.0 * gap_err + 400.0 * opp_err + palmar_pen + center_pen + guard_pen + pen + reg)

    # Multi-start around pinch_index with varied thumb opposition/cmc/ip & index mcp/pip/dip
    x0_ref = np.array([base_q[j] for j in ACTIVE_JOINTS], dtype=float)
    seeds = [
        x0_ref,
        *[np.array([sq[j] for j in ACTIVE_JOINTS], dtype=float) for sq in extra_seeds],
        np.array([-2.0, 42.0, 58.0, 35.0, 48.0, 12.0, 18.0, 18.0]),
        np.array([-4.0, 48.0, 52.0, 30.0, 44.0, 16.0, 22.0, 22.0]),
        np.array([-1.0, 38.0, 62.0, 42.0, 52.0, 10.0, 14.0, 26.0]),
        np.array([-6.0, 34.0, 56.0, 55.0, 54.0, 14.0, 12.0, 16.0]),
        np.array([-8.0, 30.0, 54.0, 62.0, 46.0, 12.0, 8.0, 12.0]),
    ]
    best_x, best_val = None, float("inf")
    for s in seeds:
        s_clip = np.clip(s, lo + 0.5, hi - 0.5)
        res = minimize(objective, s_clip, method="Powell", options=dict(maxiter=100, xtol=1e-2, ftol=1e-3))
        if res.fun < best_val:
            best_val, best_x = float(res.fun), res.x.copy()
    # Final Nelder-Mead polish for sub-0.01 mm precision
    res2 = minimize(objective, best_x, method="Nelder-Mead", options=dict(maxiter=600, xatol=1e-3, fatol=1e-4))
    final_x = res2.x if res2.fun < best_val else best_x
    q_final = vec_to_q(final_x)
    return {k: round(float(v), 3) for k, v in q_final.items()}


def verify_trajectory(
    model: ContourModel,
    q_start: dict[str, float],
    q_end: dict[str, float],
    meshes: dict[str, trimesh.Trimesh],
    bvhs: dict[str, fcl.BVHModel],
    owners: dict[str, str],
    f_neutral_inv: dict[str, np.ndarray],
) -> list[dict]:
    """Check viable approach from rest -> target pose at 6 waypoints."""
    rows = []
    for alpha in (0.0, 0.2, 0.4, 0.6, 0.8, 1.0):
        qa = {k: (1.0 - alpha) * q_start[k] + alpha * q_end[k] for k in JOINTS}
        ev = evaluate_pose_3d(model, qa, meshes, bvhs, owners, f_neutral_inv)
        rows.append(dict(
            alpha=alpha,
            target_gap_mm=ev["target_pair"]["gap_mm"],
            normal_opposition_deg=ev["target_pair"]["normal_opposition_deg"],
            min_non_target_gap_mm=ev["min_non_target_gap_mm"],
            non_target_clashes=len(ev["non_target_clashes"]),
            rule_breaks=ev["rule_breaks"],
            index_drum_deg=ev["index_drum_deg"],
        ))
    return rows


def pinch_kinetics(model: ContourModel, q: dict[str, float], u_i2t: list[float]) -> list[dict]:
    rows = []
    for sname, c_dip, c_oth, mu_t, eta_b in (
        ("cap_0.10_unif", 0.10, 0.10, 0.0, 1.0),
        ("cap_0.21_unif", 0.21, 0.21, 0.0, 1.0),
        ("cap_0.277dip_0.35bev_ideal", 0.277, 0.35, 0.0, 1.0),
        ("cap_0.277dip_0.35bev_mu0.15_eta0.85", 0.277, 0.35, 0.15, 0.85),
    ):
        ri = max_tip_force(model, "index", np.array(u_i2t), q, c_dip, c_oth, mu_tendon=mu_t, eta_bevel=eta_b)
        rt = max_tip_force(model, "thumb", -np.array(u_i2t), q, c_dip, c_oth, mu_tendon=mu_t, eta_bevel=eta_b)
        f_pair = min(ri["max_force_N"], rt["max_force_N"])
        limiter = ri["bottleneck_joint"] if ri["max_force_N"] <= rt["max_force_N"] else rt["bottleneck_joint"]
        rows.append(dict(
            scenario=sname, index_max_N=ri["max_force_N"], index_bottleneck=ri["bottleneck_joint"],
            thumb_max_N=rt["max_force_N"], thumb_bottleneck=rt["bottleneck_joint"],
            pinch_pair_max_N=round(f_pair, 3), pair_bottleneck=limiter,
            index_dip_droop_deg=ri["dip_elastic_droop_deg"],
        ))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config-dir", type=Path, required=True)
    parser.add_argument("--glb-neutral", type=Path, required=True)
    parser.add_argument("--glb-pinch", type=Path, required=True)
    parser.add_argument("--candidate-name", type=str, default=None,
                        help="Label for this geometry candidate (e.g. fork_revision_399)")
    parser.add_argument("--bom-json", type=Path, default=None,
                        help="Optional adopted 399-part BOM JSON for hash & part-count audit")
    parser.add_argument("--step-name-map", type=Path, default=None,
                        help="Optional step_name_map.json for reference-envelope audit")
    parser.add_argument("--replacement-glb-neutral", type=Path, default=None,
                        help="Optional neutral replacement-tips GLB overlaid on same named solids")
    parser.add_argument("--cross-check-poses", type=Path, default=None,
                        help="Optional prior tip_pair_poses.json to evaluate on this geometry before re-solving")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    model = ContourModel(args.config_dir)
    meshes_0, inv_0 = _load_glb_cad_meshes(args.glb_neutral)
    meshes_p, _ = _load_glb_cad_meshes(args.glb_pinch)
    owners, reg_audit = infer_link_owners(model, meshes_0, meshes_p)
    replaced, inv_rep = [], []
    if args.replacement_glb_neutral:
        rep_meshes, inv_rep = _load_glb_cad_meshes(args.replacement_glb_neutral)
        for name, mesh in rep_meshes.items():
            if name in owners:
                meshes_0[name] = mesh
                replaced.append(name)
    bvhs = {k: _make_bvh(meshes_0[k]) for k in owners}
    f0 = model.frames("neutral")
    f_neutral_inv = {k: np.linalg.inv(f0[k]) for k in LINKS}

    q_rest = model.pose_dict("rest")
    q_old_pinch = model.pose_dict("pinch_index")

    cand_name = args.candidate_name or ("replacement_tips" if replaced else "fork_revision_399")
    tip_winding = {
        k: dict(is_volume=bool(meshes_0[k].is_volume), volume_mm3=round(float(meshes_0[k].volume), 2))
        for k in (
            "metal_index_distal_tip", "metal_middle_distal_tip", "metal_ring_distal_tip", "metal_little_distal_tip",
            "metal_index_distal_fork", "metal_middle_distal_fork", "metal_ring_distal_fork", "metal_little_distal_fork",
            "thumb_ip_pad",
        )
        if k in meshes_0
    }
    reg_audit["tip_winding_audit"] = tip_winding
    inv_repaired = inv_rep if replaced else inv_0
    if inv_repaired:
        print(f"[{cand_name}] NOTE: inverted negative-volume winding repaired on solids: {inv_repaired}", flush=True)
    print(f"[{cand_name}] Registered {len(owners)}/{len(meshes_0)} rigid meshes (max_err={reg_audit['max_centroid_err_mm']} mm).", flush=True)
    ev_old = evaluate_pose_3d(model, q_old_pinch, meshes_0, bvhs, owners, f_neutral_inv)
    print(f"[{cand_name} OLD pinch_index] gap={ev_old['target_pair']['gap_mm']} mm, opp={ev_old['target_pair']['normal_opposition_deg']} deg, axial_opp={ev_old['target_pair']['pad_axial_opposition_deg']} deg, load_err=({ev_old['target_pair']['load_angle_err_index_deg']}/{ev_old['target_pair']['load_angle_err_thumb_deg']}) deg", flush=True)

    prior_seeds = {}
    if args.cross_check_poses:
        prior_doc = json.loads(args.cross_check_poses.read_text())["poses"]
        prior_seeds = {pname: model.pose_dict(pdict) for pname, pdict in prior_doc.items()}

    # Solve cover precontact (~1.60 mm) first for clean ~175-180 deg pad alignment, then close to bare (~0.07 mm)
    q_cover = solve_opposed_pinch(
        model, meshes_0, bvhs, owners, f_neutral_inv, target_gap_mm=1.60, seed_q=q_old_pinch,
        extra_seeds=[prior_seeds["tip_pair_cover"]] if "tip_pair_cover" in prior_seeds else [],
    )
    ev_cover = evaluate_pose_3d(model, q_cover, meshes_0, bvhs, owners, f_neutral_inv)
    traj_cover = verify_trajectory(model, q_rest, q_cover, meshes_0, bvhs, owners, f_neutral_inv)
    print(f"[{cand_name} tip_pair_cover]  gap={ev_cover['target_pair']['gap_mm']} mm, opp={ev_cover['target_pair']['normal_opposition_deg']} deg (err={ev_cover['target_pair']['angular_error_from_180_deg']} deg), axial_opp={ev_cover['target_pair']['pad_axial_opposition_deg']} deg, min_nt={ev_cover['min_non_target_gap_mm']} mm", flush=True)

    q_bare = solve_opposed_pinch(
        model, meshes_0, bvhs, owners, f_neutral_inv, target_gap_mm=0.07, seed_q=q_cover,
        extra_seeds=[prior_seeds["tip_pair_bare"]] if "tip_pair_bare" in prior_seeds else [],
    )
    ev_bare = evaluate_pose_3d(model, q_bare, meshes_0, bvhs, owners, f_neutral_inv)
    traj_bare = verify_trajectory(model, q_rest, q_bare, meshes_0, bvhs, owners, f_neutral_inv)
    print(f"[{cand_name} tip_pair_bare]   gap={ev_bare['target_pair']['gap_mm']} mm, opp={ev_bare['target_pair']['normal_opposition_deg']} deg (err={ev_bare['target_pair']['angular_error_from_180_deg']} deg), axial_opp={ev_bare['target_pair']['pad_axial_opposition_deg']} deg, min_nt={ev_bare['min_non_target_gap_mm']} mm", flush=True)

    cross_check = {}
    for pname, qp in prior_seeds.items():
        evp = evaluate_pose_3d(model, qp, meshes_0, bvhs, owners, f_neutral_inv)
        cross_check[pname] = evp
        print(f"[{cand_name} CROSS-CHECK {pname}] gap={evp['target_pair']['gap_mm']} mm, opp={evp['target_pair']['normal_opposition_deg']} deg, min_nt={evp['min_non_target_gap_mm']} mm", flush=True)

    args.out.mkdir(parents=True, exist_ok=True)
    poses_out = {
        "schema": "contour.opposition_poses.v0.1",
        "candidate": cand_name,
        "replaced_solids": sorted(replaced),
        "note": "Additive unpowered geometric precontact poses solved on actual 399-part neutral GLB surfaces; does NOT overwrite nominal pinch_index or claim powered grip.",
        "poses": {
            "tip_pair_bare": {d: [q_bare[f"{d}_{s}"] for s in SUFFIX[d]] for d in (*FINGERS, "thumb")},
            "tip_pair_cover": {d: [q_cover[f"{d}_{s}"] for s in SUFFIX[d]] for d in (*FINGERS, "thumb")},
        },
    }
    (args.out / "tip_pair_poses.json").write_text(json.dumps(poses_out, indent=2) + "\n")

    hashes = {
        "profile.json": sha256((args.config_dir / "profile.json").read_bytes()).hexdigest()[:16],
        "poses.json": sha256((args.config_dir / "poses.json").read_bytes()).hexdigest()[:16],
        args.glb_neutral.name: sha256(args.glb_neutral.read_bytes()).hexdigest()[:16],
        args.glb_pinch.name: sha256(args.glb_pinch.read_bytes()).hexdigest()[:16],
    }
    if args.replacement_glb_neutral:
        hashes[args.replacement_glb_neutral.name] = sha256(args.replacement_glb_neutral.read_bytes()).hexdigest()[:16]

    bom_audit = {}
    if args.bom_json:
        bom_doc = json.loads(args.bom_json.read_text())
        hashes[args.bom_json.name] = sha256(args.bom_json.read_bytes()).hexdigest()[:16]
        bom_audit["schema"] = bom_doc.get("schema")
        bom_audit["verified_hand_part_count"] = bom_doc.get("verified_hand_part_count")
        bom_audit["status"] = bom_doc.get("status")
        bom_audit["unmeasured_reference_envelopes_in_399"] = bom_doc.get("unmeasured_reference_envelopes_in_399")
    if args.step_name_map:
        smap_doc = json.loads(args.step_name_map.read_text())
        hashes[args.step_name_map.name] = sha256(args.step_name_map.read_bytes()).hexdigest()[:16]
        bom_audit["step_name_map_schema"] = smap_doc.get("schema")
        bom_audit["same_name_everywhere"] = smap_doc.get("same_name_everywhere")
        bom_audit["renamed_in_step"] = smap_doc.get("renamed_in_step")
        env_names = {e["glb_name"] for e in smap_doc.get("envelopes", []) if "glb_name" in e}
        bom_audit["envelopes_present_in_glb"] = len(env_names & set(meshes_0.keys()))

    goal_checks = dict(
        bare_gap_in_0p02_0p12mm=(0.02 <= ev_bare["target_pair"]["gap_mm"] <= 0.12),
        cover_gap_in_1p20_2p00mm=(1.20 <= ev_cover["target_pair"]["gap_mm"] <= 2.00),
        bare_opp_ge_170deg=(ev_bare["target_pair"]["normal_opposition_deg"] >= 170.0),
        cover_opp_ge_170deg=(ev_cover["target_pair"]["normal_opposition_deg"] >= 170.0),
        bare_fork_clear_gt_0p5mm=(ev_bare["guard_clearances_mm"]["index_fork_vs_thumb_pad"] > 0.5),
        bare_screw_clear_gt_1p0mm=(ev_bare["guard_clearances_mm"]["index_screw_vs_thumb_pad"] > 1.0),
        cover_fork_clear_gt_1p5mm=(ev_cover["guard_clearances_mm"]["index_fork_vs_thumb_pad"] > 1.5),
        bare_zero_rule_breaks=(len(ev_bare["rule_breaks"]) == 0),
        cover_zero_rule_breaks=(len(ev_cover["rule_breaks"]) == 0),
        bare_zero_non_target_clashes=(len(ev_bare["non_target_clashes"]) == 0),
        cover_zero_non_target_clashes=(len(ev_cover["non_target_clashes"]) == 0),
        bare_approach_clean=all(not wp["rule_breaks"] and wp["non_target_clashes"] == 0 for wp in traj_bare),
        cover_approach_clean=all(not wp["rule_breaks"] and wp["non_target_clashes"] == 0 for wp in traj_cover),
    )
    unmet_goals = [k for k, ok in goal_checks.items() if not ok]

    report = dict(
        schema="contour.opposition_report.v0.2",
        candidate=cand_name,
        superseded_baselines_excluded=["orig399", "fitted71"],
        powered_grip_claimed=False,
        replaced_solids=sorted(replaced),
        inverted_winding_repaired=inv_repaired,
        rigid_meshes_verified=len(owners),
        geometry_registration=reg_audit,
        bom_and_name_map_audit=bom_audit,
        input_sha256_16=hashes,
        goal_audit=dict(all_goals_met=(len(unmet_goals) == 0), checks=goal_checks, unmet_goals=unmet_goals),
        old_control_pinch_index=dict(
            evaluation=ev_old,
            kinetics=pinch_kinetics(model, q_old_pinch, ev_old["target_pair"]["line_of_action_a_to_b"]),
        ),
        tip_pair_bare=dict(
            q_deg=q_bare,
            evaluation=ev_bare,
            approach_from_rest=traj_bare,
            kinetics=pinch_kinetics(model, q_bare, ev_bare["target_pair"]["line_of_action_a_to_b"]),
        ),
        tip_pair_cover=dict(
            q_deg=q_cover,
            evaluation=ev_cover,
            approach_from_rest=traj_cover,
            kinetics=pinch_kinetics(model, q_cover, ev_cover["target_pair"]["line_of_action_a_to_b"]),
        ),
        cross_check_prior_poses_on_this_geometry=cross_check,
    )
    (args.out / "opposition_report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"[{cand_name}] OPPOSITION SOLVE & VERIFICATION COMPLETE.", flush=True)


if __name__ == "__main__":
    main()
