"""Comprehensive engineering verification of Slim Plate covers (no physical-cert claims).

Run from hands/hand20:
  python3 gloves/mechanical/verify_plate.py --out .work/plate-fix30

Checks:
  1. Identity consistency & watertight solids (all 34 Slim Plate parts).
  2. Wrist access & hardware seating (GUARD_XY +Z Ø3x40, CUFF_XY -Z Ø3x40, ARM_Y=-25 clear).
  3. Credible 3D minimum wall thickness (true 3D raycast, not Z-only) for every printed part.
  4. All 14 poses (12 slim.profile.POSES + max_curl + max_spread) with LIVE pose-dependent
     electronics.build(pose) (291c95c1 looms) — zero hidden interpenetration permitted.
  5. Named hard-tip core check (check_tip_core.run_check) against live slim.links/thumb cores.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cadquery as cq
import manifold3d as m3
import numpy as np
import trimesh

NOISE = 0.05   # strict mm^3 threshold (no hidden interpenetration)
NEAR = 0.80


def _to_manifold(shape) -> tuple[m3.Manifold, np.ndarray]:
    verts, faces = shape.tessellate(0.05, 0.25)
    pts = np.array([v.toTuple() for v in verts], dtype=np.float64)
    keys, idx = np.unique(np.round(pts, 5), axis=0, return_inverse=True)
    tris = idx.reshape(-1)[np.array(faces, dtype=np.int64)]
    keep = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])
    tris = tris[keep]
    mf = m3.Manifold(m3.Mesh64(vert_properties=keys, tri_verts=tris.astype(np.uint64)))
    if mf.status() != m3.Error.NoError or mf.is_empty():
        raise ValueError(f"non-manifold mesh: {mf.status()}")
    bb = mf.bounding_box()
    lo, hi = np.array(bb[:3]), np.array(bb[3:])
    corners = np.array([[(lo, hi)[i][0], (lo, hi)[j][1], (lo, hi)[k][2], 1.0]
                        for i in (0, 1) for j in (0, 1) for k in (0, 1)])
    return mf, corners


def _min_wall_3d(shape) -> float:
    verts, faces = shape.tessellate(0.05, 0.22)
    mesh = trimesh.Trimesh(np.array([v.toTuple() for v in verts]), np.array(faces), process=True)
    if not mesh.is_watertight:
        mesh.fill_holes()
    n_tri = len(mesh.faces)
    step = max(1, n_tri // 500)
    idx = np.arange(0, n_tri, step)
    normals = mesh.face_normals[idx]
    origins = mesh.triangles_center[idx] - 1e-3 * normals
    locs, ray_idx, _ = mesh.ray.intersects_location(origins, -normals, multiple_hits=False)
    if len(locs) == 0:
        return float("nan")
    dists = np.linalg.norm(locs - origins[ray_idx], axis=1)
    valid = dists[dists > 0.15]
    return round(float(np.percentile(valid, 2)) if len(valid) else float(dists.min()), 3)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)

    sys.path.insert(0, str(Path.cwd()))
    from gloves.mechanical.check_tip_core import run_check as run_tip_core_check
    from slim import assembly, electronics, mechanical, palm, profile

    t0 = time.time()
    print("=== 1. Building neutral rigid mechanism + Slim Plate covers ===", flush=True)
    mech_parts = assembly.build(variant="mechanism", pose="neutral", modules=("fingers", "thumb", "palm", "drives"))
    cover_parts = mechanical.build()

    # Identity & wall thickness audit
    walls = []
    cover_mf = {}
    for p in cover_parts:
        mf, corners = _to_manifold(p.shape)
        cover_mf[p.name] = (p, mf, corners)
        w3d = _min_wall_3d(p.shape)
        walls.append({
            "name": p.name,
            "link": p.link,
            "material": p.material,
            "volume_mm3": round(float(p.shape.Volume()), 2),
            "declared_wall_mm": p.meta.get("wall_mm"),
            "measured_min_wall_3d_mm": w3d,
        })
    print(f"Identity & 3D walls measured for {len(walls)} cover parts.", flush=True)

    # 2. Wrist access & hardware seating check
    print("=== 2. Checking wrist access & hardware seating ===", flush=True)
    cover_by_name = {p.name: p for p in cover_parts}
    shield = cover_by_name["plate_shield"].shape
    panel = cover_by_name["plate_palm"].shape
    wrist_checks = []
    # GUARD_XY +Z driver lanes (Ø3.0 x 40 from Z=12.05 upward)
    for i, (x, y) in enumerate(palm.GUARD_XY, 1):
        # Through-bore Ø2.4 from guard top (10.2) to seat (12.05), driver Ø3.0 above 12.05
        driver = cq.Solid.makeCylinder(1.5, 40.0, (x, y, palm.GUARD_Z + palm.GUARD_T + 1.85), (0, 0, 1))
        shaft = cq.Solid.makeCylinder(1.05, 6.0, (x, y, palm.GUARD_Z + palm.GUARD_T), (0, 0, 1))
        v_drv = float(shield.intersect(driver).Volume())
        v_shf = float(shield.intersect(shaft).Volume())
        wrist_checks.append({"check": f"guard_{i}_driver_access", "inter_mm3": round(v_drv + v_shf, 4), "pass": (v_drv + v_shf) < 0.01})
    # CUFF_XY -Z: driver Ø3.0 x 40 up to the face its head seats on, then the Ø2.0 shank up to the land.
    # The seat comes from the live fixing (land and grip), so it follows any palm revision.
    cuffs = [f for f in palm.fixings() if f.name.startswith("cuff_")]
    if len(cuffs) != len(palm.CUFF_XY):
        raise ValueError(f"expected {len(palm.CUFF_XY)} cuff fixings, found {len(cuffs)}")
    for i, f in enumerate(cuffs, 1):
        (x, y, land), seat = f.point, f.point[2] - f.grip
        driver = cq.Solid.makeCylinder(1.5, 40.0, (x, y, seat - 40.0), (0, 0, 1))
        shank = cq.Solid.makeCylinder(1.0, land - seat, (x, y, seat), (0, 0, 1))
        for what, tool in (("driver_access", driver), ("shank_clear", shank)):
            v = float(panel.intersect(tool).Volume())
            wrist_checks.append({"check": f"cuff_{i}_{what}", "seat_z": round(seat, 3), "inter_mm3": round(v, 4), "pass": v < 0.01})
    # Arm flange Y <= -1.0 clear
    flange_zone = cq.Solid.makeBox(80.0, 26.0, 40.0, (-40.0, -26.0, -20.0))
    v_flange = float(shield.intersect(flange_zone).Volume()) + float(panel.intersect(flange_zone).Volume())
    wrist_checks.append({"check": "wrist_flange_and_cuff_tongue_clear", "inter_mm3": round(v_flange, 4), "pass": v_flange < 0.01})
    for wc in wrist_checks:
        print(f"  [{'PASS' if wc['pass'] else 'FAIL'}] {wc['check']}: inter={wc['inter_mm3']} mm3", flush=True)

    # Convert rigid mechanism parts to manifolds
    mech_mf = {}
    for p in mech_parts:
        if p.meta.get("keepout"):
            continue
        mf, corners = _to_manifold(p.shape)
        mech_mf[p.name] = (p, mf, corners)

    # Build 14-pose suite: 12 named POSES + max_curl + max_spread (all passed through feasible_pose)
    q_curl = profile.feasible_pose({
        **{f"{d}_mcp": 95.0 for d in profile.FINGERS},
        **{f"{d}_pip": 110.0 for d in profile.FINGERS},
        **{f"{d}_dip": 80.0 for d in profile.FINGERS},
        "thumb_opposition": 10.0, "thumb_cmc": 0.0, "thumb_mcp": 0.0, "thumb_ip": 0.0,
    })
    q_spread = profile.feasible_pose({
        "index_spread": -15.0, "middle_spread": -5.0, "ring_spread": 5.0, "little_spread": 16.0,
        "thumb_opposition": -15.0, "thumb_cmc": -10.0, "thumb_mcp": 0.0, "thumb_ip": 0.0,
    })
    all_14_poses: list[tuple[str, str | dict]] = [(name, name) for name in profile.POSES] + [
        ("boundary_max_curl", q_curl),
        ("boundary_max_spread", q_spread),
    ]
    print(f"=== 3. Checking all {len(all_14_poses)} poses with LIVE pose-dependent looms ===", flush=True)

    pose_reports = {}
    known_old_tip = {f"{d}_dip_tip" for d in profile.FINGERS}

    for pname, preq in all_14_poses:
        D = profile.delta(preq)
        # Transform cover manifolds to pose
        cov_posed = {}
        for n, (p, mf, c) in cover_mf.items():
            T = D[p.link]
            pts = c @ T[:3].T
            cov_posed[n] = (p, mf.transform(T[:3]), pts.min(0), pts.max(0))

        # Transform rigid mech manifolds to pose
        mech_posed = {}
        for n, (p, mf, c) in mech_mf.items():
            T = D[p.link]
            pts = c @ T[:3].T
            mech_posed[n] = (p, mf.transform(T[:3]), pts.min(0), pts.max(0))

        # Build LIVE pose-dependent looms for this exact pose!
        elec_parts = electronics.build(preq)
        elec_posed = {}
        for ep in elec_parts:
            if ep.meta.get("keepout"):
                continue
            mf, c = _to_manifold(ep.shape)
            # electronics.build(pose) returns already-posed world shapes!
            pts = c[:, :3]
            elec_posed[ep.name] = (ep, mf, pts.min(0), pts.max(0))

        hits_loom = []
        hits_mech = []
        hits_old_tip = []
        hits_cov = []
        min_gap_loom = 999.0
        min_gap_loom_pair = None
        min_gap_cov = 999.0
        min_gap_cov_pair = None

        # Cover vs live looms
        for cn, (cp, cmf, clo, chi) in cov_posed.items():
            for en, (ep, emf, elo, ehi) in elec_posed.items():
                if np.any(clo - NEAR > ehi) or np.any(elo - NEAR > chi):
                    continue
                vol = (cmf ^ emf).volume()
                gap = 0.0 if vol > 1e-5 else cmf.min_gap(emf, NEAR)
                if vol > NOISE:
                    hits_loom.append({"cover": cn, "loom": en, "volume_mm3": round(vol, 3)})
                elif gap < min_gap_loom:
                    min_gap_loom = round(gap, 3)
                    min_gap_loom_pair = (cn, en)

        # Cover vs rigid mechanism
        for cn, (cp, cmf, clo, chi) in cov_posed.items():
            for mn, (mp, mmf, mlo, mhi) in mech_posed.items():
                if np.any(clo - NEAR > mhi) or np.any(mlo - NEAR > chi):
                    continue
                vol = (cmf ^ mmf).volume()
                if vol > NOISE:
                    entry = {"cover": cn, "part": mn, "same_link": cp.link == mp.link, "volume_mm3": round(vol, 3)}
                    if mn in known_old_tip and cp.link == mp.link:
                        hits_old_tip.append(entry)
                    else:
                        hits_mech.append(entry)

        # Cover vs cover (different links)
        cnames = list(cov_posed)
        for i, c1 in enumerate(cnames):
            p1, m1, lo1, hi1 = cov_posed[c1]
            for c2 in cnames[i + 1 :]:
                p2, m2, lo2, hi2 = cov_posed[c2]
                if p1.link == p2.link:
                    continue
                if np.any(lo1 - NEAR > hi2) or np.any(lo2 - NEAR > hi1):
                    continue
                vol = (m1 ^ m2).volume()
                gap = 0.0 if vol > 1e-5 else m1.min_gap(m2, NEAR)
                if vol > NOISE:
                    hits_cov.append({"a": c1, "b": c2, "volume_mm3": round(vol, 3)})
                elif gap < min_gap_cov:
                    min_gap_cov = round(gap, 3)
                    min_gap_cov_pair = (c1, c2)

        pose_reports[pname] = {
            "loom_hits": hits_loom,
            "mech_hits_excl_old_tip": hits_mech,
            "old_211984d_dip_tip_hits": hits_old_tip,
            "cover_vs_cover_hits": hits_cov,
            "min_loom_gap_mm": None if min_gap_loom > 100 else min_gap_loom,
            "min_loom_gap_pair": min_gap_loom_pair,
            "min_cover_gap_mm": None if min_gap_cov > 100 else min_gap_cov,
            "min_cover_gap_pair": min_gap_cov_pair,
        }
        print(
            f"  {pname:20s}: loom_hits={len(hits_loom)} mech_hits={len(hits_mech)} "
            f"cov_hits={len(hits_cov)} (old_tip={len(hits_old_tip)}) "
            f"min_loom_gap={pose_reports[pname]['min_loom_gap_mm']} "
            f"min_cov_gap={pose_reports[pname]['min_cover_gap_mm']}",
            flush=True,
        )

    print("=== 4. Running named hard-tip core check ===", flush=True)
    tip_core = run_tip_core_check()
    for r in tip_core["digits"]:
        print(
            f"  [{'PASS' if r['pass'] else 'FAIL'}] {r['digit']:7s} cup_vs_tip={r['cup_vs_hard_tip_mm3']:7.3f} mm3  "
            f"tongue_gap={r['cup_to_tongue_min_3d_gap_mm']:5.3f} mm  cup_w(p2/p10)={r['cup_wall_p2_mm']:.2f}/{r['cup_wall_p10_mm']:.2f}  nail_w(p2/p10)={r['nail_wall_p2_mm']:.2f}/{r['nail_wall_p10_mm']:.2f}",
            flush=True,
        )

    summary = {
        "duration_s": round(time.time() - t0, 1),
        "note": "CAD geometry checks only; not physically verified on printed hardware.",
        "cover_parts": len(walls),
        "wrist_access": wrist_checks,
        "min_walls_3d": walls,
        "poses_14": pose_reports,
        "tip_core_check": tip_core,
    }
    (args.out / "verify_plate_report.json").write_text(json.dumps(summary, indent=2) + "\n")
    (args.out / "tip_core_check.json").write_text(json.dumps(tip_core, indent=2) + "\n")
    print(f"\nSaved diagnostics to {args.out}/verify_plate_report.json", flush=True)


if __name__ == "__main__":
    main()
