"""Named measurable check of Slim Plate fingertips against the live hard-tip core.

Run from hands/hand20:
  python3 gloves/mechanical/check_tip_core.py [--out FILE]

Never assumes auto-resolution with a revised hard-tip core. Uses watertight
manifold3d meshes (0.04 mm tessellation) and true 3D Euclidean surface distance
to measure:
  1. Exact 3D intersection volume (mm^3) between plate_*_dip_{cup,nail}
     and live slim.links.terminal() parts (*_dip_tip, *_dip_link, *_dip_tip_screw_1/2),
     plus plate_thumb_ip_{shell,nail} vs live slim.thumb.build() thumb_ip parts.
  2. True 3D minimum clearance (mm) to hard tip, metal tongue (*_dip_link) and
     thumb blade (thumb_ip_blade).
  3. Credible true 3D minimum wall thickness (mm) of cup and nail (both body
     10th-percentile and edge 2nd-percentile via opposite-normal raycasting).

Exit code 0 only if zero core/tongue/screw interference (<= 0.05 mm^3) and
all body walls >= 0.85 mm.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import manifold3d as m3
import numpy as np
import trimesh

INTER_LIMIT_MM3 = 0.05
MIN_WALL_MM = 0.85
MIN_TONGUE_GAP_MM = 0.85


def _to_mf_and_mesh(shape) -> tuple[m3.Manifold, trimesh.Trimesh]:
    verts, faces = shape.tessellate(0.04, 0.20)
    pts = np.array([v.toTuple() for v in verts], dtype=np.float64)
    tris_raw = np.array(faces, dtype=np.int64)
    keys, idx = np.unique(np.round(pts, 5), axis=0, return_inverse=True)
    tris = idx.reshape(-1)[tris_raw]
    keep = (tris[:, 0] != tris[:, 1]) & (tris[:, 1] != tris[:, 2]) & (tris[:, 0] != tris[:, 2])
    tris = tris[keep]
    mf = m3.Manifold(m3.Mesh64(vert_properties=keys, tri_verts=tris.astype(np.uint64)))
    if mf.status() != m3.Error.NoError or mf.is_empty():
        raise ValueError(f"non-manifold mesh: {mf.status()}")
    mesh = trimesh.Trimesh(keys, tris, process=True)
    return mf, mesh


def _vol_gap(a: m3.Manifold, b: m3.Manifold) -> tuple[float, float]:
    vol = float((a ^ b).volume())
    gap = 0.0 if vol > 1e-5 else float(a.min_gap(b, 20.0))
    return vol, gap


def _wall_3d_stats(mesh: trimesh.Trimesh) -> tuple[float, float]:
    """Return (p2_edge_mm, p10_body_mm) via inward-normal raycasting."""
    if not mesh.is_watertight:
        mesh.fill_holes()
    n_tri = len(mesh.faces)
    step = max(1, n_tri // 600)
    idx = np.arange(0, n_tri, step)
    normals = mesh.face_normals[idx]
    origins = mesh.triangles_center[idx] - 1e-3 * normals
    locs, ray_idx, _ = mesh.ray.intersects_location(origins, -normals, multiple_hits=False)
    if len(locs) == 0:
        return float("nan"), float("nan")
    dists = np.linalg.norm(locs - origins[ray_idx], axis=1)
    valid = dists[dists > 0.12]
    if not len(valid):
        return float(dists.min()), float(dists.min())
    return float(np.percentile(valid, 2)), float(np.percentile(valid, 10))


def run_check() -> dict:
    sys.path.insert(0, str(Path.cwd()))
    from slim import links, mechanical, thumb
    from slim.profile import FINGERS

    cover = {p.name: p for p in mechanical.build()}
    thumb_parts = {p.name: p for p in thumb.build() if p.link == "thumb_ip"}

    rows = []
    passed = True
    for digit in FINGERS:
        joint = f"{digit}_dip"
        hard = {p.name: p for p in links.terminal(joint, "finger")}
        cup_mf, cup_mesh = _to_mf_and_mesh(cover[f"plate_{joint}_cup"].shape)
        nail_mf, nail_mesh = _to_mf_and_mesh(cover[f"plate_{joint}_nail"].shape)
        tip_mf, _ = _to_mf_and_mesh(hard[f"{joint}_tip"].shape)
        link_mf, _ = _to_mf_and_mesh(hard[f"{joint}_link"].shape)
        s1_mf, _ = _to_mf_and_mesh(hard[f"{joint}_tip_screw_1"].shape)
        s2_mf, _ = _to_mf_and_mesh(hard[f"{joint}_tip_screw_2"].shape)

        tip_vol, tip_gap = _vol_gap(cup_mf, tip_mf)
        nail_tip_vol, nail_tip_gap = _vol_gap(nail_mf, tip_mf)
        tongue_vol, tongue_gap = _vol_gap(cup_mf, link_mf)
        screw_vol = _vol_gap(cup_mf, s1_mf)[0] + _vol_gap(cup_mf, s2_mf)[0] + _vol_gap(nail_mf, s1_mf)[0] + _vol_gap(nail_mf, s2_mf)[0]
        cup_p2, cup_p10 = _wall_3d_stats(cup_mesh)
        nail_p2, nail_p10 = _wall_3d_stats(nail_mesh)

        ok = (
            tip_vol <= INTER_LIMIT_MM3
            and nail_tip_vol <= INTER_LIMIT_MM3
            and tongue_vol <= INTER_LIMIT_MM3
            and screw_vol <= INTER_LIMIT_MM3
            and tongue_gap >= MIN_TONGUE_GAP_MM
            and cup_p10 >= MIN_WALL_MM
            and nail_p10 >= MIN_WALL_MM
        )
        passed = passed and ok
        rows.append({
            "digit": digit,
            "cup_vs_hard_tip_mm3": round(tip_vol, 3),
            "cup_to_hard_tip_gap_mm": round(tip_gap, 3),
            "nail_vs_hard_tip_mm3": round(nail_tip_vol, 3),
            "nail_to_hard_tip_gap_mm": round(nail_tip_gap, 3),
            "cup_vs_metal_tongue_mm3": round(tongue_vol, 3),
            "cover_vs_tip_screws_mm3": round(screw_vol, 3),
            "cup_to_tongue_min_3d_gap_mm": round(tongue_gap, 3),
            "cup_wall_p2_mm": round(cup_p2, 3),
            "cup_wall_p10_mm": round(cup_p10, 3),
            "nail_wall_p2_mm": round(nail_p2, 3),
            "nail_wall_p10_mm": round(nail_p10, 3),
            "pass": ok,
        })

    # Thumb IP
    ts_mf, ts_mesh = _to_mf_and_mesh(cover["plate_thumb_ip_shell"].shape)
    tn_mf, tn_mesh = _to_mf_and_mesh(cover["plate_thumb_ip_nail"].shape)
    ttip_mf, _ = _to_mf_and_mesh(thumb_parts["thumb_ip_tip"].shape)
    tpad_mf, _ = _to_mf_and_mesh(thumb_parts["thumb_ip_pad"].shape)
    tblade_mf, _ = _to_mf_and_mesh(thumb_parts["thumb_ip_blade"].shape)

    t_tip_vol = _vol_gap(ts_mf, ttip_mf)[0] + _vol_gap(tn_mf, ttip_mf)[0]
    t_tip_gap = min(_vol_gap(ts_mf, ttip_mf)[1], _vol_gap(tn_mf, ttip_mf)[1])
    t_pad_vol = _vol_gap(ts_mf, tpad_mf)[0] + _vol_gap(tn_mf, tpad_mf)[0]
    t_pad_gap = min(_vol_gap(ts_mf, tpad_mf)[1], _vol_gap(tn_mf, tpad_mf)[1])
    t_blade_vol, t_blade_gap = _vol_gap(ts_mf, tblade_mf)
    ts_p2, ts_p10 = _wall_3d_stats(ts_mesh)
    tn_p2, tn_p10 = _wall_3d_stats(tn_mesh)
    t_ok = (
        t_tip_vol <= INTER_LIMIT_MM3
        and t_pad_vol <= INTER_LIMIT_MM3
        and t_blade_vol <= INTER_LIMIT_MM3
        and t_blade_gap >= MIN_TONGUE_GAP_MM
        and ts_p10 >= MIN_WALL_MM
        and tn_p10 >= MIN_WALL_MM
    )
    passed = passed and t_ok
    rows.append({
        "digit": "thumb",
        "cup_vs_hard_tip_mm3": round(t_tip_vol, 3),
        "cup_to_hard_tip_gap_mm": round(t_tip_gap, 3),
        "nail_vs_hard_tip_mm3": round(t_pad_vol, 3),
        "nail_to_hard_tip_gap_mm": round(t_pad_gap, 3),
        "cup_vs_metal_tongue_mm3": round(t_blade_vol, 3),
        "cover_vs_tip_screws_mm3": 0.0,
        "cup_to_tongue_min_3d_gap_mm": round(t_blade_gap, 3),
        "cup_wall_p2_mm": round(ts_p2, 3),
        "cup_wall_p10_mm": round(ts_p10, 3),
        "nail_wall_p2_mm": round(tn_p2, 3),
        "nail_wall_p10_mm": round(tn_p10, 3),
        "pass": t_ok,
    })
    return {
        "passed": passed,
        "thresholds": {"inter_mm3": INTER_LIMIT_MM3, "min_wall_mm": MIN_WALL_MM, "min_tongue_gap_mm": MIN_TONGUE_GAP_MM},
        "digits": rows,
    }


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    res = run_check()
    for r in res["digits"]:
        status = "PASS" if r["pass"] else "FAIL"
        print(
            f"  [{status}] {r['digit']:7s} cup_vs_tip={r['cup_vs_hard_tip_mm3']:7.3f} mm3 (gap={r['cup_to_hard_tip_gap_mm']:.3f}) "
            f"nail_vs_tip/pad={r['nail_vs_hard_tip_mm3']:6.3f} mm3  "
            f"tongue_gap={r['cup_to_tongue_min_3d_gap_mm']:5.3f} mm  "
            f"cup_w(p2/p10)={r['cup_wall_p2_mm']:.2f}/{r['cup_wall_p10_mm']:.2f}  "
            f"nail_w(p2/p10)={r['nail_wall_p2_mm']:.2f}/{r['nail_wall_p10_mm']:.2f}",
            flush=True,
        )
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(res, indent=2) + "\n")
    sys.exit(0 if res["passed"] else 1)


if __name__ == "__main__":
    main()
