"""Independent STEP/STL readback, true 3D formation-gap audit, FCL registration & Panel A proof.

Verifies exported tip_mold artifacts against frozen approved_curves.json and
actual middle tip44 (slim.tipshape.finger_tip_form(26.187)).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GCPnts import GCPnts_UniformAbscissa
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

from qualification.tip_mold.build import (  # noqa: E402
    SPEC,
    build_outer_sleeve_cavity_anatomical,
    load_frozen_curves,
    to_print_mandrel,
    to_print_mold_neg,
    to_print_mold_pos,
)
from slim.tipshape import finger_tip_form  # noqa: E402


def _seg_dist_pt(pt: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    t = float(np.clip(np.dot(pt - a, ab) / max(float(np.dot(ab, ab)), 1e-12), 0.0, 1.0))
    return float(np.linalg.norm(pt - (a + t * ab)))


def _rect_dist_pt(pt: np.ndarray, y0: float, y1: float, z0: float, z1: float) -> float:
    dy = max(y0 - float(pt[0]), 0.0, float(pt[0]) - y1)
    dz = max(z0 - float(pt[1]), 0.0, float(pt[1]) - z1)
    return float(math.hypot(dy, dz))


def check_void_wall_clearance(
    spec: dict[str, Any],
    ref: dict[str, Any] | None = None,
    min_wall_mm: float = 1.25,
    min_mouth_wall_mm: float = 0.90,
) -> dict[str, Any]:
    """Audit solid PETG wall thickness between ALL negative voids and mold exterior walls.

    Checks every cone socket (both full-depth r_b_sock and mouth-chamfer r_b_sock + c_m)
    and every M3 clamp hole against: each other, mandrel base & shank pockets, outer
    sleeve cavity, pour channel, apex vent, dorsal bleeder vent, and exterior walls.
    """
    if ref is None:
        ref = load_frozen_curves()
    outer = ref["medial"]["outer"]
    y_ref = np.asarray(outer["y_mm"], dtype=float)
    zd_ref = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_ref = np.asarray(outer["z_palmar_mm"], dtype=float)
    mask_s = y_ref >= float(spec["sleeve_y_start_mm"])
    cav_yz = np.r_[
        np.column_stack([y_ref[mask_s], zd_ref[mask_s]]),
        np.column_stack([y_ref[mask_s][::-1], zp_ref[mask_s][::-1]]),
    ]

    cones = [np.asarray(p, dtype=float) for p in spec["cone_positions_yz_mm"]]
    clamps = [np.asarray(p, dtype=float) for p in spec["clamp_positions_yz_mm"]]
    r_sock = float(spec["cone_base_r_mm"]) + float(spec["cone_radial_clearance_mm"])
    r_mouth = r_sock + float(spec.get("cone_mouth_chamfer_mm", 0.0))
    r_clamp = float(spec["clamp_hole_r_mm"])
    y_lo, y_hi = [float(v) for v in spec["mold_y_range_mm"]]
    z_lo, z_hi = [float(v) for v in spec["mold_z_range_mm"]]
    zp_ch = float(spec["pour_channel_z_mm"])
    r_ch = float(spec["pour_channel_r_mm"])
    dv_z = float(spec.get("dorsal_vent_z_mm", 9.6))
    dv_r = float(spec["dorsal_vent_r_mm"])
    m_clr = float(spec["mandrel_radial_clearance_mm"])
    m_ax = float(spec["mandrel_axial_clearance_mm"])
    base_y = float(spec["mandrel_base_y_mm"]) + m_ax
    base_hz = float(spec["mandrel_base_half_z_mm"]) + m_clr
    sh_z0 = float(spec["mandrel_shank_z_range_mm"][0]) - m_clr
    sh_z1 = float(spec["mandrel_shank_z_range_mm"][1]) + m_clr
    y_tip = float(spec["sleeve_y_start_mm"])
    l3 = float(spec["L3_mm"])

    violations: dict[str, float] = {}
    worst_pair = ("", 999.0)

    def record_pair(name: str, wall: float, limit: float = min_wall_mm) -> None:
        nonlocal worst_pair
        if limit == min_wall_mm and wall < worst_pair[1]:
            worst_pair = (name, wall)
        if wall < limit:
            violations[name] = round(wall, 3)

    # Cone-vs-clamp and cone-vs-cone (full-depth socket + mouth chamfer)
    for i, c in enumerate(cones):
        for j, h in enumerate(clamps):
            dist = float(np.linalg.norm(c - h))
            record_pair(f"cone[{i}]_vs_clamp[{j}]", dist - (r_sock + r_clamp), min_wall_mm)
            if r_mouth > r_sock:
                record_pair(f"cone_mouth[{i}]_vs_clamp[{j}]", dist - (r_mouth + r_clamp), min_mouth_wall_mm)
        for j in range(i + 1, len(cones)):
            dist = float(np.linalg.norm(c - cones[j]))
            record_pair(f"cone[{i}]_vs_cone[{j}]", dist - 2.0 * r_sock, min_wall_mm)

    # Every cone & clamp against mandrel pockets, sleeve cavity, fluid channels, and exterior faces
    for kind, pts, rad in (("cone", cones, r_sock), ("clamp", clamps, r_clamp)):
        for i, p in enumerate(pts):
            record_pair(f"{kind}[{i}]_vs_mandrel_base", _rect_dist_pt(p, 0.0, base_y, -base_hz, base_hz) - rad)
            record_pair(f"{kind}[{i}]_vs_mandrel_shank", _rect_dist_pt(p, float(spec["mandrel_base_y_mm"]), y_tip, sh_z0, sh_z1) - rad)
            record_pair(f"{kind}[{i}]_vs_sleeve_cavity", float(np.min(np.linalg.norm(cav_yz - p[None, :], axis=1))) - rad)
            record_pair(f"{kind}[{i}]_vs_pour_channel", _seg_dist_pt(p, np.array([12.8, zp_ch]), np.array([y_hi, zp_ch])) - (rad + r_ch))
            record_pair(f"{kind}[{i}]_vs_apex_vent", _seg_dist_pt(p, np.array([l3, 4.0]), np.array([y_hi, 4.0])) - (rad + float(spec["apex_vent_r_mm"])))
            record_pair(f"{kind}[{i}]_vs_dorsal_vent", _seg_dist_pt(p, np.array([13.3, dv_z]), np.array([y_hi, dv_z])) - (rad + dv_r))
            record_pair(f"{kind}[{i}]_vs_y_min", float(p[0]) - y_lo - rad)
            record_pair(f"{kind}[{i}]_vs_y_max", y_hi - float(p[0]) - rad)
            record_pair(f"{kind}[{i}]_vs_z_min", float(p[1]) - z_lo - rad)
            record_pair(f"{kind}[{i}]_vs_z_max", z_hi - float(p[1]) - rad)

    return {
        "passed": len(violations) == 0,
        "min_wall_limit_mm": min_wall_mm,
        "min_mouth_wall_limit_mm": min_mouth_wall_mm,
        "worst_pair": worst_pair[0],
        "worst_wall_mm": round(worst_pair[1], 3),
        "violations": violations,
    }


def _nearest_segment_dist(query_2d: np.ndarray, ref_2d: np.ndarray, closed: bool = False) -> np.ndarray:
    p0 = ref_2d if closed else ref_2d[:-1]
    p1 = np.roll(ref_2d, -1, axis=0) if closed else ref_2d[1:]
    seg = p1 - p0
    seg_len2 = np.sum(seg * seg, axis=1)
    w = query_2d[:, None, :] - p0[None, :, :]
    t = np.clip(np.sum(w * seg[None, :, :], axis=2) / np.maximum(seg_len2[None, :], 1e-18), 0.0, 1.0)
    proj = p0[None, :, :] + t[:, :, None] * seg[None, :, :]
    return np.sqrt(np.min(np.sum((query_2d[:, None, :] - proj) ** 2, axis=2), axis=1))


def _check_overhangs(mesh: trimesh.Trimesh, z_floor_skip: float = 0.45, max_deg: float = 45.0) -> dict[str, Any]:
    centroids = mesh.triangles_center
    normals = mesh.face_normals
    areas = mesh.area_faces
    mask = (centroids[:, 2] > z_floor_skip) & (normals[:, 2] < -math.cos(math.radians(max_deg)))
    area = float(np.sum(areas[mask])) if np.any(mask) else 0.0
    return {
        "overhang_gt_45_face_count": int(np.sum(mask)),
        "overhang_gt_45_area_mm2": round(area, 3),
    }


def _reconstruct_anatomical_meshes(
    mandrel_stl: trimesh.Trimesh,
    pos_stl: trimesh.Trimesh,
    neg_stl: trimesh.Trimesh,
) -> tuple[trimesh.Trimesh, trimesh.Trimesh, trimesh.Trimesh]:
    """Invert the exact rigid print-bed transforms from build.py back to assembled anatomical frame."""
    hx = SPEC["mold_half_thickness_x_mm"]
    y0, y1 = SPEC["mold_y_range_mm"]
    z0, z1 = SPEC["mold_z_range_mm"]

    # Mandrel: print_bed = (-x_anat + x_mid, z_anat - z_min, y_anat)
    # Base is symmetric in x and z ([-11,+11], [-9,+9]), y starts at 0.
    mb = mandrel_stl.bounds
    xm_mid = 0.5 * (mb[0, 0] + mb[1, 0])
    ym_mid = 0.5 * (mb[0, 1] + mb[1, 1])
    vm = np.column_stack([
        -(mandrel_stl.vertices[:, 0] - xm_mid),
        mandrel_stl.vertices[:, 2] - mb[0, 2],
        mandrel_stl.vertices[:, 1] - ym_mid,
    ])
    m_anat = trimesh.Trimesh(vertices=vm, faces=mandrel_stl.faces, process=False)

    # mold_half_pos: to_print_mold_pos rotated +90 deg about Y: (x, y, z) -> (z, y, -x)
    # Placed on bed: x_bed = z - z0, y_bed = y - y0, z_bed = -x + hx (since x in [-2, +16] with cones, wait:
    # outer back is x=+16 => z_bed=0! Cones protrude to x=-2 => z_bed = 16 - (-2) = 18 mm!)
    pb = pos_stl.bounds
    vp = np.column_stack([
        hx - (pos_stl.vertices[:, 2] - pb[0, 2]),
        (pos_stl.vertices[:, 1] - pb[0, 1]) + y0,
        (pos_stl.vertices[:, 0] - pb[0, 0]) + z0,
    ])
    p_anat = trimesh.Trimesh(vertices=vp, faces=pos_stl.faces, process=False)

    # mold_half_neg: to_print_mold_neg rotated -90 deg about Y: (x, y, z) -> (-z, y, x)
    # Placed on bed: x_bed = -z + z1, y_bed = y - y0, z_bed = x + hx (x=-16 -> z_bed=0, x=0 -> z_bed=16)
    nb = neg_stl.bounds
    vn = np.column_stack([
        (neg_stl.vertices[:, 2] - nb[0, 2]) - hx,
        (neg_stl.vertices[:, 1] - nb[0, 1]) + y0,
        z1 - (neg_stl.vertices[:, 0] - nb[0, 0]),
    ])
    n_anat = trimesh.Trimesh(vertices=vn, faces=neg_stl.faces, process=False)
    return m_anat, p_anat, n_anat


def _sample_brep_section(shape: cq.Shape, origin: tuple[float, float, float], normal: tuple[float, float, float], step_mm: float = 0.25) -> np.ndarray:
    pln = gp_Pln(gp_Pnt(*origin), gp_Dir(*normal))
    sec = BRepAlgoAPI_Section(shape.wrapped, pln, False)
    sec.Approximation(True)
    sec.Build()
    pts: list[list[float]] = []
    exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        curve = BRepAdaptor_Curve(edge)
        if curve.LastParameter() - curve.FirstParameter() > 1e-6:
            disc = GCPnts_UniformAbscissa(curve, step_mm)
            if disc.IsDone() and disc.NbPoints() >= 2:
                for i in range(1, disc.NbPoints() + 1):
                    p = curve.Value(disc.Parameter(i))
                    pts.append([p.X(), p.Y(), p.Z()])
        exp.Next()
    return np.asarray(pts, dtype=float)


def verify_all(out_dir: Path) -> dict[str, Any]:
    ref = load_frozen_curves()
    l3 = float(ref["constants"]["L3_mm"])
    apex_z = float(ref["constants"]["outer_apex_mm"][1])
    y_start = SPEC["sleeve_y_start_mm"]

    outer = ref["medial"]["outer"]
    y_ref = np.asarray(outer["y_mm"], dtype=float)
    zd_ref = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_ref = np.asarray(outer["z_palmar_mm"], dtype=float)
    mask_sleeve = y_ref >= y_start
    dorsal_ref_2d = np.column_stack([y_ref[mask_sleeve], zd_ref[mask_sleeve]])
    palmar_ref_2d = np.column_stack([y_ref[mask_sleeve], zp_ref[mask_sleeve]])

    report: dict[str, Any] = {"checks": {}, "parts": {}, "formation_gap_3d": {}, "all_passed": True}

    def record(name: str, passed: bool, detail: dict[str, Any]) -> None:
        report["checks"][name] = {"passed": bool(passed), **detail}
        if not passed:
            report["all_passed"] = False

    # 0. Exhaustive void-to-void & cone-to-pocket wall clearance check (>= 1.25 mm solid PETG)
    vw = check_void_wall_clearance(SPEC, ref)
    record("void_to_void_wall_clearance", vw["passed"], {
        "worst_pair": vw["worst_pair"],
        "worst_wall_mm": vw["worst_wall_mm"],
        "limit_mm": vw["min_wall_limit_mm"],
        "violations": vw["violations"],
    })

    # 1. Independent STEP & STL readback
    expected = {"tip44_mandrel": 1, "mold_half_pos": 1, "mold_half_neg": 1, "plate": 3}
    step_shapes: dict[str, cq.Shape] = {}
    stl_meshes: dict[str, trimesh.Trimesh] = {}

    for name, n_exp in expected.items():
        sh = cq.importers.importStep(str(out_dir / f"{name}.step")).val()
        step_shapes[name] = sh
        brep_ok = bool(BRepCheck_Analyzer(sh.wrapped).IsValid())
        solids = sh.Solids()
        bb = sh.BoundingBox()
        svol = float(sh.Volume())

        mesh = trimesh.load(str(out_dir / f"{name}.stl"), force="mesh")
        stl_meshes[name] = mesh
        vdiff = abs(float(mesh.volume) - svol) / max(svol, 1e-9) * 100.0
        oh = _check_overhangs(mesh) if name != "plate" else None

        info: dict[str, Any] = {
            "step_brep_valid": brep_ok,
            "step_solid_count": len(solids),
            "step_bbox_mm": [round(bb.xlen, 3), round(bb.ylen, 3), round(bb.zlen, 3)],
            "step_zmin_mm": round(bb.zmin, 4),
            "step_volume_mm3": round(svol, 2),
            "stl_watertight": bool(mesh.is_watertight),
            "stl_winding_consistent": bool(mesh.is_winding_consistent),
            "stl_triangles": int(len(mesh.faces)),
            "stl_volume_mm3": round(float(mesh.volume), 2),
            "stl_vs_step_vol_diff_pct": round(vdiff, 3),
            "stl_zmin_mm": round(float(mesh.bounds[0, 2]), 4),
        }
        if oh is not None:
            info["overhangs"] = oh
        report["parts"][name] = info

        ok = (
            brep_ok
            and len(solids) == n_exp
            and bool(mesh.is_watertight)
            and bool(mesh.is_winding_consistent)
            and vdiff < 0.5
            and abs(bb.zmin) < 0.01
            and abs(float(mesh.bounds[0, 2])) < 0.01
        )
        record(f"readback_{name}", ok, {
            "brep_valid": brep_ok,
            "solids": len(solids),
            "watertight": bool(mesh.is_watertight),
            "vol_diff_pct": round(vdiff, 3),
        })

    # 2. Reconstruct assembled anatomical meshes from exported STLs
    m_anat, p_anat, n_anat = _reconstruct_anatomical_meshes(
        stl_meshes["tip44_mandrel"],
        stl_meshes["mold_half_pos"],
        stl_meshes["mold_half_neg"],
    )

    # 3. True 3D formation-gap audit (actual tip44 mandrel vs frozen outer sleeve cavity)
    outer_cav = build_outer_sleeve_cavity_anatomical(ref)
    core_vol_mm3 = float(finger_tip_form(SPEC["L3_mm"]).Volume())
    sleeve_net_vol_mm3 = float(outer_cav.Volume()) - core_vol_mm3
    # Approximate channel fill volume (pour channel + cup + gate + apex vent + dorsal vent)
    pour_len = SPEC["mold_y_range_mm"][1] - 12.8
    ch_vol_mm3 = (
        math.pi * (SPEC["pour_channel_r_mm"] ** 2) * pour_len
        + math.pi * (SPEC["pour_gate_r_mm"] ** 2) * 3.0
        + math.pi * (SPEC["apex_vent_r_mm"] ** 2) * (SPEC["mold_y_range_mm"][1] - l3)
        + (2.0 * SPEC["dorsal_vent_r_mm"]) ** 2 * (SPEC["mold_y_range_mm"][1] - 13.0)
    )
    report["elastomer_volume_estimate"] = {
        "sleeve_net_cavity_mm3": round(sleeve_net_vol_mm3, 1),
        "sleeve_net_cavity_ml": round(sleeve_net_vol_mm3 / 1000.0, 2),
        "channels_and_vents_est_ml": round(ch_vol_mm3 / 1000.0, 2),
        "total_mold_fill_est_ml": round((sleeve_net_vol_mm3 + ch_vol_mm3) / 1000.0, 2),
    }
    tmp_outer = out_dir / "_tmp_outer_cav.stl"
    cq.exporters.export(outer_cav, str(tmp_outer), exportType="STL", tolerance=0.02, angularTolerance=0.08)
    m_outer = trimesh.load(str(tmp_outer), force="mesh")
    tmp_outer.unlink(missing_ok=True)

    # Evaluate true 3D signed distance on all mandrel vertices in the active tip44 zone (y > 12.6 mm)
    pts = m_anat.vertices[m_anat.vertices[:, 1] > y_start + 0.3]
    sd = trimesh.proximity.signed_distance(m_outer, pts)
    imin = int(np.argmin(sd))

    regions = {
        "overall": np.ones(len(pts), dtype=bool),
        "dorsal": pts[:, 2] > 2.0,
        "palmar_center": (np.abs(pts[:, 0]) <= 3.0) & (pts[:, 2] < -1.0),
        "palmar_corners": (np.abs(pts[:, 0]) > 3.0) & (pts[:, 2] < -1.0),
        "lateral": (np.abs(pts[:, 2]) <= 2.0) & (pts[:, 1] <= 22.5),
        "distal_apex": pts[:, 1] > 22.5,
    }
    gap_summary: dict[str, Any] = {}
    for rname, mask in regions.items():
        if np.any(mask):
            sub = sd[mask]
            pt_w = pts[mask][int(np.argmin(sub))]
            gap_summary[rname] = {
                "min_mm": round(float(sub.min()), 3),
                "p05_mm": round(float(np.percentile(sub, 5)), 3),
                "median_mm": round(float(np.median(sub)), 3),
                "max_mm": round(float(sub.max()), 3),
                "worst_xyz_mm": [round(float(v), 2) for v in pt_w],
            }
    report["formation_gap_3d"] = gap_summary
    # Sleeve castability check: true 3D gap must be >= 0.75 mm everywhere (target >= 0.80 mm actual)
    record("formation_gap_3d_castable", float(sd.min()) >= 0.75, {
        "min_3d_gap_mm": round(float(sd.min()), 3),
        "palmar_corner_min_mm": gap_summary["palmar_corners"]["min_mm"],
        "median_3d_gap_mm": round(float(np.median(sd)), 3),
        "worst_xyz_mm": [round(float(v), 2) for v in pts[imin]],
    })

    # 4. FCL collision & registration proof in assembled coordinates
    cm_pos = trimesh.collision.CollisionManager()
    cm_pos.add_object("mandrel", m_anat)
    cm_pos.add_object("mold_pos", p_anat)
    col_mp = cm_pos.in_collision_internal()
    dist_mp = float(cm_pos.min_distance_internal())

    cm_neg = trimesh.collision.CollisionManager()
    cm_neg.add_object("mandrel", m_anat)
    cm_neg.add_object("mold_neg", n_anat)
    col_mn = cm_neg.in_collision_internal()
    dist_mn = float(cm_neg.min_distance_internal())

    # Mold halves separated by 0.02 mm across x=0 parting face to test cone-in-socket clearance
    p_sep = p_anat.copy()
    p_sep.apply_translation([0.01, 0.0, 0.0])
    n_sep = n_anat.copy()
    n_sep.apply_translation([-0.01, 0.0, 0.0])
    cm_halves = trimesh.collision.CollisionManager()
    cm_halves.add_object("mold_pos", p_sep)
    cm_halves.add_object("mold_neg", n_sep)
    col_pn = cm_halves.in_collision_internal()

    record("fcl_registration_zero_interference", (not col_mp) and (not col_mn) and (not col_pn) and dist_mp >= 0.08 and dist_mn >= 0.08, {
        "mandrel_vs_pos_collision": bool(col_mp),
        "mandrel_vs_pos_min_dist_mm": round(dist_mp, 4),
        "mandrel_vs_neg_collision": bool(col_mn),
        "mandrel_vs_neg_min_dist_mm": round(dist_mn, 4),
        "halves_cones_collision_at_0p02_sep": bool(col_pn),
    })

    # 5. Exact Panel A preservation check on re-imported mold_half_pos.step near x=0 parting face
    # In print coordinates for mold_half_pos: x_anat = hx - z_bed, so x_anat = +0.05 => z_bed = hx - 0.05
    hx = SPEC["mold_half_thickness_x_mm"]
    pos_step = step_shapes["mold_half_pos"]
    bb_p = pos_step.BoundingBox()
    z_slice_bed = bb_p.zmin + hx - 0.05
    pts_sec = _sample_brep_section(pos_step, (0.0, 0.0, z_slice_bed), (0.0, 0.0, 1.0), step_mm=0.25)
    # Map print (x_bed, y_bed) -> anatomical (y, z): y_anat = y_bed + y0, z_anat = x_bed + z0
    sy = (pts_sec[:, 1] - bb_p.ymin) + SPEC["mold_y_range_mm"][0]
    sz = (pts_sec[:, 0] - bb_p.xmin) + SPEC["mold_z_range_mm"][0]

    # Verify every frozen Panel A point on y in [14.5, 25.0] is matched on the re-imported mold parting face
    sec_yz = np.column_stack([sy, sz])
    m_eval = (y_ref >= 14.5) & (y_ref <= 25.0)
    dorsal_q = np.column_stack([y_ref[m_eval], zd_ref[m_eval]])
    palmar_q = np.column_stack([y_ref[m_eval], zp_ref[m_eval]])
    d_err = float(np.max(np.sqrt(np.min(np.sum((dorsal_q[:, None, :] - sec_yz[None, :, :]) ** 2, axis=2), axis=1))))
    p_err = float(np.max(np.sqrt(np.min(np.sum((palmar_q[:, None, :] - sec_yz[None, :, :]) ** 2, axis=2), axis=1))))
    record("mold_panel_a_preservation", max(d_err, p_err) <= 0.15, {
        "dorsal_max_err_mm": round(d_err, 4),
        "palmar_max_err_mm": round(p_err, 4),
        "limit_mm": 0.15,
    })

    # 6. Plate layout & support-free overhang checks
    plate_mesh = stl_meshes["plate"]
    comps = plate_mesh.split(only_watertight=False)
    boxes = sorted([(float(c.bounds[0, 0]), float(c.bounds[1, 0])) for c in comps], key=lambda b: b[0])
    gaps = [boxes[i + 1][0] - boxes[i][1] for i in range(len(boxes) - 1)]
    min_gap = float(min(gaps)) if gaps else 0.0
    record("plate_layout", len(comps) == 3 and min_gap >= 7.5 and all(c.is_watertight for c in comps), {
        "components": len(comps),
        "all_watertight": all(c.is_watertight for c in comps),
        "min_xy_gap_mm": round(min_gap, 3),
        "plate_bbox_mm": [round(float(v), 2) for v in plate_mesh.extents],
    })

    oh_m = report["parts"]["tip44_mandrel"]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_p = report["parts"]["mold_half_pos"]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_n = report["parts"]["mold_half_neg"]["overhangs"]["overhang_gt_45_area_mm2"]
    # Small horizontal cylindrical channel roof on x=0? No, channels lie ON the top x=0 parting face (open upwards!),
    # so overhang > 45 deg should be 0.0 mm^2 on all 3 parts (allow tiny <= 1.0 mm^2 chamfer/fillet artifact if any).
    record("support_free_overhangs", oh_m <= 1.0 and oh_p <= 1.0 and oh_n <= 1.0, {
        "mandrel_gt45_area_mm2": oh_m,
        "mold_pos_gt45_area_mm2": oh_p,
        "mold_neg_gt45_area_mm2": oh_n,
    })

    (out_dir / "verification_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dir",
        default=str(Path(__file__).resolve().parent / "exports"),
        help="Directory containing exported STEP/STL files (default: ./exports)",
    )
    args = parser.parse_args()
    report = verify_all(Path(args.dir))
    for k, v in report["checks"].items():
        status = "PASS" if v["passed"] else "FAIL"
        print(f"[{status}] {k}: { {kk: vv for kk, vv in v.items() if kk != 'passed'} }")
    if not report["all_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
