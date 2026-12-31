"""Independent STEP readback, CAD/mesh section checks, and watertight STL verification.

Verifies exported profile-sample artifacts against the frozen approved_curves.json
without sharing in-memory CAD objects from build.py.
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

from qualification.profile_sample.build import SPEC, load_reference, resolve_reference_path  # noqa: E402


def _sample_section_wire_points(shape: cq.Shape, origin: tuple[float, float, float], normal: tuple[float, float, float], step_mm: float = 0.25) -> np.ndarray:
    """Intersect a BRep shape with a plane and return sampled 3D points (N, 3)."""
    pln = gp_Pln(gp_Pnt(*origin), gp_Dir(*normal))
    sec = BRepAlgoAPI_Section(shape.wrapped, pln, False)
    sec.Approximation(True)
    sec.Build()
    if not sec.IsDone():
        raise RuntimeError(f"BRepAlgoAPI_Section failed at origin={origin}, normal={normal}")
    pts: list[list[float]] = []
    exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        curve = BRepAdaptor_Curve(edge)
        length = curve.LastParameter() - curve.FirstParameter()
        if length > 1e-6:
            disc = GCPnts_UniformAbscissa(curve, step_mm)
            if disc.IsDone() and disc.NbPoints() >= 2:
                for i in range(1, disc.NbPoints() + 1):
                    p = curve.Value(disc.Parameter(i))
                    pts.append([p.X(), p.Y(), p.Z()])
            else:
                for t in np.linspace(curve.FirstParameter(), curve.LastParameter(), 8):
                    p = curve.Value(float(t))
                    pts.append([p.X(), p.Y(), p.Z()])
        exp.Next()
    if not pts:
        raise RuntimeError(f"Empty BRep section at origin={origin}, normal={normal}")
    return np.asarray(pts, dtype=float)


def _bed_to_anatomical_tip(pts_bed: np.ndarray, bb_bed) -> np.ndarray:
    """Invert _place_on_bed + _to_print_bed for tip_positive.

    In build.py:
      _to_print_bed maps anatomical (x, y, z) -> (-x, z, y).
      _place_on_bed shifts x_bed by +hw0 (so x_bed=0 is -hw0, center is +hw0),
      y_bed by -zp0 (so y_bed=0 is zp0=-9.7, z_anat=0 is at y_bed=+9.7),
      z_bed by 0 (y_anat=0 is at z_bed=0).
    For symmetric x: x_center = 0.5*(xmin + xmax).
    """
    x_mid = 0.5 * (bb_bed.xmin + bb_bed.xmax)
    # y_bed = z_anat - zp0_min; we know z_anat_max - z_anat_min = 9.5 - (-9.7) = 19.2,
    # and z_anat_min = -9.7 at y=0, but chamfer at y=0 does not move max/min at y=0.35 (zd~9.4, zp~-9.68).
    # Exact translation: use known anatomical bounds from build_summary or directly from z_bed=0 center.
    # Better: recover exact y_bed shift from the known z_anat=-9.7/+9.5 at y=0.4 mm?
    # Even simpler & exact: in build.py, tip was placed with _place_on_bed(tip, 0, 0),
    # so bb_bed.ymin == 0 corresponds to anatomical z_min of the chamfered solid.
    # We compute anatomical z_min directly from the frozen curve at y=0.35..0.5 mm (or pass it).
    return np.column_stack([
        -(pts_bed[:, 0] - x_mid),
        pts_bed[:, 2] - bb_bed.zmin,
        pts_bed[:, 1] - bb_bed.ymin,  # shifted by +z_anat_min; caller adds z_anat_min
    ])


def _nearest_polyline_dist(query_2d: np.ndarray, ref_2d: np.ndarray, closed: bool = True) -> np.ndarray:
    """Exact Euclidean distance from each query point (M, 2) to nearest segment of polyline (N, 2)."""
    p0 = ref_2d if closed else ref_2d[:-1]
    p1 = np.roll(ref_2d, -1, axis=0) if closed else ref_2d[1:]
    seg = p1 - p0  # (S, 2)
    seg_len2 = np.sum(seg * seg, axis=1)  # (S,)
    # Vector from p0 to query: (M, S, 2)
    w = query_2d[:, None, :] - p0[None, :, :]
    t = np.sum(w * seg[None, :, :], axis=2) / np.maximum(seg_len2[None, :], 1e-18)
    t = np.clip(t, 0.0, 1.0)
    proj = p0[None, :, :] + t[:, :, None] * seg[None, :, :]
    d2 = np.sum((query_2d[:, None, :] - proj) ** 2, axis=2)
    return np.sqrt(np.min(d2, axis=1))


def _check_overhangs(mesh: trimesh.Trimesh, z_floor_skip: float = 0.45, max_deg: float = 45.0) -> dict[str, Any]:
    """Check downward-facing overhang faces above z_floor_skip in print orientation."""
    centroids = mesh.triangles_center
    normals = mesh.face_normals
    areas = mesh.area_faces
    # Downward-facing above first-layer chamfer
    mask = (centroids[:, 2] > z_floor_skip) & (normals[:, 2] < -math.cos(math.radians(max_deg)))
    overhang_area = float(np.sum(areas[mask])) if np.any(mask) else 0.0
    worst_deg = float(np.degrees(np.arccos(np.clip(-np.min(normals[mask, 2]), -1.0, 1.0)))) if np.any(mask) else 0.0
    # Convert from angle-from-down to overhang angle from vertical: 90 - angle_from_down
    worst_overhang_from_vertical = (90.0 - worst_deg) if np.any(mask) else 0.0
    return {
        "overhang_gt_45_face_count": int(np.sum(mask)),
        "overhang_gt_45_area_mm2": round(overhang_area, 3),
        "worst_overhang_from_vertical_deg": round(worst_overhang_from_vertical, 1),
    }


def verify_all(ref_path: Path, out_dir: Path) -> dict[str, Any]:
    """Run independent STEP readback, CAD/mesh section checks, and STL checks."""
    ref = load_reference(ref_path)
    l3 = float(ref["constants"]["L3_mm"])
    apex_z = float(ref["constants"]["outer_apex_mm"][1])
    nail_y0, nail_y1 = [float(v) for v in ref["constants"]["nail_y_range_mm"]]
    clr = SPEC["gauge_radial_clearance_mm"]

    outer = ref["medial"]["outer"]
    y_ref = np.asarray(outer["y_mm"], dtype=float)
    zd_ref = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_ref = np.asarray(outer["z_palmar_mm"], dtype=float)
    hw_ref = np.asarray(outer["half_width_mm"], dtype=float)
    outer_loop_ref = np.column_stack([
        np.asarray(ref["medial"]["outer_closed_loop"]["y_mm"], dtype=float),
        np.asarray(ref["medial"]["outer_closed_loop"]["z_mm"], dtype=float),
    ])
    t17_ref = np.column_stack([
        np.asarray(ref["transverse"]["y_17p5_outer"]["x_mm"], dtype=float),
        np.asarray(ref["transverse"]["y_17p5_outer"]["z_mm"], dtype=float),
    ])
    t23_ref = np.column_stack([
        np.asarray(ref["transverse"]["y_23p5_outer"]["x_mm"], dtype=float),
        np.asarray(ref["transverse"]["y_23p5_outer"]["z_mm"], dtype=float),
    ])
    nail_plan_ref = np.column_stack([
        np.asarray(ref["plan"]["nail_squoval_loop"]["y_mm"], dtype=float),
        np.asarray(ref["plan"]["nail_squoval_loop"]["x_mm"], dtype=float),
    ])

    report: dict[str, Any] = {"checks": {}, "parts": {}, "all_passed": True}

    def record(name: str, passed: bool, detail: dict[str, Any]) -> None:
        report["checks"][name] = {"passed": bool(passed), **detail}
        if not passed:
            report["all_passed"] = False

    # 1. Independent STEP & STL readback for all 4 exports
    expected_solids = {
        "tip_positive": 1,
        "medial_silhouette_gauge": 1,
        "plan_silhouette_gauge": 1,
        "plate": 3,
    }
    step_shapes: dict[str, cq.Shape] = {}
    stl_meshes: dict[str, trimesh.Trimesh] = {}

    for name, n_exp in expected_solids.items():
        step_p = out_dir / f"{name}.step"
        stl_p = out_dir / f"{name}.stl"
        shape = cq.importers.importStep(str(step_p)).val()
        step_shapes[name] = shape
        solids = shape.Solids()
        brep_ok = bool(BRepCheck_Analyzer(shape.wrapped).IsValid())
        bb = shape.BoundingBox()
        step_vol = float(shape.Volume())

        mesh = trimesh.load(str(stl_p), force="mesh")
        stl_meshes[name] = mesh
        vol_diff_pct = abs(float(mesh.volume) - step_vol) / max(step_vol, 1e-9) * 100.0
        overhangs = _check_overhangs(mesh) if name != "plate" else None

        part_info = {
            "step_brep_valid": brep_ok,
            "step_solid_count": len(solids),
            "step_bbox_mm": [round(bb.xlen, 3), round(bb.ylen, 3), round(bb.zlen, 3)],
            "step_zmin_mm": round(bb.zmin, 4),
            "step_volume_mm3": round(step_vol, 2),
            "stl_watertight": bool(mesh.is_watertight),
            "stl_winding_consistent": bool(mesh.is_winding_consistent),
            "stl_triangles": int(len(mesh.faces)),
            "stl_volume_mm3": round(float(mesh.volume), 2),
            "stl_vs_step_vol_diff_pct": round(vol_diff_pct, 3),
            "stl_zmin_mm": round(float(mesh.bounds[0, 2]), 4),
        }
        if overhangs is not None:
            part_info["overhangs"] = overhangs
        report["parts"][name] = part_info

        ok = (
            brep_ok
            and len(solids) == n_exp
            and bool(mesh.is_watertight)
            and bool(mesh.is_winding_consistent)
            and vol_diff_pct < 0.5
            and abs(bb.zmin) < 0.01
            and abs(float(mesh.bounds[0, 2])) < 0.01
        )
        record(f"readback_{name}", ok, {
            "brep_valid": brep_ok,
            "solids": len(solids),
            "watertight": bool(mesh.is_watertight),
            "vol_diff_pct": round(vol_diff_pct, 3),
        })

    # 2. CAD section checks on re-imported tip_positive.step
    tip_step = step_shapes["tip_positive"]
    bb_tip = tip_step.BoundingBox()
    x_mid = 0.5 * (bb_tip.xmin + bb_tip.xmax)
    # Exact anatomical z_min at y=0.35 mm (after 0.35 mm chamfer at y=0, zp(0.35) = -9.687 mm)
    z_anat_min_est = float(np.interp(SPEC["elephant_foot_chamfer_tip_mm"], y_ref, zp_ref))

    # Medial plane x_anat = 0 => x_bed = x_mid
    pts_med_bed = _sample_section_wire_points(tip_step, (x_mid, 0.0, 0.0), (1.0, 0.0, 0.0), step_mm=0.20)
    # Convert to anatomical (y, z) and align z offset using palmar base y in [1.0, 6.0]
    med_y = pts_med_bed[:, 2] - bb_tip.zmin
    med_z_raw = pts_med_bed[:, 1] - bb_tip.ymin
    # Compute exact z_shift from the known rigid placement: tip_step has y_bed_min = 0 where z_anat = z_min_tip
    # Calibrate z_shift directly against the palmar curve on y in [2.0, 8.0] (untouched by chamfer/groove)
    palmar_band = (med_y >= 2.0) & (med_y <= 8.0) & (med_z_raw < 5.0)
    z_shift = float(np.median(np.interp(med_y[palmar_band], y_ref, zp_ref) - med_z_raw[palmar_band]))
    med_z = med_z_raw + z_shift

    # Check apex from medial section (midpoint of terminal cap within 0.005 mm of y_max)
    apex_y_meas = float(np.max(med_y))
    at_apex = med_y >= (apex_y_meas - 0.005)
    apex_z_meas = 0.5 * float(np.min(med_z[at_apex]) + np.max(med_z[at_apex]))
    apex_err_y = abs(apex_y_meas - l3)
    apex_err_z = abs(apex_z_meas - apex_z)
    record("tip_step_apex", apex_err_y <= 0.05 and apex_err_z <= 0.05, {
        "measured_mm": [round(apex_y_meas, 3), round(apex_z_meas, 3)],
        "target_mm": [l3, apex_z],
        "err_mm": [round(apex_err_y, 4), round(apex_err_z, 4)],
    })

    # Check medial curve deviation outside elephant-foot chamfer (y >= 0.5) and outside nail groove notches
    in_chamfer = med_y < 0.55
    in_groove_medial = (
        (med_z > 3.0)
        & ((np.abs(med_y - nail_y0) < 0.55) | (np.abs(med_y - nail_y1) < 0.55))
    )
    eval_mask = (~in_chamfer) & (~in_groove_medial)
    med_dists = _nearest_polyline_dist(np.column_stack([med_y[eval_mask], med_z[eval_mask]]), outer_loop_ref)
    med_max_err = float(np.max(med_dists))
    med_rms_err = float(np.sqrt(np.mean(med_dists ** 2)))
    record("tip_step_medial_section", med_max_err <= 0.15, {
        "max_err_mm": round(med_max_err, 4),
        "rms_err_mm": round(med_rms_err, 4),
        "limit_mm": 0.15,
    })

    # Verify nail sulcus groove actually exists at y=9.80 and y=25.50 on dorsal medial curve (z > apex_z)
    g_start = (med_z > 5.0) & (np.abs(med_y - nail_y0) < 0.45)
    g_end = (med_z > apex_z + 0.2) & (np.abs(med_y - nail_y1) < 0.45)
    depth_start = float(np.max(np.interp(med_y[g_start], y_ref, zd_ref) - med_z[g_start])) if np.any(g_start) else 0.0
    depth_end = float(np.max(np.interp(med_y[g_end], y_ref, zd_ref) - med_z[g_end])) if np.any(g_end) else 0.0
    record("tip_step_nail_sulcus_groove", (0.12 <= depth_start <= 0.30) and (0.12 <= depth_end <= 0.30), {
        "proximal_y9p8_depth_mm": round(depth_start, 3),
        "distal_y25p5_depth_mm": round(depth_end, 3),
        "target_depth_mm": SPEC["nail_groove_depth_mm"],
    })

    # Transverse CAD sections at y=17.5 and y=23.5 mm
    for label, y_st, t_ref in [("y17p5", 17.5, t17_ref), ("y23p5", 23.5, t23_ref)]:
        pts_t_bed = _sample_section_wire_points(tip_step, (0.0, 0.0, bb_tip.zmin + y_st), (0.0, 0.0, 1.0), step_mm=0.20)
        tx = -(pts_t_bed[:, 0] - x_mid)
        tz = (pts_t_bed[:, 1] - bb_tip.ymin) + z_shift
        # Exclude the two lateral sulcus groove notches where |x| is near nail_squoval_loop(y_st)
        near_y = np.abs(nail_plan_ref[:, 0] - y_st) < 0.6
        nx_groove = float(np.median(np.abs(nail_plan_ref[near_y, 1]))) if np.any(near_y) else 99.0
        in_gr = (tz > 1.0) & (np.abs(np.abs(tx) - nx_groove) < 0.55)
        t_dists = _nearest_polyline_dist(np.column_stack([tx[~in_gr], tz[~in_gr]]), t_ref)
        t_max = float(np.max(t_dists))
        t_rms = float(np.sqrt(np.mean(t_dists ** 2)))
        record(f"tip_step_transverse_{label}", t_max <= 0.15, {
            "y_mm": y_st,
            "max_err_mm": round(t_max, 4),
            "rms_err_mm": round(t_rms, 4),
            "limit_mm": 0.15,
        })

    # 3. Mesh section check on tip_positive.stl (medial x=0)
    tip_mesh = stl_meshes["tip_positive"]
    sec_mesh = tip_mesh.section(plane_origin=[x_mid, 0.0, 0.0], plane_normal=[1.0, 0.0, 0.0])
    m_pts = sec_mesh.vertices
    my_m = m_pts[:, 2] - bb_tip.zmin
    mz_m = (m_pts[:, 1] - bb_tip.ymin) + z_shift
    m_eval = (my_m >= 0.55) & (~((mz_m > 3.0) & ((np.abs(my_m - nail_y0) < 0.55) | (np.abs(my_m - nail_y1) < 0.55))))
    m_dists = _nearest_polyline_dist(np.column_stack([my_m[m_eval], mz_m[m_eval]]), outer_loop_ref)
    record("tip_stl_medial_section", float(np.max(m_dists)) <= 0.15, {
        "max_err_mm": round(float(np.max(m_dists)), 4),
        "rms_err_mm": round(float(np.sqrt(np.mean(m_dists ** 2))), 4),
        "limit_mm": 0.15,
    })

    # 4. Medial silhouette gauge negative-clearance check (STEP mid-plane z=2.0 mm)
    med_g = step_shapes["medial_silhouette_gauge"]
    bb_mg = med_g.BoundingBox()
    pts_mg = _sample_section_wire_points(med_g, (0.0, 0.0, 2.0), (0.0, 0.0, 1.0), step_mm=0.25)
    # In build.py, medial_silhouette_gauge had y_min=0, z_min=-16.0, then _place_on_bed shifted by (+0, +16.0, 0).
    mg_y = pts_mg[:, 0] - bb_mg.xmin
    mg_z = pts_mg[:, 1] - bb_mg.ymin - 16.0
    # Inner cutout points lie inside frame: 2.0 < mg_y < 29.0 and -13.0 < mg_z < 13.0
    inner_mg = (mg_y > 2.0) & (mg_y < 29.0) & (mg_z > -13.0) & (mg_z < 13.0)
    mg_dists = _nearest_polyline_dist(np.column_stack([mg_y[inner_mg], mg_z[inner_mg]]), outer_loop_ref)
    mg_min, mg_med, mg_max = float(np.min(mg_dists)), float(np.median(mg_dists)), float(np.max(mg_dists))
    record("medial_gauge_clearance", (clr - 0.06 <= mg_min) and (mg_max <= clr + 0.06), {
        "target_clearance_mm": clr,
        "min_mm": round(mg_min, 4),
        "median_mm": round(mg_med, 4),
        "max_mm": round(mg_max, 4),
    })

    # 5. Plan silhouette gauge negative-clearance + 20x10 mm calibration tab check
    plan_g = step_shapes["plan_silhouette_gauge"]
    bb_pg = plan_g.BoundingBox()
    pts_pg = _sample_section_wire_points(plan_g, (0.0, 0.0, 1.6), (0.0, 0.0, 1.0), step_mm=0.25)
    # In build.py, plan_silhouette_gauge had y_min=0, x_min=-17.5, shifted by (+0, +17.5, 0)
    pg_y = pts_pg[:, 0] - bb_pg.xmin
    pg_x = pts_pg[:, 1] - bb_pg.ymin - 17.5
    plan_loop_ref = np.column_stack([
        np.r_[y_ref, y_ref[-2::-1]],
        np.r_[hw_ref, -hw_ref[-2::-1]],
    ])
    inner_pg = (pg_y > 2.0) & (pg_y < 29.0) & (np.abs(pg_x) < 14.0)
    pg_dists = _nearest_polyline_dist(np.column_stack([pg_y[inner_pg], pg_x[inner_pg]]), plan_loop_ref)
    pg_min, pg_med, pg_max = float(np.min(pg_dists)), float(np.median(pg_dists)), float(np.max(pg_dists))
    record("plan_gauge_clearance", (clr - 0.06 <= pg_min) and (pg_max <= clr + 0.06), {
        "target_clearance_mm": clr,
        "min_mm": round(pg_min, 4),
        "median_mm": round(pg_med, 4),
        "max_mm": round(pg_max, 4),
    })

    # Check calibration tab dimensions (Y in [33.0, 43.0] => length 10.00 mm, width X in [-10.0, +10.0] => 20.00 mm)
    tab_pts = pts_pg[pg_y > 33.5]
    tab_w = float(np.max(tab_pts[:, 1]) - np.min(tab_pts[:, 1]))
    tab_l = float(bb_pg.xmax - bb_pg.xmin) - 33.0
    record("calibration_tab_20x10", abs(tab_w - 20.0) <= 0.03 and abs(tab_l - 10.0) <= 0.03, {
        "measured_mm": [round(tab_w, 3), round(tab_l, 3)],
        "target_mm": [20.0, 10.0],
    })

    # 6. Plate layout spacing check
    plate_mesh = stl_meshes["plate"]
    comps = plate_mesh.split(only_watertight=False)
    comp_boxes = sorted([(float(c.bounds[0, 0]), float(c.bounds[1, 0])) for c in comps], key=lambda b: b[0])
    gaps = [comp_boxes[i + 1][0] - comp_boxes[i][1] for i in range(len(comp_boxes) - 1)]
    min_gap = float(min(gaps)) if gaps else 0.0
    record("plate_layout", len(comps) == 3 and min_gap >= 7.5 and all(c.is_watertight for c in comps), {
        "components": len(comps),
        "all_watertight": all(c.is_watertight for c in comps),
        "min_xy_gap_mm": round(min_gap, 3),
        "plate_bbox_mm": [round(float(v), 2) for v in plate_mesh.extents],
    })

    # 7. Overhang check (support-free Kobra X check)
    tip_oh = report["parts"]["tip_positive"]["overhangs"]
    mg_oh = report["parts"]["medial_silhouette_gauge"]["overhangs"]
    pg_oh = report["parts"]["plan_silhouette_gauge"]["overhangs"]
    # Gauges have 0 overhang; tip_positive only has tiny local groove ceiling (< 6 mm^2, spanned by 0.4 mm nozzle)
    oh_ok = (
        mg_oh["overhang_gt_45_area_mm2"] == 0.0
        and pg_oh["overhang_gt_45_area_mm2"] == 0.0
        and tip_oh["overhang_gt_45_area_mm2"] < 6.0
    )
    record("support_free_overhangs", oh_ok, {
        "tip_gt45_area_mm2": tip_oh["overhang_gt_45_area_mm2"],
        "medial_gauge_gt45_area_mm2": mg_oh["overhang_gt_45_area_mm2"],
        "plan_gauge_gt45_area_mm2": pg_oh["overhang_gt_45_area_mm2"],
    })

    (out_dir / "verification_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", help="Path to approved_curves.json or its containing directory")
    parser.add_argument(
        "--dir",
        default=str(Path(__file__).resolve().parent / "exports"),
        help="Directory containing exported STEP/STL files (default: ./exports)",
    )
    args = parser.parse_args()
    ref_path = resolve_reference_path(args.reference)
    report = verify_all(ref_path, Path(args.dir))
    for k, v in report["checks"].items():
        status = "PASS" if v["passed"] else "FAIL"
        print(f"[{status}] {k}: { {kk: vv for kk, vv in v.items() if kk != 'passed'} }")
    if not report["all_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
