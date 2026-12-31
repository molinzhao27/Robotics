"""Independent STEP/STL readback, <=0.10 mm Option C silhouette fidelity & printability verification."""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

HAND20_ROOT = Path(__file__).resolve().parents[2]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

from qualification.profile_sample.option_c_build import SPEC, build_option_c_evaluators  # noqa: E402
from verification.fingertips.option_c import load_option_c_reference  # noqa: E402


def _check_overhangs(mesh: trimesh.Trimesh, z_floor_skip: float = 0.45, max_deg: float = 45.0) -> dict[str, Any]:
    c, n, a = mesh.triangles_center, mesh.face_normals, mesh.area_faces
    mask = (c[:, 2] > z_floor_skip) & (n[:, 2] < -math.cos(math.radians(max_deg)))
    return {
        "overhang_gt_45_face_count": int(np.sum(mask)),
        "overhang_gt_45_area_mm2": round(float(np.sum(a[mask])) if np.any(mask) else 0.0, 3),
    }


def _reconstruct_anatomical_tip(tip_print_mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    """Invert rotate(+90 X) + _place_on_bed to return tip mesh to drive-local (X, Y=0..L3, Z)."""
    # In tip_print: z_bed = y_anat (0..L3), x_bed = x_anat + shift_x, y_bed = -z_anat + shift_y
    m = tip_print_mesh.copy()
    # Center X to 0 (symmetric fingertip), map z_bed -> y_anat, y_bed -> -z_anat aligned at apex z=+4.0
    v = m.vertices.copy()
    x_mid = 0.5 * (v[:, 0].min() + v[:, 0].max())
    y_anat = v[:, 2]
    # Rotate -90 deg about X: (x, y, z) -> (x, z, -y); align dorsal/palmar midpoint at y=15 to reference
    x_anat = v[:, 0] - x_mid
    z_raw = -v[:, 1]
    # Match apex z at y_anat = max
    apex_mask = y_anat >= y_anat.max() - 0.15
    z_apex_raw = float(z_raw[apex_mask].mean())
    z_anat = z_raw + (4.0 - z_apex_raw)
    m.vertices = np.column_stack([x_anat, y_anat, z_anat])
    return m


def verify_option_c_kit(out_dir: Path) -> dict[str, Any]:
    ref = load_option_c_reference("middle", verify_digests=True)
    eval_outer, y_cover_start, l3, apex_z = build_option_c_evaluators(ref)

    report: dict[str, Any] = {
        "kit_id": SPEC["kit_id"],
        "status": SPEC["status"],
        "reference_digests": ref.digests,
        "checks": {},
        "parts": {},
        "profile_fidelity_mm": {},
        "all_passed": True,
    }

    def record(name: str, passed: bool, detail: dict[str, Any]) -> None:
        report["checks"][name] = {"passed": bool(passed), **detail}
        if not passed:
            report["all_passed"] = False

    # 1. Independent STEP & STL readback for all 4 parts
    expected = {
        "option_c_tip_positive": 1,
        "option_c_medial_gauge": 1,
        "option_c_plan_gauge": 1,
        "option_c_plate": 3,
    }
    meshes: dict[str, trimesh.Trimesh] = {}
    for name, n_exp in expected.items():
        sh = cq.importers.importStep(str(out_dir / f"{name}.step")).val()
        brep_ok = bool(BRepCheck_Analyzer(sh.wrapped).IsValid())
        solids = sh.Solids()
        bb = sh.BoundingBox()
        svol = float(sum(s.Volume() for s in solids))
        mesh = trimesh.load(str(out_dir / f"{name}.stl"), force="mesh")
        meshes[name] = mesh
        vdiff = abs(float(mesh.volume) - svol) / max(svol, 1e-9) * 100.0
        oh = _check_overhangs(mesh) if name != "option_c_plate" else None

        info: dict[str, Any] = {
            "step_brep_valid": brep_ok,
            "step_solid_count": len(solids),
            "step_bbox_mm": [round(bb.xlen, 3), round(bb.ylen, 3), round(bb.zlen, 3)],
            "step_zmin_mm": round(bb.zmin, 4),
            "step_volume_mm3": round(svol, 2),
            "stl_watertight": bool(mesh.is_watertight),
            "stl_winding_consistent": bool(mesh.is_winding_consistent),
            "stl_volume_mm3": round(float(mesh.volume), 2),
            "stl_vs_step_vol_diff_pct": round(vdiff, 3),
        }
        if oh is not None:
            info["overhangs"] = oh
        report["parts"][name] = info

        ok = (
            brep_ok and len(solids) == n_exp and bool(mesh.is_watertight)
            and bool(mesh.is_winding_consistent) and vdiff < 0.8
            and abs(bb.zmin) < 0.01 and abs(float(mesh.bounds[0, 2])) < 0.01
        )
        record(f"readback_{name}", ok, {
            "brep_valid": brep_ok,
            "solids": len(solids),
            "watertight": bool(mesh.is_watertight),
            "vol_diff_pct": round(vdiff, 3),
        })

    # 2. Scale & outer silhouette fidelity (<= 0.10 mm vs independent verification/fingertips/option_c.py)
    m_anat = _reconstruct_anatomical_tip(meshes["option_c_tip_positive"])
    reach_err = abs(float(m_anat.bounds[1, 1]) - l3)
    max_w_actual = float(m_anat.bounds[1, 0] - m_anat.bounds[0, 0])
    max_w_ref = float(ref.measured["max_width_mm"])
    max_w_err = abs(max_w_actual - max_w_ref)

    # Sample sections across the closed Option C cover & nail domain (y in [10.8, 29.3])
    ys_chk = np.linspace(10.8, l3 - 0.4, 36)
    zd_ref, zp_ref, hw_ref = eval_outer(ys_chk)
    d_errs, p_errs, w_errs = [], [], []
    # Exclude narrow stations right over the 0.18 mm nail cuticle/tip groove for centerline dorsal check
    y_nr, y_nt = ref.measured["nail_y_range_mm"]
    for y0, zdr, zpr, hwr in zip(ys_chk, zd_ref, zp_ref, hw_ref):
        sec = m_anat.section(plane_origin=[0.0, float(y0), 0.0], plane_normal=[0.0, 1.0, 0.0])
        if sec is None:
            continue
        pts = np.vstack([lp for lp in sec.discrete if len(lp) >= 3])
        hw_act = 0.5 * (float(pts[:, 0].max()) - float(pts[:, 0].min()))
        w_errs.append(abs(hw_act - float(hwr)))
        mid = pts[np.abs(pts[:, 0]) <= 0.6]
        if len(mid) >= 2:
            p_errs.append(abs(float(mid[:, 2].min()) - float(zpr)))
            if abs(y0 - y_nr) > 0.5 and abs(y0 - y_nt) > 0.5:
                d_errs.append(abs(float(mid[:, 2].max()) - float(zdr)))

    d_max, p_max, w_max = float(max(d_errs)), float(max(p_errs)), float(max(w_errs))
    d_p95, p_p95, w_p95 = float(np.percentile(d_errs, 95)), float(np.percentile(p_errs, 95)), float(np.percentile(w_errs, 95))

    report["profile_fidelity_mm"] = {
        "L3_ref_mm": round(l3, 3),
        "L3_actual_mm": round(float(m_anat.bounds[1, 1]), 3),
        "L3_err_mm": round(reach_err, 4),
        "apex_z_ref_mm": round(apex_z, 3),
        "max_width_ref_mm": round(max_w_ref, 3),
        "max_width_actual_mm": round(max_w_actual, 3),
        "max_width_err_mm": round(max_w_err, 4),
        "dorsal_p95_err_mm": round(d_p95, 4),
        "dorsal_max_err_mm": round(d_max, 4),
        "palmar_p95_err_mm": round(p_p95, 4),
        "palmar_max_err_mm": round(p_max, 4),
        "plan_hw_p95_err_mm": round(w_p95, 4),
        "plan_hw_max_err_mm": round(w_max, 4),
    }
    record("option_c_silhouette_fidelity_0p1mm", (
        reach_err <= 0.10 and max_w_err <= 0.10 and d_max <= 0.10 and p_max <= 0.10 and w_max <= 0.10
    ), {
        "L3_err_mm": round(reach_err, 4),
        "max_w_err_mm": round(max_w_err, 4),
        "dorsal_max_mm": round(d_max, 4),
        "palmar_max_mm": round(p_max, 4),
        "plan_hw_max_mm": round(w_max, 4),
    })

    # 3. Plate layout (3 watertight parts, >=7.5 mm gaps) & support-free overhangs
    plate_mesh = meshes["option_c_plate"]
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

    oh_t = report["parts"]["option_c_tip_positive"]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_m = report["parts"]["option_c_medial_gauge"]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_p = report["parts"]["option_c_plan_gauge"]["overhangs"]["overhang_gt_45_area_mm2"]
    record("support_free_overhangs", oh_t <= 6.0 and oh_m <= 0.5 and oh_p <= 0.5, {
        "tip_positive_gt45_mm2": oh_t,
        "medial_gauge_gt45_mm2": oh_m,
        "plan_gauge_gt45_mm2": oh_p,
    })

    (out_dir / "verification_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", default=str(Path(__file__).resolve().parent / "exports_option_c"))
    args = parser.parse_args()
    rep = verify_option_c_kit(Path(args.dir))
    for k, v in rep["checks"].items():
        status = "PASS" if v["passed"] else "FAIL"
        print(f"[{status}] {k}: { {kk: vv for kk, vv in v.items() if kk != 'passed'} }")
    if not rep["all_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
