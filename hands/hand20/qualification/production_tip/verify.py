"""Independent STEP/STL readback, Option-C BRep parity, FCL registration & wall audit."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

from build import FINGER_DIGITS, SPEC, checked_build, derive_digit_option_c, part_names_for_digit
from qualification.production_tip.envelope import OptionCEnvelope, sha256_file


def reconstruct_anatomical_meshes(
    m_stl: trimesh.Trimesh,
    p_stl: trimesh.Trimesh,
    n_stl: trimesh.Trimesh,
    env: OptionCEnvelope,
) -> tuple[trimesh.Trimesh, trimesh.Trimesh, trimesh.Trimesh]:
    """Invert exact rigid print-bed transforms from build.py back to anatomical assembly frame."""
    hx = env.mold_half_x_mm
    y0, _ = env.mold_y_range_mm
    z0, z1 = env.mold_z_range_mm

    # Mandrel: print_bed = (-x_anat + x_mid, z_anat + y_mid, y_anat)
    mb = m_stl.bounds
    xm_mid = 0.5 * (float(mb[0, 0]) + float(mb[1, 0]))
    ym_mid = 0.5 * (float(mb[0, 1]) + float(mb[1, 1]))
    vm = np.column_stack([
        -(m_stl.vertices[:, 0] - xm_mid),
        m_stl.vertices[:, 2] - float(mb[0, 2]),
        m_stl.vertices[:, 1] - ym_mid,
    ])
    m_anat = trimesh.Trimesh(vertices=vm, faces=m_stl.faces, process=False)

    # mold_pos: to_print_mold_pos rotated +90 deg about Y: (x, y, z) -> (z, y, -x)
    pb = p_stl.bounds
    vp = np.column_stack([
        hx - (p_stl.vertices[:, 2] - float(pb[0, 2])),
        (p_stl.vertices[:, 1] - float(pb[0, 1])) + y0,
        (p_stl.vertices[:, 0] - float(pb[0, 0])) + z0,
    ])
    p_anat = trimesh.Trimesh(vertices=vp, faces=p_stl.faces, process=False)

    # mold_neg: to_print_mold_neg rotated -90 deg about Y: (x, y, z) -> (-z, y, x)
    nb = n_stl.bounds
    vn = np.column_stack([
        (n_stl.vertices[:, 2] - float(nb[0, 2])) - hx,
        (n_stl.vertices[:, 1] - float(nb[0, 1])) + y0,
        z1 - (n_stl.vertices[:, 0] - float(nb[0, 0])),
    ])
    n_anat = trimesh.Trimesh(vertices=vn, faces=n_stl.faces, process=False)
    return m_anat, p_anat, n_anat


def _check_overhangs(mesh: trimesh.Trimesh, z_floor_skip: float = 0.45, max_deg: float = 45.0) -> dict[str, Any]:
    c, n, a = mesh.triangles_center, mesh.face_normals, mesh.area_faces
    mask = (c[:, 2] > z_floor_skip) & (n[:, 2] < -math.cos(math.radians(max_deg)))
    bead_m = mask & (c[:, 2] >= 12.8) & (c[:, 2] <= 13.7)
    return {
        "overhang_gt_45_face_count": int(np.sum(mask)),
        "overhang_gt_45_area_mm2": round(float(np.sum(a[mask])) if np.any(mask) else 0.0, 3),
        "bead_band_gt_45_area_mm2": round(float(np.sum(a[bead_m])) if np.any(bead_m) else 0.0, 3),
        "non_bead_gt_45_area_mm2": round(float(np.sum(a[mask & ~bead_m])) if np.any(mask & ~bead_m) else 0.0, 3),
    }


def check_mold_thin_walls(
    mesh: trimesh.Trimesh,
    min_wall_mm: float = 0.36,
    min_area_mm2: float = 0.06,
    z_step_mm: float = 0.24,
) -> dict[str, Any]:
    """Replicate 0.40 mm nozzle uncovered-wall failure via 2D morphological erosion across z_bed slices."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    half = 0.5 * min_wall_mm
    z_top = min(float(mesh.bounds[1, 2]) - 0.04, 15.96)
    hits: list[dict[str, Any]] = []
    for zb in np.arange(0.32, z_top, z_step_mm):
        sec = mesh.section(plane_origin=[0.0, 0.0, float(zb)], plane_normal=[0.0, 0.0, 1.0])
        if sec is None:
            continue
        p2, to3 = sec.to_2D()
        polys = [Polygon(p) for p in p2.polygons_full if p.area > 0.01]
        if not polys:
            continue
        u = unary_union(polys)
        thin = u.difference(u.buffer(-half).buffer(half + 0.02))
        if thin.is_empty:
            continue
        geoms = list(thin.geoms) if hasattr(thin, "geoms") else [thin]
        for g in geoms:
            if g.area >= min_area_mm2:
                b = np.array([[g.bounds[0], g.bounds[1], 0.0], [g.bounds[2], g.bounds[3], 0.0]])
                b3 = trimesh.transform_points(b, to3)
                x0, x1 = sorted([float(b3[0, 0]), float(b3[1, 0])])
                y0, y1 = sorted([float(b3[0, 1]), float(b3[1, 1])])
                hits.append({
                    "z_bed_mm": round(float(zb), 2),
                    "area_mm2": round(float(g.area), 3),
                    "x_bed_mm": [round(x0, 2), round(x1, 2)],
                    "y_bed_mm": [round(y0, 2), round(y1, 2)],
                })
    return {
        "min_wall_mm": min_wall_mm,
        "hit_count": len(hits),
        "max_area_mm2": round(max((h["area_mm2"] for h in hits), default=0.0), 3),
        "hits": hits[:10],
    }


def _to_trimesh(shape: cq.Shape, tmp_path: Path, tol: float = 0.015) -> trimesh.Trimesh:
    cq.exporters.export(shape, str(tmp_path), exportType="STL", tolerance=tol, angularTolerance=0.06)
    m = trimesh.load(str(tmp_path), force="mesh")
    tmp_path.unlink(missing_ok=True)
    return m


def _fcl(a: trimesh.Trimesh, b: trimesh.Trimesh) -> tuple[bool, float]:
    cm = trimesh.collision.CollisionManager()
    cm.add_object("a", a)
    cm.add_object("b", b)
    return bool(cm.in_collision_internal()), round(float(cm.min_distance_internal()), 4)


def verify_digit(digit: str, out_dir: Path) -> dict[str, Any]:
    names = part_names_for_digit(digit)
    checked_build(out_dir, digit, names)
    summary_sha = sha256_file(out_dir / "build_summary.json")
    prims = derive_digit_option_c(digit)
    env: OptionCEnvelope = prims["envelope"]

    report: dict[str, Any] = {
        "digit": digit,
        "part_names": names,
        "build_summary_sha256": summary_sha,
        "source": prims["source"],
        "profile_sha256": prims["profile_sha256"],
        "skeleton_sha256": prims["skeleton_sha256"],
        "checks": {},
        "parts": {},
        "brep_parity": {},
        "extraction_and_walls": {},
        "elastomer_volume_estimate": {},
        "all_passed": True,
    }

    def record(name: str, passed: bool, detail: dict[str, Any]) -> None:
        report["checks"][name] = {"passed": bool(passed), **detail}
        if not passed:
            report["all_passed"] = False

    # 0. Void-to-void PETG wall audit (>= 1.25 mm everywhere on live Option-C envelope)
    record("void_to_void_wall_clearance", env.wall_audit_passed, {
        "worst_pair": env.worst_void_pair,
        "worst_wall_mm": env.worst_void_wall_mm,
        "limit_mm": SPEC["min_void_wall_mm"],
    })

    # 1. Independent STEP & STL readback for the 4 printable tooling exports
    expected = {
        names["mandrel"]: 1,
        names["mold_pos"]: 1,
        names["mold_neg"]: 1,
        names["plate"]: 3,
    }
    stl_meshes: dict[str, trimesh.Trimesh] = {}
    for name, n_exp in expected.items():
        sh = cq.importers.importStep(str(out_dir / f"{name}.step")).val()
        brep_ok = bool(BRepCheck_Analyzer(sh.wrapped).IsValid())
        solids = sh.Solids()
        bb = sh.BoundingBox()
        svol = float(sum(s.Volume() for s in solids))
        mesh = trimesh.load(str(out_dir / f"{name}.stl"), force="mesh")
        stl_meshes[name] = mesh
        vdiff = abs(float(mesh.volume) - svol) / max(svol, 1e-9) * 100.0
        oh = _check_overhangs(mesh) if name != names["plate"] else None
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

    # 2. Independent BRep & mesh parity: assembled cast void vs live nominal Option-C cup
    void_step = cq.importers.importStep(str(out_dir / f"{names['cup_void_ref']}.step")).val()
    m_void = trimesh.load(str(out_dir / f"{names['cup_void_ref']}.stl"), force="mesh")
    cup_nom = prims["cup_actual"]
    m_nom = _to_trimesh(cup_nom, out_dir / "_v_nom.stl")

    void_genus = int((2 - m_void.euler_number) // 2) if m_void.is_watertight else -1
    nom_genus = int((2 - m_nom.euler_number) // 2) if m_nom.is_watertight else -1
    void_vol = float(void_step.Volume())
    nom_vol = float(cup_nom.Volume())
    vol_diff_pct = abs(void_vol - nom_vol) / max(nom_vol, 1e-9) * 100.0

    pts_v, _ = trimesh.sample.sample_surface(m_void, 5000, seed=42)
    pts_n, _ = trimesh.sample.sample_surface(m_nom, 5000, seed=42)
    d_vn = trimesh.proximity.closest_point(m_nom, pts_v)[1]
    d_nv = trimesh.proximity.closest_point(m_void, pts_n)[1]
    sym_p50 = max(float(np.median(d_vn)), float(np.median(d_nv)))
    sym_p99 = max(float(np.percentile(d_vn, 99)), float(np.percentile(d_nv, 99)))
    sym_max = max(float(np.max(d_vn)), float(np.max(d_nv)))

    report["brep_parity"] = {
        "cast_void_genus": void_genus,
        "nominal_cup_genus": nom_genus,
        "cast_void_vol_mm3": round(void_vol, 2),
        "nominal_cup_vol_mm3": round(nom_vol, 2),
        "vol_diff_mm3": round(void_vol - nom_vol, 2),
        "vol_diff_pct": round(vol_diff_pct, 3),
        "mesh_sym_p50_mm": round(sym_p50, 4),
        "mesh_sym_p99_mm": round(sym_p99, 4),
        "mesh_sym_max_mm": round(sym_max, 4),
    }
    record("exact_cup_brep_parity", (
        void_genus == 0 and nom_genus == 0 and bool(m_void.is_watertight)
        and vol_diff_pct <= 1.0 and sym_p99 <= 0.025 and sym_max <= 0.045
    ), {
        "genus": void_genus,
        "vol_diff_pct": round(vol_diff_pct, 3),
        "sym_p99_mm": round(sym_p99, 4),
        "sym_max_mm": round(sym_max, 4),
    })

    # 3. FCL registration proof in assembled Option-C coordinates
    m_anat, p_anat, n_anat = reconstruct_anatomical_meshes(
        stl_meshes[names["mandrel"]],
        stl_meshes[names["mold_pos"]],
        stl_meshes[names["mold_neg"]],
        env,
    )
    col_mp, d_mp = _fcl(m_anat, p_anat)
    col_mn, d_mn = _fcl(m_anat, n_anat)
    p_sep = p_anat.copy(); p_sep.apply_translation([0.01, 0.0, 0.0])
    n_sep = n_anat.copy(); n_sep.apply_translation([-0.01, 0.0, 0.0])
    col_pn, _ = _fcl(p_sep, n_sep)
    record(
        "fcl_registration_zero_interference",
        (not col_mp) and (not col_mn) and (not col_pn) and d_mp >= 0.08 and d_mn >= 0.08,
        {
            "mandrel_vs_pos_min_mm": d_mp,
            "mandrel_vs_neg_min_mm": d_mn,
            "halves_cones_collision_at_0p02_sep": col_pn,
        },
    )

    # 4. Wall thickness, extraction compliance, and lateral peel audit
    m_nail = _to_trimesh(prims["nail"], out_dir / "_v_nail.stl")
    m_tip_solid = _to_trimesh(prims["tip_core"], out_dir / "_v_tip.stl")
    _, nail_to_exact_mandrel_min = _fcl(m_nail, m_anat)
    _, nail_to_solid_core_min = _fcl(m_nail, m_tip_solid)
    cuticle_bridge_mm = round(float(prims["nail"].BoundingBox().ymin - m_void.bounds[0, 1]), 3)

    y_mid = 0.5 * (float(prims["y_cuticle"]) + float(prims["y_tip"]))
    sec = m_void.section(plane_origin=[0.0, y_mid, 0.0], plane_normal=[0.0, 1.0, 0.0])
    peel_p, peel_n = 0.0, 0.0
    if sec is not None:
        loops = sorted(
            [lp[:, [0, 2]] for lp in sec.discrete if len(lp) >= 3],
            key=lambda p: float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()),
            reverse=True,
        )
        if loops:
            outer = loops[0]
            for sign, is_pos in ((1.0, True), (-1.0, False)):
                up = outer[(outer[:, 0] * sign > 2.0) & (outer[:, 1] >= 3.8)]
                if len(up) > 2:
                    up = up[np.argsort(up[:, 1])]
                    xs = up[:, 0] * sign
                    depth = float(np.max(np.maximum.accumulate(xs[::-1])[::-1] - xs))
                    if is_pos:
                        peel_p = depth
                    else:
                        peel_n = depth

    bead_angle_deg = round(math.degrees(math.atan2(0.25, 0.17)), 1)
    hoop_strain_pct = round(100.0 * (2.0 * math.pi * 0.25) / (2.0 * (14.2 + 12.1 - 4.0)), 2)

    report["extraction_and_walls"] = {
        "nail_to_exact_mandrel_min_mm": round(nail_to_exact_mandrel_min, 3),
        "nail_to_solid_core_min_mm": round(nail_to_solid_core_min, 3),
        "projected_powered_seat_floor_min_mm": round(nail_to_solid_core_min - 0.15, 3),
        "proximal_cuticle_bridge_mm": cuticle_bridge_mm,
        "lateral_peel_pos_neg_mm": [round(peel_p, 3), round(peel_n, 3)],
        "capture_bead_undercut_mm": 0.25,
        "capture_bead_ramp_deg": bead_angle_deg,
        "est_hoop_strain_over_bead_pct": hoop_strain_pct,
        "compliance_bounds": "Shore 30A-60A platinum silicone with release agent; do not pull >80A urethanes dry over the 0.25 mm bead.",
        "post_cast_mouth_trim": "0.10 mm radial land along _mouth(slope) seals rear skirt; trim <=0.10 mm flash flush with curved micro-scissors against a protective spacer.",
    }
    record(
        "floor_and_wall_limits",
        (nail_to_solid_core_min - 0.15 >= 0.50 and nail_to_exact_mandrel_min >= 0.40 and cuticle_bridge_mm >= 1.00),
        {
            "nail_to_exact_mandrel_min_mm": round(nail_to_exact_mandrel_min, 3),
            "projected_powered_floor_mm": round(nail_to_solid_core_min - 0.15, 3),
            "cuticle_bridge_mm": cuticle_bridge_mm,
        },
    )

    # 5. Plate layout (3 watertight tooling parts, 8.0 mm gaps) & support-free overhangs
    plate_mesh = stl_meshes[names["plate"]]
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

    oh_m = report["parts"][names["mandrel"]]["overhangs"]
    oh_p = report["parts"][names["mold_pos"]]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_n = report["parts"][names["mold_neg"]]["overhangs"]["overhang_gt_45_area_mm2"]
    record(
        "support_free_overhangs",
        (
            oh_m["non_bead_gt_45_area_mm2"] <= 2.0
            and oh_m["bead_band_gt_45_area_mm2"] <= 15.0
            and oh_p <= 10.0
            and oh_n <= 10.0
        ),
        {
            "mandrel_non_bead_gt45_mm2": oh_m["non_bead_gt_45_area_mm2"],
            "mandrel_bead_gt45_mm2": oh_m["bead_band_gt_45_area_mm2"],
            "mold_pos_gt45_mm2": oh_p,
            "mold_neg_gt45_mm2": oh_n,
        },
    )

    # 6. Independent 0.40 mm nozzle thin-wall knife-edge audit across mold_pos & mold_neg z_bed slices
    tw_pos = check_mold_thin_walls(stl_meshes[names["mold_pos"]])
    tw_neg = check_mold_thin_walls(stl_meshes[names["mold_neg"]])
    report["parts"][names["mold_pos"]]["thin_walls"] = tw_pos
    report["parts"][names["mold_neg"]]["thin_walls"] = tw_neg
    record(
        "nozzle_thin_wall_free",
        tw_pos["hit_count"] == 0 and tw_neg["hit_count"] == 0,
        {
            "min_wall_mm": tw_pos["min_wall_mm"],
            "mold_pos_hits": tw_pos["hit_count"],
            "mold_neg_hits": tw_neg["hit_count"],
            "mold_pos_max_area_mm2": tw_pos["max_area_mm2"],
            "mold_neg_max_area_mm2": tw_neg["max_area_mm2"],
        },
    )

    # Elastomer volume estimate
    y1 = env.mold_y_range_mm[1]
    pour_len = y1 - 12.8
    ch_vol = (
        math.pi * (SPEC["pour_channel_r_mm"] ** 2) * pour_len
        + math.pi * (SPEC["pour_gate_r_mm"] ** 2) * 3.0
        + math.pi * (SPEC["apex_vent_r_mm"] ** 2) * max(1.0, y1 - float(prims["length"]))
        + (2.0 * SPEC["dorsal_vent_r_mm"]) ** 2 * (y1 - float(prims["y_dorsal_mouth_mm"]))
    )
    report["elastomer_volume_estimate"] = {
        "exact_cup_net_mm3": round(void_vol, 1),
        "exact_cup_net_ml": round(void_vol / 1000.0, 2),
        "channels_and_vents_est_ml": round(ch_vol / 1000.0, 2),
        "total_mold_fill_est_ml": round((void_vol + ch_vol) / 1000.0, 2),
    }

    (out_dir / "verification_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--digit", default="middle", choices=FINGER_DIGITS)
    parser.add_argument("--dir", default=str(Path(__file__).resolve().parent / "exports"))
    args = parser.parse_args()
    rep = verify_digit(args.digit, Path(args.dir))
    for k, v in rep["checks"].items():
        status = "PASS" if v["passed"] else "FAIL"
        print(f"[prod-c:{args.digit}][{status}] {k}: { {kk: vv for kk, vv in v.items() if kk != 'passed'} }")
    if not rep["all_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
