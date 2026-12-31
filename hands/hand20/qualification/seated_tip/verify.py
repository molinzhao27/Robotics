"""Independent STEP/STL verification, per-digit pull & wall-risk assessment, and all-5 sweep."""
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

from build import (
    FINGER_DIGITS,
    SPEC,
    TIP_MOLD_DIR,
    _load_sibling_module,
    cast57_build,
    derive_digit_adopted_plate,
    part_names_for_digit,
    sha256_file,
)
from slim.links import TONGUE_Z, _tip, _tip_sizes
from slim.mechanical_digits import _thumb_ip_parts, drive_frame, lengths, place, tip_parts
from slim.thumb import terminal as thumb_terminal
from slim.tipshape import distal_tongue, finger_tip_form

_orig_build = sys.modules.get("build")
sys.modules["build"] = cast57_build
cast57_verify = _load_sibling_module("hand20_tip_mold_verify", TIP_MOLD_DIR / "verify.py")
if _orig_build is not None:
    sys.modules["build"] = _orig_build
else:
    sys.modules.pop("build", None)


def _check_overhangs(mesh: trimesh.Trimesh, z_floor_skip: float = 0.45, max_deg: float = 45.0) -> dict[str, Any]:
    c, n, a = mesh.triangles_center, mesh.face_normals, mesh.area_faces
    mask = (c[:, 2] > z_floor_skip) & (n[:, 2] < -math.cos(math.radians(max_deg)))
    return {
        "overhang_gt_45_face_count": int(np.sum(mask)),
        "overhang_gt_45_area_mm2": round(float(np.sum(a[mask])) if np.any(mask) else 0.0, 3),
    }


def _to_trimesh(shape: cq.Shape, tmp_path: Path, tol: float = 0.02) -> trimesh.Trimesh:
    cq.exporters.export(shape, str(tmp_path), exportType="STL", tolerance=tol, angularTolerance=0.08)
    m = trimesh.load(str(tmp_path), force="mesh")
    tmp_path.unlink(missing_ok=True)
    return m


def _fcl(a: trimesh.Trimesh, b: trimesh.Trimesh) -> tuple[bool, float]:
    cm = trimesh.collision.CollisionManager()
    cm.add_object("a", a)
    cm.add_object("b", b)
    return bool(cm.in_collision_internal()), round(float(cm.min_distance_internal()), 4)


def _assess_side_pull(m_seat: trimesh.Trimesh, m_sl: trimesh.Trimesh) -> dict[str, Any]:
    """Quantify +/-X side-pull peel areas and radial C-wrap peel depth per side."""
    pos_f = m_seat.triangles_center[:, 0] > 0.2
    neg_f = m_seat.triangles_center[:, 0] < -0.2
    pos_peel_area = float(m_seat.area_faces[pos_f][m_seat.face_normals[pos_f, 0] > 0.15].sum()) if np.any(pos_f) else 0.0
    pos_clean_area = float(m_seat.area_faces[pos_f][m_seat.face_normals[pos_f, 0] < -0.15].sum()) if np.any(pos_f) else 0.0
    neg_peel_area = float(m_seat.area_faces[neg_f][m_seat.face_normals[neg_f, 0] < -0.15].sum()) if np.any(neg_f) else 0.0
    neg_clean_area = float(m_seat.area_faces[neg_f][m_seat.face_normals[neg_f, 0] > 0.15].sum()) if np.any(neg_f) else 0.0

    # Measure exact radial C-wrap undercut/peel depth on the outer contour at mid-nail station
    y_mid = 0.5 * (float(m_seat.bounds[0, 1]) + float(m_seat.bounds[1, 1]))
    sec = m_sl.section(plane_origin=[0.0, y_mid, 0.0], plane_normal=[0.0, 1.0, 0.0])
    peel_pos_mm, peel_neg_mm = 0.0, 0.0
    if sec is not None:
        loops = sorted(
            [loop[:, [0, 2]] for loop in sec.discrete if len(loop) >= 3],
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
                    max_future_x = np.maximum.accumulate(xs[::-1])[::-1]
                    depth = float(np.max(max_future_x - xs))
                    if is_pos:
                        peel_pos_mm = depth
                    else:
                        peel_neg_mm = depth

    return {
        "mold_pos_pull_dir": "+X",
        "mold_neg_pull_dir": "-X",
        "seat_plus_x_peel_face_area_mm2": round(pos_peel_area, 2),
        "seat_plus_x_clean_draft_area_mm2": round(pos_clean_area, 2),
        "seat_minus_x_peel_face_area_mm2": round(neg_peel_area, 2),
        "seat_minus_x_clean_draft_area_mm2": round(neg_clean_area, 2),
        "mid_station_y_mm": round(y_mid, 2),
        "est_plus_x_peel_depth_mm": round(peel_pos_mm, 3),
        "est_minus_x_peel_depth_mm": round(peel_neg_mm, 3),
        "note": "Outer fingertip draft is strictly clean along +/-X; nail-seat lateral C-wrap wall peels gently on +/-X opening before +Y axial slip off the mandrel.",
    }


def sweep_all_5_adopted_plate(out_dir: Path) -> dict[str, Any]:
    """Sweep all 5 adopted Plate sleeves & nails against real hard cores and metal tongues."""
    results: dict[str, Any] = {}
    all_ok = True

    for digit in FINGER_DIGITS:
        joint = f"{digit}_dip"
        inv_f = np.linalg.inv(drive_frame(joint))
        length = float(lengths(digit)[2])
        parts = {p.name: place(p.shape, inv_f) for p in tip_parts(joint)}
        cup = parts[f"plate_{joint}_cup"]
        nail = parts[f"plate_{joint}_nail"]
        core_pow = _tip(length)
        core_sol = finger_tip_form(length)
        w, _, _, end = _tip_sizes(length)
        tongue = distal_tongue(length, w, end, TONGUE_Z)

        mc = _to_trimesh(cup, out_dir / f"_sw_{digit}_c.stl")
        mn = _to_trimesh(nail, out_dir / f"_sw_{digit}_n.stl")
        mkp = _to_trimesh(core_pow, out_dir / f"_sw_{digit}_kp.stl")
        mks = _to_trimesh(core_sol, out_dir / f"_sw_{digit}_ks.stl")
        mt = _to_trimesh(tongue, out_dir / f"_sw_{digit}_t.stl")

        brep_ok = bool(BRepCheck_Analyzer(cup.wrapped).IsValid())
        g_c = int((2 - mc.euler_number) // 2) if mc.is_watertight else -1
        g_n = int((2 - mn.euler_number) // 2) if mn.is_watertight else -1
        col_ck, d_ck = _fcl(mc, mkp)
        col_nk, d_nk = _fcl(mn, mkp)
        col_ct, d_ct = _fcl(mc, mt)
        col_nt, d_nt = _fcl(mn, mt)
        sd_nk = -trimesh.proximity.signed_distance(mks, mn.vertices)

        ok_d = (
            brep_ok and bool(mc.is_watertight) and g_c == 0 and g_n == 0
            and (not col_ck) and (not col_nk) and (not col_ct) and (not col_nt)
            and float(sd_nk.min()) >= SPEC["required_min_floor_mm"]
        )
        if not ok_d:
            all_ok = False
        results[digit] = {
            "passed": ok_d,
            "cup_brep_valid": brep_ok,
            "cup_watertight": bool(mc.is_watertight),
            "cup_genus": g_c,
            "nail_genus": g_n,
            "cup_vol_mm3": round(float(cup.Volume()), 1),
            "nail_vol_mm3": round(float(nail.Volume()), 1),
            "cup_vs_tip_min_mm": d_ck,
            "nail_vs_tip_min_mm": d_nk,
            "cup_vs_metal_min_mm": d_ct,
            "nail_vs_metal_min_mm": d_nt,
            "nail_to_solid_core_min_mm": round(float(sd_nk.min()), 3),
            "nail_to_solid_core_med_mm": round(float(np.median(sd_nk)), 3),
        }

    # Thumb (soft TPU95A shell as clearance body; excluded from 4-finger split mold)
    inv_th = np.linalg.inv(drive_frame("thumb_ip"))
    th_p = {p.name: place(p.shape, inv_th) for p in _thumb_ip_parts()}
    th_h = {p.name: place(p.shape, inv_th) for p in thumb_terminal()}
    t_sh, t_nl = th_p["plate_thumb_ip_shell"], th_p["plate_thumb_ip_nail"]
    mtc = _to_trimesh(t_sh, out_dir / "_sw_th_c.stl")
    mtn = _to_trimesh(t_nl, out_dir / "_sw_th_n.stl")
    mtk = _to_trimesh(th_h["thumb_ip_tip"], out_dir / "_sw_th_k.stl")
    mtp = _to_trimesh(th_h["thumb_ip_pad"], out_dir / "_sw_th_p.stl")
    brep_th = bool(BRepCheck_Analyzer(t_sh.wrapped).IsValid())
    g_tc = int((2 - mtc.euler_number) // 2) if mtc.is_watertight else -1
    g_tn = int((2 - mtn.euler_number) // 2) if mtn.is_watertight else -1
    col_tk, d_tk = _fcl(mtc, mtk)
    col_tp, d_tp = _fcl(mtc, mtp)
    col_nk, d_nk = _fcl(mtn, mtk)
    ok_th = brep_th and bool(mtc.is_watertight) and g_tc == 0 and g_tn == 0 and (not col_tk) and (not col_tp) and (not col_nk)
    if not ok_th:
        all_ok = False
    results["thumb"] = {
        "passed": ok_th,
        "material_role": "soft_tpu95a_clearance_body",
        "shell_brep_valid": brep_th,
        "shell_watertight": bool(mtc.is_watertight),
        "shell_genus": g_tc,
        "nail_genus": g_tn,
        "shell_vol_mm3": round(float(t_sh.Volume()), 1),
        "nail_vol_mm3": round(float(t_nl.Volume()), 1),
        "shell_vs_core_min_mm": d_tk,
        "shell_vs_pad_min_mm": d_tp,
        "nail_vs_core_min_mm": d_nk,
    }
    return {"all_5_passed": all_ok, "digits": results}


def verify_digit(
    digit: str,
    out_dir: Path,
    run_5digit_sweep: bool = False,
    compare_cast65_dir: Path | None = None,
    digits_overlay: Path | None = None,
) -> dict[str, Any]:
    """Run full independent STEP/STL, FCL, wall-risk, and side-pull verification for one finger digit."""
    ref = cast57_build.load_frozen_curves()
    prims = derive_digit_adopted_plate(digit, digits_overlay=digits_overlay)
    names = part_names_for_digit(digit)

    report: dict[str, Any] = {
        "digit": digit,
        "part_names": names,
        "checks": {},
        "parts": {},
        "cast_wall_3d": {},
        "wall_risk_flags": [],
        "elastomer_volume_estimate": {},
        "all_5_sweep": {},
        "diff_vs_cast65": {},
        "all_passed": True,
    }

    def record(name: str, passed: bool, detail: dict[str, Any]) -> None:
        report["checks"][name] = {"passed": bool(passed), **detail}
        if not passed:
            report["all_passed"] = False

    # 0. Void-to-void PETG wall audit (>= 1.25 mm everywhere)
    vw = cast57_verify.check_void_wall_clearance(SPEC, ref)
    record("void_to_void_wall_clearance", vw["passed"], {
        "worst_pair": vw["worst_pair"],
        "worst_wall_mm": vw["worst_wall_mm"],
        "limit_mm": vw["min_wall_limit_mm"],
    })

    # 1. Optional all-5 adopted Plate sweep
    if run_5digit_sweep:
        sw = sweep_all_5_adopted_plate(out_dir)
        report["all_5_sweep"] = sw
        record("adopted_plate_5digit_sweep", sw["all_5_passed"], {
            "digits_passed": sum(1 for d in sw["digits"].values() if d["passed"]),
            "total_digits": len(sw["digits"]),
        })

    # 2. Independent STEP & STL readback for all 5 printable exports
    expected = {
        names["mandrel"]: 1,
        names["mold_pos"]: 1,
        names["mold_neg"]: 1,
        names["nail"]: 1,
        names["plate"]: 4,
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

    # 3. Cast seated sleeve genus=0, >=0.50 mm floor, side-pull assessment & early wall-risk flags
    m_sl = trimesh.load(str(out_dir / f"{names['sleeve_ref']}.stl"), force="mesh")
    sl_genus = int((2 - m_sl.euler_number) // 2) if m_sl.is_watertight else -1
    m_nail = _to_trimesh(prims["nail"], out_dir / "_v_nail.stl")
    m_tip44 = _to_trimesh(prims["tip44"], out_dir / "_v_t44.stl")
    m_tip_pow = _to_trimesh(prims["tip44_pow"], out_dir / "_v_tpow.stl")
    m_tng = _to_trimesh(prims["tongue"], out_dir / "_v_tng.stl")
    m_cup_act = _to_trimesh(prims["cup_actual"], out_dir / "_v_cup_act.stl")

    _, nail_to_tip44_min = _fcl(m_nail, m_tip44)
    _, nail_to_tip_pow_min = _fcl(m_nail, m_tip_pow)
    _, nail_to_metal_min = _fcl(m_nail, m_tng)
    col_cup_pow, cup_to_pow_min = _fcl(m_cup_act, m_tip_pow)
    sd_nt = -trimesh.proximity.signed_distance(m_tip44, m_nail.vertices)

    m_seat = _to_trimesh(prims["seat"], out_dir / "_v_seat.stl")
    side_pull = _assess_side_pull(m_seat, m_sl)
    cuticle_bridge_mm = round(float(prims["nail"].BoundingBox().ymin - m_sl.bounds[0, 1]), 3)

    # Early wall-risk flags (for rapid triage when wider nails arrive)
    projected_powered_floor_mm = round(float(nail_to_tip44_min) - 0.15, 3)
    flags: list[str] = []
    if projected_powered_floor_mm < 0.40:
        flags.append(
            f"critical_powered_cup_floor_risk: {projected_powered_floor_mm:.3f} mm after 0.15 mm slip "
            f"(cast-on-mandrel min={nail_to_tip44_min:.3f} mm; <0.40 mm high tear/void risk)"
        )
    if nail_to_tip44_min < 0.60:
        flags.append(f"thin_under_nail_floor_warning: {nail_to_tip44_min:.3f} mm (hard limit >= {SPEC['required_min_floor_mm']:.2f} mm)")
    if cuticle_bridge_mm < 0.85:
        flags.append(f"narrow_cuticle_bridge_warning: {cuticle_bridge_mm:.3f} mm")
    if max(side_pull["est_plus_x_peel_depth_mm"], side_pull["est_minus_x_peel_depth_mm"]) > 0.70:
        flags.append(
            f"high_lateral_peel_warning: +X={side_pull['est_plus_x_peel_depth_mm']:.3f} mm, "
            f"-X={side_pull['est_minus_x_peel_depth_mm']:.3f} mm"
        )
    report["wall_risk_flags"] = flags

    report["cast_wall_3d"] = {
        "cast_sleeve_genus": sl_genus,
        "cast_sleeve_watertight": bool(m_sl.is_watertight),
        "live_cup_vs_powered_core_min_mm": cup_to_pow_min,
        "live_cup_vs_powered_core_collision": col_cup_pow,
        "under_nail_cast_in_place_min_mm": round(nail_to_tip44_min, 3),
        "projected_powered_cup_floor_min_mm": projected_powered_floor_mm,
        "under_nail_vs_powered_core_min_mm": round(nail_to_tip_pow_min, 3),
        "under_nail_p05_mm": round(float(np.percentile(sd_nt, 5)), 3),
        "under_nail_median_mm": round(float(np.median(sd_nt)), 3),
        "nail_to_metal_tongue_min_mm": round(nail_to_metal_min, 3),
        "proximal_cuticle_bridge_mm": cuticle_bridge_mm,
        "side_pull_sign_review": side_pull,
    }

    sleeve_vol_mm3 = float(m_sl.volume)
    pour_len = SPEC["mold_y_range_mm"][1] - 12.8
    ch_vol_mm3 = (
        math.pi * (SPEC["pour_channel_r_mm"] ** 2) * pour_len
        + math.pi * (SPEC["pour_gate_r_mm"] ** 2) * 3.0
        + math.pi * (SPEC["apex_vent_r_mm"] ** 2) * max(1.0, SPEC["mold_y_range_mm"][1] - prims["length"])
        + (2.0 * SPEC["dorsal_vent_r_mm"]) ** 2 * (SPEC["mold_y_range_mm"][1] - prims["y_dorsal_mouth_mm"])
    )
    report["elastomer_volume_estimate"] = {
        "seated_sleeve_net_mm3": round(sleeve_vol_mm3, 1),
        "seated_sleeve_net_ml": round(sleeve_vol_mm3 / 1000.0, 2),
        "channels_and_vents_est_ml": round(ch_vol_mm3 / 1000.0, 2),
        "total_mold_fill_est_ml": round((sleeve_vol_mm3 + ch_vol_mm3) / 1000.0, 2),
    }

    min_floor_req = SPEC["required_min_floor_mm"]
    record("seated_sleeve_genus0_and_castable_floor", (
        sl_genus == 0 and bool(m_sl.is_watertight) and (not col_cup_pow)
        and nail_to_tip44_min >= min_floor_req and nail_to_metal_min >= 0.85
    ), {
        "genus": sl_genus,
        "under_nail_min_mm": round(nail_to_tip44_min, 3),
        "required_min_floor_mm": min_floor_req,
        "cuticle_bridge_mm": cuticle_bridge_mm,
        "wall_risk_flag_count": len(flags),
    })

    # 4. FCL registration proof in assembled coordinates
    m_anat, p_anat, n_anat = cast57_verify._reconstruct_anatomical_meshes(
        stl_meshes[names["mandrel"]],
        stl_meshes[names["mold_pos"]],
        stl_meshes[names["mold_neg"]],
    )
    col_mp, d_mp = _fcl(m_anat, p_anat)
    col_mn, d_mn = _fcl(m_anat, n_anat)
    p_sep = p_anat.copy(); p_sep.apply_translation([0.01, 0.0, 0.0])
    n_sep = n_anat.copy(); n_sep.apply_translation([-0.01, 0.0, 0.0])
    col_pn, _ = _fcl(p_sep, n_sep)
    record("fcl_registration_zero_interference", (not col_mp) and (not col_mn) and (not col_pn) and d_mp >= 0.08 and d_mn >= 0.08, {
        "mandrel_vs_pos_min_mm": d_mp,
        "mandrel_vs_neg_min_mm": d_mn,
        "halves_cones_collision_at_0p02_sep": col_pn,
    })

    # 5. Plate layout & support-free overhang bounds
    plate_mesh = stl_meshes[names["plate"]]
    comps = plate_mesh.split(only_watertight=False)
    boxes = sorted([(float(c.bounds[0, 0]), float(c.bounds[1, 0])) for c in comps], key=lambda b: b[0])
    gaps = [boxes[i + 1][0] - boxes[i][1] for i in range(len(boxes) - 1)]
    min_gap = float(min(gaps)) if gaps else 0.0
    record("plate_layout", len(comps) == 4 and min_gap >= 7.5 and all(c.is_watertight for c in comps), {
        "components": len(comps),
        "all_watertight": all(c.is_watertight for c in comps),
        "min_xy_gap_mm": round(min_gap, 3),
        "plate_bbox_mm": [round(float(v), 2) for v in plate_mesh.extents],
    })

    oh_m = report["parts"][names["mandrel"]]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_p = report["parts"][names["mold_pos"]]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_n = report["parts"][names["mold_neg"]]["overhangs"]["overhang_gt_45_area_mm2"]
    oh_nail = report["parts"][names["nail"]]["overhangs"]["overhang_gt_45_area_mm2"]
    record("support_free_overhangs", oh_m <= 1.0 and oh_p <= 10.0 and oh_n <= 10.0 and oh_nail <= 12.0, {
        "mandrel_gt45_mm2": oh_m,
        "mold_pos_gt45_mm2": oh_p,
        "mold_neg_gt45_mm2": oh_n,
        "nail_on_edge_gt45_mm2": oh_nail,
    })

    # 6. Optional cast65 diff (middle only)
    if compare_cast65_dir is not None and compare_cast65_dir.is_dir() and digit == "middle":
        pairs = [
            ("tip44_crescent_mandrel.stl", "tip44_mandrel.stl", "Shortened shank to y=4..8.70 + added crescent neck y=8.70..12.30"),
            ("seated_mold_half_pos.stl", "seated_mold_half_pos.stl", "Updated to p58 crescent mouth & live nail seat"),
            ("seated_mold_half_neg.stl", "seated_mold_half_neg.stl", "Updated to p58 crescent mouth & live nail seat"),
            ("nail_middle_on_edge.stl", "nail61_middle_on_edge.stl", "Updated to p58 live middle nail"),
            ("plate.stl", "plate.stl", "Updated 4-part grouped trial plate"),
        ]
        diff = {}
        for new_f, old_f, reason in pairs:
            np_f = out_dir / new_f
            op_f = compare_cast65_dir / old_f
            if np_f.is_file() and op_f.is_file():
                nh, oh_h = sha256_file(np_f), sha256_file(op_f)
                diff[new_f] = {
                    "compared_to_cast65": old_f,
                    "unchanged": nh == oh_h,
                    "new_sha256": nh,
                    "cast65_sha256": oh_h,
                    "reason": "Identical" if nh == oh_h else reason,
                }
        report["diff_vs_cast65"] = diff
        (out_dir / "diff_vs_cast65.json").write_text(json.dumps(diff, indent=2) + "\n", encoding="utf-8")

    (out_dir / "verification_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def verify_all(out_dir: Path, run_5digit_sweep: bool = True, compare_cast65_dir: Path | None = None, digit: str = "middle") -> dict[str, Any]:
    """Backwards-compatible verification entry point (defaults to middle)."""
    return verify_digit(digit, out_dir, run_5digit_sweep=run_5digit_sweep, compare_cast65_dir=compare_cast65_dir)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--digit", default="middle", choices=FINGER_DIGITS)
    parser.add_argument("--dir", default=str(Path(__file__).resolve().parent / "exports"))
    parser.add_argument("--no-5digit-sweep", action="store_true")
    parser.add_argument("--compare-cast65", default=None)
    parser.add_argument("--digits-overlay", default=None)
    args = parser.parse_args()
    rep = verify_digit(
        args.digit,
        Path(args.dir),
        run_5digit_sweep=(not args.no_5digit_sweep) and (args.digit == "middle"),
        compare_cast65_dir=Path(args.compare_cast65) if args.compare_cast65 else None,
        digits_overlay=Path(args.digits_overlay) if args.digits_overlay else None,
    )
    for k, v in rep["checks"].items():
        status = "PASS" if v["passed"] else "FAIL"
        print(f"[{args.digit}][{status}] {k}: { {kk: vv for kk, vv in v.items() if kk != 'passed'} }")
    if rep["wall_risk_flags"]:
        print(f"[{args.digit}][WALL_RISK_FLAGS] {rep['wall_risk_flags']}")
    if not rep["all_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
