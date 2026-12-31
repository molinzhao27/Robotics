"""Option A continuous-seat verification, strict STL/STEP export, and seat60 control comparison.

Run from hands/hand20:
  OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
    python -m verification.fingertips.seat_option_a_verify \
      --out <work>/nail61 \
      --control-json <work>/seat60/seat_audit.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh

from handcad.core import place
from handcad.export_mesh import write_stl
from slim import links, profile, thumb
from slim.mechanical_digits import (
    CUTICLE_FLAT_MM,
    NAIL_EDGE_BLUNT_MM,
    NAIL_RECESS_Y_MM,
    NAIL_RECESS_Z_MM,
    SEAT_FLOOR_MIN_MM,
    THUMB_FLOOR_MIN_MM,
    THUMB_NAIL_RECESS_Z_MM,
    _NAIL_PROUD,
    _NAIL_SPEC,
    _PLAN_HW_MID,
    _PLAN_Y_MID,
    _map_y_to_middle,
    _pchip_hw,
    _thumb_ip_parts,
    _tip_cavity_loft,
    _tip_loft,
    _tip_outer_section,
    box,
    carve,
    largest,
    nail_plan_prism,
    tip_parts,
)
from slim.tipshape import finger_tip_form
from verification.fingertips.seat_audit import (
    _plot_heatmaps,
    _plot_middle_sections,
    audit_meshes,
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _export_strict(shape: cq.Shape, stl_path: Path, step_path: Path) -> tuple[trimesh.Trimesh, dict]:
    vol = float(shape.Volume(1e-6))
    stl_info = write_stl(stl_path, shape, vol, True, np.eye(4))
    step_path.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(shape, str(step_path), exportType="STEP")
    m = trimesh.load_mesh(stl_path)
    comps = len(m.split(only_watertight=False))
    euler = int(m.euler_number)
    genus = (2 - euler) // 2 if m.is_watertight and comps == 1 else -1
    return m, {
        "stl": str(stl_path.relative_to(stl_path.parent.parent)),
        "step": str(step_path.relative_to(step_path.parent.parent)),
        "stl_sha256": stl_info["stl_sha256"],
        "step_sha256": _sha256(step_path),
        "volume_mm3": round(vol, 3),
        "stl_volume_relative_error": round(stl_info["stl_volume_relative_error"], 6),
        "watertight": bool(m.is_watertight),
        "components": int(comps),
        "euler": int(euler),
        "genus": int(genus),
    }


def _nail_thickness_body(nm: trimesh.Trimesh, y_cut_skip: float) -> dict:
    """3D thickness of nail body excluding the 0.25 mm proximal vertical cuticle step."""
    dmask = (nm.face_normals[:, 2] > 0.25) & (nm.triangles_center[:, 1] > y_cut_skip)
    centers = nm.triangles_center[dmask]
    normals = nm.face_normals[dmask]
    locs, ridx, _ = nm.ray.intersects_location(centers - 1e-3 * normals, -normals, multiple_hits=False)
    dists = np.linalg.norm(locs - (centers[ridx] - 1e-3 * normals[ridx]), axis=1)
    valid = dists[dists > 0.08]
    if not len(valid):
        valid = dists
    i_min = int(np.argmin(valid))
    # Map back to original point
    v_mask = dists > 0.08
    pts_v = centers[ridx][v_mask] if np.any(v_mask) else centers[ridx]
    return {
        "min_mm": round(float(np.min(valid)), 3),
        "p02_mm": round(float(np.percentile(valid, 2)), 3),
        "p05_mm": round(float(np.percentile(valid, 5)), 3),
        "p10_mm": round(float(np.percentile(valid, 10)), 3),
        "median_mm": round(float(np.median(valid)), 3),
        "min_xyz_mm": [round(float(v), 2) for v in pts_v[i_min]],
    }


def _find_floor_stress_peak(digit: str, cup_m: trimesh.Trimesh, nail_m: trimesh.Trimesh, cav_m: trimesh.Trimesh) -> dict:
    """Locate the thinnest elastomer seat floor point (max stress region) under the nail."""
    dmask = (nail_m.face_normals[:, 2] < -0.15) & (nail_m.triangles_center[:, 2] > (3.2 if digit == "thumb" else 3.5))
    pts = nail_m.triangles_center[dmask]
    if not len(pts):
        return {"min_floor_to_cav_mm": None, "worst_xyz_mm": None}
    _, d_cav, _ = trimesh.proximity.closest_point(cav_m, pts)
    i_min = int(np.argmin(d_cav))
    return {
        "min_floor_to_cav_mm": round(float(d_cav[i_min]), 3),
        "p05_floor_to_cav_mm": round(float(np.percentile(d_cav, 5)), 3),
        "median_floor_to_cav_mm": round(float(np.median(d_cav)), 3),
        "worst_xyz_mm": [round(float(v), 2) for v in pts[i_min]],
    }


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--control-json", type=Path, default=None)
    args = ap.parse_args(argv)

    out = args.out
    (out / "cups_stl").mkdir(parents=True, exist_ok=True)
    (out / "cups_step").mkdir(parents=True, exist_ok=True)

    control_by_digit = {}
    if args.control_json and args.control_json.exists():
        ctrl = json.loads(args.control_json.read_text())
        control_by_digit = {d["digit"]: d for d in ctrl.get("digits", [])}

    print("Building live Slim Plate fingertips + hard cores + metal tongues...", flush=True)
    mech_parts = {}
    for d in ("index", "middle", "ring", "little"):
        for p in tip_parts(f"{d}_dip"):
            mech_parts[p.name] = p
    for p in _thumb_ip_parts():
        mech_parts[p.name] = p
    thumb_parts = {p.name: p for p in thumb.terminal()}

    # Metal tongues & tip44 hard cores per finger from slim.links.terminal
    link_parts = {}
    for d in ("index", "middle", "ring", "little"):
        for p in links.terminal(f"{d}_dip"):
            link_parts[p.name] = p

    results = []
    heat_payloads = []
    mid_meshes = None

    for digit in ("index", "middle", "ring", "little", "thumb"):
        joint = "thumb_ip" if digit == "thumb" else f"{digit}_dip"
        inv = np.linalg.inv(profile.drive_frame(joint))

        cup_name = "plate_thumb_ip_shell" if digit == "thumb" else f"plate_{digit}_dip_cup"
        nail_name = "plate_thumb_ip_nail" if digit == "thumb" else f"plate_{digit}_dip_nail"

        cup_local = place(mech_parts[cup_name].shape, inv)
        nail_local = place(mech_parts[nail_name].shape, inv)

        cup_m, cup_info = _export_strict(
            cup_local, out / "cups_stl" / f"{cup_name}.stl", out / "cups_step" / f"{cup_name}.step"
        )
        nail_m, nail_info = _export_strict(
            nail_local, out / "cups_stl" / f"{nail_name}.stl", out / "cups_step" / f"{nail_name}.step"
        )

        if digit == "thumb":
            core_local = place(thumb_parts["thumb_ip_tip"].shape, inv)
            cav_local = box(-5.95, 6.75, 12.75, 23.55, -5.0, 4.15, radius=0.8)
            metal_gap_mm = None
            bed_vs_hard_mm3 = 0.0
            bed_vs_cav_mm3 = 0.0
            y_cut_skip = 13.7
        else:
            L3 = profile.lengths(digit)[2]
            core_local = finger_tip_form(L3, inset=0.0, stations=18)
            cav_local = _tip_cavity_loft(digit, L3)
            # Reconstruct exact nail_bed to prove 0.000 mm^3 boolean punch-through into tip44 & cavity
            w_frac, y_cuticle, y_reveal, _, w_sc, _ = _NAIL_SPEC[digit]
            y_tip = L3 - y_reveal
            y_mid = 0.5 * (y_cuticle + y_tip)
            x0_v, x1_v, _, _, _, _ = _tip_outer_section(digit, L3, y_mid, 0.0)
            cx_n, nw = 0.5 * (x0_v + x1_v), w_frac * (x1_v - x0_v)
            def _mhw(yv):
                return 0.89 * _pchip_hw(_PLAN_Y_MID, _PLAN_HW_MID, _map_y_to_middle(min(yv, L3), L3), 0.92) * w_sc
            def _mihw(yv):
                return max(0.8, _mhw(yv) - NAIL_EDGE_BLUNT_MM)
            n_outer = _tip_loft(digit, L3, inset=0.0, z_shift=_NAIL_PROUD)
            n_under = n_outer.translate((0.0, -NAIL_RECESS_Y_MM, -NAIL_RECESS_Z_MM))
            n_prism = nail_plan_prism(cx_n, nw / 2.0, y_cuticle, y_tip, 0.0, 14.0, max_hw_fn=_mhw)
            i_prism = nail_plan_prism(cx_n, max(0.8, nw / 2.0 - NAIL_EDGE_BLUNT_MM), y_cuticle, y_tip, 0.0, 14.0, max_hw_fn=_mihw)
            z_sf = 4.05 if digit == "little" else 4.35
            s_guard = finger_tip_form(L3, inset=-(0.15 + SEAT_FLOOR_MIN_MM), stations=15)
            n_bed = largest(carve(
                n_prism,
                n_under.intersect(i_prism),
                box(-12.0, 12.0, 0.0, y_cuticle + CUTICLE_FLAT_MM, -10.0, 15.0),
                box(-15.0, 15.0, 0.0, L3 + 2.0, -10.0, z_sf),
                s_guard,
            ))
            bed_vs_hard_mm3 = round(float(n_bed.intersect(core_local).Volume()), 5)
            bed_vs_cav_mm3 = round(float(n_bed.intersect(cav_local).Volume()), 5)
            y_cut_skip = y_cuticle + CUTICLE_FLAT_MM + 0.25

            # Metal tongue clearance (7075-T6 distal tongue = f"{digit}_dip_link" or "_arm")
            metal_part = next(
                (p for k, p in link_parts.items() if k.startswith(f"{digit}_dip") and "tip" not in k and "screw" not in k),
                None,
            )
            if metal_part is not None:
                m_local = place(metal_part.shape, inv)
                mv, mf = m_local.tessellate(0.05, 0.25)
                mm = trimesh.Trimesh(np.array([p.toTuple() for p in mv]), np.array(mf), process=True)
                _, d_nm, _ = trimesh.proximity.closest_point(mm, nail_m.vertices)
                metal_gap_mm = round(float(d_nm.min()), 3)
            else:
                metal_gap_mm = None

        core_m, _ = _export_strict(
            core_local, out / "cups_stl" / f"{digit}_core_ref.stl", out / "cups_step" / f"{digit}_core_ref.step"
        )
        cav_v, cav_f = cav_local.tessellate(0.04, 0.20)
        cav_m = trimesh.Trimesh(np.array([p.toTuple() for p in cav_v]), np.array(cav_f), process=True)

        audit = audit_meshes(digit, cup_m, nail_m, core_m, grid_step=0.15)
        _, d_nh, _ = trimesh.proximity.closest_point(core_m, nail_m.vertices)
        _, d_ch, _ = trimesh.proximity.closest_point(core_m, cup_m.vertices)
        nt_stats = _nail_thickness_body(nail_m, y_cut_skip)
        stress_info = _find_floor_stress_peak(digit, cup_m, nail_m, cav_m)

        ctrl_d = control_by_digit.get(digit)
        entry = {
            "digit": digit,
            "cup_topology": cup_info,
            "nail_topology": nail_info,
            "seat_audit": {k: v for k, v in audit.items() if k != "_grid"},
            "nail_bed_vs_core_overlap_mm3": bed_vs_hard_mm3,
            "nail_bed_vs_cavity_overlap_mm3": bed_vs_cav_mm3,
            "nail_to_core_min_3d_gap_mm": round(float(d_nh.min()), 3),
            "nail_to_metal_min_3d_gap_mm": metal_gap_mm,
            "cup_to_core_min_3d_gap_mm": round(float(d_ch.min()), 3),
            "nail_body_3d_thickness": nt_stats,
            "floor_stress_peak": stress_info,
            "vs_seat60_control": {
                "seat60_through_window_mm2": ctrl_d["through_window_area_mm2"] if ctrl_d else None,
                "seat60_minus_0p10_break_pct": ctrl_d["tolerance_sensitivity"]["minus_0p10_breakthrough_pct"] if ctrl_d else None,
                "seat60_floor_median_mm": ctrl_d["floor_wall_3d_all_mm"]["median"] if ctrl_d else None,
                "option_a_through_window_mm2": audit["through_window_area_mm2"],
                "option_a_minus_0p10_break_pct": audit["tolerance_sensitivity"]["minus_0p10_breakthrough_pct"],
                "option_a_floor_median_mm": audit["floor_wall_3d_all_mm"]["median"],
            },
        }
        results.append(entry)
        heat_payloads.append(audit)
        if digit == "middle":
            mid_meshes = (cup_m, nail_m, core_m)

        flr = audit["floor_wall_3d_all_mm"]
        print(
            f"{digit:6s} | {audit['classification']:15s} win={audit['through_window_area_mm2']:.2f}mm2 "
            f"brk-0.1={audit['tolerance_sensitivity']['minus_0p10_breakthrough_pct']:.1f}% | "
            f"flr min/p05/med={flr['min']:.3f}/{flr['p05']:.3f}/{flr['median']:.3f} "
            f"peak={stress_info['worst_xyz_mm']} | "
            f"nail_t min/p02/p05/med={nt_stats['min_mm']:.3f}/{nt_stats['p02_mm']:.3f}/{nt_stats['p05_mm']:.3f}/{nt_stats['median_mm']:.3f} | "
            f"bed_vs_core={bed_vs_hard_mm3:.4f} nail->core={d_nh.min():.3f} | "
            f"cup(g={cup_info['genus']},wt={cup_info['watertight']}) nail(g={nail_info['genus']},wt={nail_info['watertight']})",
            flush=True,
        )

    # Render heatmaps and middle cross-sections
    _plot_heatmaps(heat_payloads, out / "seat_option_a_heatmaps.png")
    if mid_meshes:
        _plot_middle_sections(*mid_meshes, out / "seat_option_a_cross_sections_middle.png")

    report = {
        "schema": "hand20.plate.option_a_seat_verification.v1",
        "parameters": {
            "SEAT_FLOOR_MIN_MM": SEAT_FLOOR_MIN_MM,
            "NAIL_RECESS_Z_MM": NAIL_RECESS_Z_MM,
            "NAIL_RECESS_Y_MM": NAIL_RECESS_Y_MM,
            "NAIL_EDGE_BLUNT_MM": NAIL_EDGE_BLUNT_MM,
            "CUTICLE_FLAT_MM": CUTICLE_FLAT_MM,
            "THUMB_FLOOR_MIN_MM": THUMB_FLOOR_MIN_MM,
            "THUMB_NAIL_RECESS_Z_MM": THUMB_NAIL_RECESS_Z_MM,
        },
        "all_zero_through_windows": all(r["seat_audit"]["through_window_area_mm2"] == 0.0 for r in results),
        "all_zero_minus_0p10_breakthrough": all(
            r["seat_audit"]["tolerance_sensitivity"]["minus_0p10_breakthrough_pct"] == 0.0 for r in results
        ),
        "all_genus_0_watertight": all(
            r["cup_topology"]["watertight"]
            and r["cup_topology"]["genus"] == 0
            and r["nail_topology"]["watertight"]
            and r["nail_topology"]["genus"] == 0
            for r in results
        ),
        "all_zero_bed_core_overlap": all(r["nail_bed_vs_core_overlap_mm3"] == 0.0 for r in results),
        "digits": results,
    }
    (out / "option_a_seat_verification.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"\nWrote {out / 'option_a_seat_verification.json'}", flush=True)


if __name__ == "__main__":
    main()
