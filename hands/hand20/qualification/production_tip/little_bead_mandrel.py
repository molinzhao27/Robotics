"""Companion +0.10 mm radial bead-engagement mandrel for the removable R_little_A2 mold.

Standalone additive module for `qualification/production_tip/` on top of `cast235/little_relief.py`
(`research_only: true`, `no_certification: true`, `physical_casting_on_hold: true`).

Design intent:
  - Test the nominal `0.25 mm` stock mandrel (`prod_c_R_little_A2_mandrel`) FIRST.
  - Deploy this companion mandrel (`prod_c_R_little_A2_mandrel_bead0p35`) ONLY if baseline bench
    casting yields a loose fit on the unchanged hard `little_dip_tip` core.
  - Uses the IDENTICAL two-half A2 mold (`mold_pos`, `mold_neg`, zero outer-surface or dowel changes)
    and the IDENTICAL unchanged hard `little_dip_tip` core (whose groove is already `0.350 mm` deep
    at `X = +-6.130 mm`, `Z = -5.350 / +4.850 mm` across `Y = 12.85..13.65 mm`).
  - Carves the mandrel bead groove `0.10 mm` deeper (`depth = 0.35 mm` instead of `0.25 mm`) ONLY
    within `BEAD = (12.95, 13.12, 13.38, 13.55) mm`, fading smoothly to `0.0` at both ends.
    Result: cast elastomer bead protrudes `+0.10 mm` further inward to sit line-to-line (`0.000 mm`
    nominal radial clearance) on the floor of the `0.350 mm` hard core groove without bottoming out
    or pushing the proximal skirt outward toward the DIP motor.
  - Also exports an optional standalone bare-prototype hard `little_dip_tip` fit surrogate with
    exact `0.350 mm` groove and bench-clamp tang for unpowered cold bench pull-off trials.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from time import monotonic
from typing import Any

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

# Resolve qualification/production_tip modules portably (zero host paths)
_THIS_DIR = Path(__file__).resolve().parent
_SEARCH_DIRS = [_THIS_DIR, *(Path(p) / "qualification/production_tip" for p in sys.path if p)]
for _d in _SEARCH_DIRS:
    if _d.is_dir() and str(_d) not in sys.path:
        sys.path.insert(0, str(_d))

import build as prod_build  # noqa: E402
from envelope import OptionCEnvelope  # noqa: E402
import little_relief as lr  # noqa: E402
import slim.links as links  # noqa: E402
import slim.mechanical_digits as md  # noqa: E402
from slim.tipshape import finger_tip_form  # noqa: E402
import verify as prod_verify  # noqa: E402

SCHEMA = "hand20.production_tip.little_a2_bead0p35_mandrel.v0.1"
BEAD_DEPTH_NOMINAL_MM = 0.25
BEAD_EXTRA_ENGAGEMENT_MM = 0.10
BEAD_DEPTH_COMPANION_MM = round(BEAD_DEPTH_NOMINAL_MM + BEAD_EXTRA_ENGAGEMENT_MM, 3)  # 0.350 mm
HARD_GROOVE_DEPTH_MM = 0.350  # verified from little_dip_tip: X=+-6.480 -> +-6.130 mm


def companion_part_names(hand: str = "right") -> dict[str, str]:
    if hand not in ("right", "left"):
        raise ValueError(f"Unsupported hand {hand!r}")
    tag = f"{'R' if hand == 'right' else 'L'}_little_A2"
    return {
        "mandrel_bead0p35": f"prod_c_{tag}_mandrel_bead0p35",
        "cup_void_bead0p35": f"prod_c_{tag}_cast_void_bead0p35",
        "hard_core_surrogate": f"prod_c_{tag}_hard_core_surrogate",
        "companion_plate": f"prod_c_{tag}_companion_plate",
    }


def _core_bead_with_depth(length: float, depth: float) -> cq.Shape:
    """Exact perimeter bead cutter matching `slim.mechanical_digits._core_bead` with parameterized depth."""
    w, p, d, _ = links._tip_sizes(length)
    rows = [
        (y, depth_ - w, w - depth_, depth_ - p, d - depth_, 3.1)
        for y, depth_ in zip(md.BEAD, (0.0, depth, depth, 0.0))
    ]
    core = cq.Solid.makeLoft([links._section(*row) for row in rows], ruled=True)
    return md.box(-9.5, 9.5, md.BEAD[0], md.BEAD[-1], -9.0, 9.0).cut(core)


def build_bead0p35_mandrel_anatomical(prims: dict[str, Any], bead_depth: float = BEAD_DEPTH_COMPANION_MM) -> cq.Solid:
    """Build exact companion mandrel identical to nominal everywhere except `depth = 0.35 mm` in `BEAD`."""
    if not (0.0 < bead_depth <= HARD_GROOVE_DEPTH_MM):
        raise ValueError(
            f"bead_depth={bead_depth} mm out of allowed (0, {HARD_GROOVE_DEPTH_MM}] mm groove-floor budget"
        )
    digit = prims["digit"]
    length = float(prims["length"])
    env: OptionCEnvelope = prims["envelope"]

    y_base = env.mandrel_base_y_mm
    y_ramp0, y_ramp1 = env.mandrel_ramp_y_range_mm
    bhx = prod_build.SPEC["mandrel_base_half_x_mm"]
    bhz = prod_build.SPEC["mandrel_base_half_z_mm"]
    shx = prod_build.SPEC["mandrel_shank_half_x_mm"]
    sz0, sz1 = prod_build.SPEC["mandrel_shank_z_range_mm"]
    d_ch = prod_build.SPEC["mandrel_dorsal_key_chamfer_mm"]

    base_pts = prod_build.cast57_build._shank_profile_2d(bhx, -bhz, bhz, 1.2)
    shank_pts = prod_build.cast57_build._shank_profile_2d(shx, sz0, sz1, d_ch)
    nv_base = md._neck_void(length, grow=0.0)
    nv_slice_bb = nv_base.intersect(md.box(-15.0, 15.0, y_ramp1, y_ramp1 + 0.30, -15.0, 15.0)).BoundingBox()

    x0, x1 = nv_slice_bb.xmin, nv_slice_bb.xmax
    z0, z1 = nv_slice_bb.zmin, nv_slice_bb.zmax
    ramp_top_pts = [
        (x0, z0 + 1.25), (x0 + 1.25, z0), (x1 - 1.25, z0), (x1, z0 + 1.25),
        (x1, z1 - 1.40), (x1 - 1.40, z1), (x0 + 1.40, z1), (x0, z1 - 1.40),
    ]

    base = prod_build.cast57_build._extrude_xz_along_y(base_pts, 0.0, y_base)
    shank = prod_build.cast57_build._extrude_xz_along_y(shank_pts, y_base - 0.1, y_ramp0 + 0.15)
    cavity = md._tip_cavity_loft(digit, length)
    inside_exact = cavity.cut(_core_bead_with_depth(length, bead_depth)).fuse(nv_base)
    inside_trimmed = md.largest(inside_exact.cut(md.box(-15.0, 15.0, -5.0, y_ramp1, -15.0, 15.0)))

    w0 = cq.Workplane("XZ", origin=(0.0, y_ramp0, 0.0)).polyline(shank_pts).close().val()
    w1 = cq.Workplane("XZ", origin=(0.0, y_ramp1 + 0.10, 0.0)).polyline(ramp_top_pts).close().val()
    ramp = cq.Solid.makeLoft([w0, w1], ruled=True)

    mandrel = base.fuse(shank).fuse(ramp).fuse(inside_trimmed).clean()
    mandrel = cq.Workplane(obj=mandrel).faces("<Y").edges().chamfer(prod_build.SPEC["elephant_foot_chamfer_mm"]).val()
    solids = mandrel.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for companion mandrel, got {len(solids)}")
    return solids[0]


def build_hard_little_fit_surrogate_anatomical(length: float) -> cq.Solid:
    """Standalone bare-prototype hard `little_dip_tip` fit surrogate with exact 0.35 mm bead groove + clamp tang."""
    core_tip = finger_tip_form(length)
    # Exact 0.35 mm deep groove at Y = 12.85..13.65 matching exported little_dip_tip (X=+-6.130, Z=-5.350/+4.850)
    w, p, d, _ = links._tip_sizes(length)
    g_depth = HARD_GROOVE_DEPTH_MM
    outer_ring = md.box(-9.0, 9.0, 12.85, 13.65, -9.0, 9.0)
    inner_core = cq.Solid.makeLoft(
        [links._section(y, g_depth - w, w - g_depth, g_depth - p, d - g_depth, 3.1) for y in (12.85, 13.65)],
        ruled=True,
    )
    groove_cut = outer_ring.cut(inner_core)
    grooved_tip = md.largest(core_tip.cut(groove_cut))

    # Simple keyed rectangular bench-clamp tang extending proximally from Y=12.4 down to Y=0.0 (zero obstruction to cup!)
    tang = (
        cq.Workplane("XZ", origin=(0.0, 0.0, 0.0))
        .rect(10.0, 8.0)
        .extrude(12.6)  # Y from 0 to 12.6 (extrude along +Y on XZ plane goes in -Y; check!)
        .val()
    )
    if tang.BoundingBox().ymax < 1.0:
        tang = tang.translate((0.0, 12.6, 0.0))
    # Add 14x14x3.4 mm base foot at Y=0..3.4 for flat bed printing
    foot = cq.Solid.makeBox(14.0, 3.4, 12.0, cq.Vector(-7.0, 0.0, -6.0))
    surrogate = grooved_tip.fuse(tang).fuse(foot).clean()
    surrogate = cq.Workplane(obj=surrogate).faces("<Y").edges().chamfer(0.40).val()
    solids = surrogate.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for hard fit surrogate, got {len(solids)}")
    return solids[0]


def _measure_inner_x_at_y(mesh: trimesh.Trimesh, y: float) -> tuple[float, float]:
    """Measure inner cavity X_neg, X_pos at Z ~ 0 (|Z| < 1.0 mm) on slice Y."""
    lines = trimesh.intersections.mesh_plane(mesh, [0.0, 1.0, 0.0], [0.0, y, 0.0])
    pts = lines.reshape(-1, 3)
    mid = pts[np.abs(pts[:, 2]) < 1.0]
    x_neg = float(mid[mid[:, 0] < 0, 0].max()) if np.any(mid[:, 0] < 0) else float("nan")
    x_pos = float(mid[mid[:, 0] > 0, 0].min()) if np.any(mid[:, 0] > 0) else float("nan")
    return x_neg, x_pos


def _measure_outer_x_at_y(mesh: trimesh.Trimesh, y: float) -> tuple[float, float]:
    """Measure outer mandrel/core X_neg, X_pos at Z ~ 0 (|Z| < 1.0 mm) on slice Y."""
    lines = trimesh.intersections.mesh_plane(mesh, [0.0, 1.0, 0.0], [0.0, y, 0.0])
    pts = lines.reshape(-1, 3)
    mid = pts[np.abs(pts[:, 2]) < 1.0]
    return float(mid[:, 0].min()), float(mid[:, 0].max())


def build_and_verify_companion(out_dir: Path, cast235_dir: Path) -> dict[str, Any]:
    """Build companion +0.10 mm bead mandrel + bare hard surrogate and verify against identical cast235 A2 molds."""
    t0 = monotonic()
    lr.checked_a2(cast235_dir)
    prims = lr.derive_little_a2_prims()
    env: OptionCEnvelope = prims["envelope"]
    names = companion_part_names("right")
    out_dir.mkdir(parents=True, exist_ok=True)

    mandrel_nom_anat = prod_build.build_exact_mandrel_anatomical(prims, clearance=0.0)
    mandrel_p35_anat = build_bead0p35_mandrel_anatomical(prims, bead_depth=BEAD_DEPTH_COMPANION_MM)
    cast_void_nom = md.largest(prims["seated_cav"].cut(mandrel_nom_anat))
    cast_void_p35 = md.largest(prims["seated_cav"].cut(mandrel_p35_anat))
    surrogate_anat = build_hard_little_fit_surrogate_anatomical(float(prims["length"]))

    # Print-bed placement (exact cast224/cast235 orientation: base Y=0 flat on Z_bed=0)
    m_p35_bed = prod_build.cast57_build._place_on_bed(prod_build.cast57_build.to_print_mandrel(mandrel_p35_anat), 0.0, 0.0)
    sur_bed = prod_build.cast57_build._place_on_bed(prod_build.cast57_build.to_print_mandrel(surrogate_anat), 0.0, 0.0)

    gap = prod_build.SPEC["plate_gap_mm"]
    g1 = prod_build.cast57_build._place_on_bed(m_p35_bed, 0.0, 0.0)
    g2 = prod_build.cast57_build._place_on_bed(sur_bed, g1.BoundingBox().xmax + gap, 0.0)
    plate = cq.Compound.makeCompound([g1, g2])

    parts = {
        names["mandrel_bead0p35"]: prod_build.export_part(m_p35_bed, out_dir, names["mandrel_bead0p35"]),
        names["cup_void_bead0p35"]: prod_build.export_part(cast_void_p35, out_dir, names["cup_void_bead0p35"]),
        names["hard_core_surrogate"]: prod_build.export_part(sur_bed, out_dir, names["hard_core_surrogate"]),
        names["companion_plate"]: prod_build.export_part(plate, out_dir, names["companion_plate"]),
    }

    # --- Verification Gates ---
    report: dict[str, Any] = {
        "schema": SCHEMA,
        "research_only": True,
        "no_certification": True,
        "physical_casting_on_hold": True,
        "source": prims["source"],
        "profile_sha256": prims["profile_sha256"],
        "skeleton_sha256": prims["skeleton_sha256"],
        "bead_depth_nominal_mm": BEAD_DEPTH_NOMINAL_MM,
        "bead_depth_companion_mm": BEAD_DEPTH_COMPANION_MM,
        "hard_core_groove_depth_mm": HARD_GROOVE_DEPTH_MM,
        "parts": parts,
        "checks": {},
        "all_passed": True,
    }

    def record(k: str, ok: bool, detail: dict[str, Any]) -> None:
        report["checks"][k] = {"passed": bool(ok), **detail}
        if not ok:
            report["all_passed"] = False

    # 1. STEP/STL readback & overhangs on companion mandrel, surrogate, and plate
    stl_meshes: dict[str, trimesh.Trimesh] = {}
    for pname, n_exp in ((names["mandrel_bead0p35"], 1), (names["hard_core_surrogate"], 1), (names["companion_plate"], 2)):
        sh = cq.importers.importStep(str(out_dir / f"{pname}.step")).val()
        brep_ok = bool(BRepCheck_Analyzer(sh.wrapped).IsValid())
        solids = sh.Solids()
        bb = sh.BoundingBox()
        svol = float(sum(s.Volume() for s in solids))
        mesh = trimesh.load(str(out_dir / f"{pname}.stl"), force="mesh")
        stl_meshes[pname] = mesh
        vdiff = abs(float(mesh.volume) - svol) / max(svol, 1e-9) * 100.0
        oh = prod_verify._check_overhangs(mesh) if pname != names["companion_plate"] else None
        ok = (
            brep_ok and len(solids) == n_exp and bool(mesh.is_watertight)
            and bool(mesh.is_winding_consistent) and vdiff < 0.8 and abs(bb.zmin) < 0.01
        )
        detail = {"brep_valid": brep_ok, "solids": len(solids), "watertight": bool(mesh.is_watertight), "vol_diff_pct": round(vdiff, 3)}
        if oh is not None:
            detail["overhangs"] = oh
        record(f"readback_{pname}", ok, detail)

    # 2. Exact sign & cross-section verification on B-Rep void & mandrel
    m_void_nom = prod_verify._to_trimesh(cast_void_nom, out_dir / "_tmp_vnom.stl")
    m_void_p35 = trimesh.load(str(out_dir / f"{names['cup_void_bead0p35']}.stl"), force="mesh")
    m_mand_nom = prod_verify._to_trimesh(mandrel_nom_anat, out_dir / "_tmp_mnom.stl")
    m_mand_p35 = prod_verify._to_trimesh(mandrel_p35_anat, out_dir / "_tmp_mp35.stl")
    m_sur_anat = prod_verify._to_trimesh(surrogate_anat, out_dir / "_tmp_sur.stl")

    mn_x0, mn_x1 = _measure_outer_x_at_y(m_mand_nom, 13.25)
    mp_x0, mp_x1 = _measure_outer_x_at_y(m_mand_p35, 13.25)
    vn_x0, vn_x1 = _measure_inner_x_at_y(m_void_nom, 13.25)
    vp_x0, vp_x1 = _measure_inner_x_at_y(m_void_p35, 13.25)
    sc_x0, sc_x1 = _measure_outer_x_at_y(m_sur_anat, 13.25)

    # Sign check: companion mandrel is 0.10 mm SMALLER at Y=13.25; cast cup inner bead is 0.10 mm DEEPER inward -> line-to-line with core groove (6.130 mm)!
    mandrel_delta_x = round(mn_x1 - mp_x1, 4)   # expected +0.100 mm (smaller mandrel radius)
    void_bead_delta_x = round(vn_x1 - vp_x1, 4) # expected +0.100 mm (deeper inward bead on cast cup)
    gap_to_hard_groove = round(vp_x1 - sc_x1, 4) # expected ~0.000 mm (line-to-line, zero bottoming interference!)
    record("sign_and_cross_section_bead_Y13p25", (
        abs(mandrel_delta_x - 0.10) <= 0.015 and abs(void_bead_delta_x - 0.10) <= 0.015 and gap_to_hard_groove >= -0.015
    ), {
        "mandrel_nom_x_mm": [round(mn_x0, 3), round(mn_x1, 3)],
        "mandrel_p35_x_mm": [round(mp_x0, 3), round(mp_x1, 3)],
        "mandrel_radial_reduction_mm": mandrel_delta_x,
        "void_nom_inner_bead_x_mm": [round(vn_x0, 3), round(vn_x1, 3)],
        "void_p35_inner_bead_x_mm": [round(vp_x0, 3), round(vp_x1, 3)],
        "void_bead_inward_gain_mm": void_bead_delta_x,
        "hard_core_groove_floor_x_mm": [round(sc_x0, 3), round(sc_x1, 3)],
        "nominal_gap_bead_to_groove_floor_mm": gap_to_hard_groove,
        "void_vol_gain_mm3": round(float(cast_void_p35.Volume() - cast_void_nom.Volume()), 3),
    })

    # 3. 1:1 registration against nominal mandrel outside BEAD band (Y < 12.90 or Y > 13.60)
    pts_m, _ = trimesh.sample.sample_surface(m_mand_p35, 5000, seed=237)
    outside_bead = (pts_m[:, 1] < 12.90) | (pts_m[:, 1] > 13.60)
    d_out_bead = trimesh.proximity.closest_point(m_mand_nom, pts_m[outside_bead])[1]
    record("mandrel_1to1_identical_outside_bead_band", float(d_out_bead.max()) <= 0.025, {
        "max_dev_outside_Y12p9_13p6_mm": round(float(d_out_bead.max()), 4),
        "p99_dev_mm": round(float(np.percentile(d_out_bead, 99)), 4),
    })

    # 4. Outer surface of cast cup 100% unchanged (no change to A2 crescent, dorsal nail, or tip length)
    pts_v, _ = trimesh.sample.sample_surface(m_void_p35, 5000, seed=238)
    outer_cup = (pts_v[:, 1] < 12.90) | (pts_v[:, 1] > 13.60) | (np.hypot(pts_v[:, 0], pts_v[:, 2]) > 7.2)
    d_outer_cup = trimesh.proximity.closest_point(m_void_nom, pts_v[outer_cup])[1]
    record("cup_outer_surface_unchanged", float(d_outer_cup.max()) <= 0.025, {
        "max_outer_dev_mm": round(float(d_outer_cup.max()), 4),
        "tip_y_max_mm": round(float(m_void_p35.bounds[1, 1]), 4),
    })

    # 5. FCL assembled registration against the IDENTICAL cast235 A2 mold halves + negative control
    p_stl = trimesh.load(str(cast235_dir / "prod_c_R_little_A2_mold_pos.stl"), force="mesh")
    n_stl = trimesh.load(str(cast235_dir / "prod_c_R_little_A2_mold_neg.stl"), force="mesh")
    m_anat, p_anat, n_anat = prod_verify.reconstruct_anatomical_meshes(
        stl_meshes[names["mandrel_bead0p35"]], p_stl, n_stl, env
    )
    col_mp, d_mp = prod_verify._fcl(m_anat, p_anat)
    col_mn, d_mn = prod_verify._fcl(m_anat, n_anat)
    record("fcl_registration_with_identical_cast235_A2_molds", (not col_mp and not col_mn and d_mp >= 0.08 and d_mn >= 0.08), {
        "mandrel_p35_vs_mold_pos_col": col_mp, "mandrel_p35_vs_mold_pos_gap_mm": d_mp,
        "mandrel_p35_vs_mold_neg_col": col_mn, "mandrel_p35_vs_mold_neg_gap_mm": d_mn,
    })

    m_shift = m_anat.copy(); m_shift.apply_translation([-0.25, 0.0, 0.0])
    col_shift, _ = prod_verify._fcl(m_shift, n_anat)
    record("neg_control_0p25mm_shift_detected", bool(col_shift), {"shifted_collision": col_shift})

    # 6. Companion plate 2-component separation (>= 7.5 mm)
    comps = stl_meshes[names["companion_plate"]].split(only_watertight=False)
    comp_wt = all(bool(c.is_watertight) for c in comps)
    _, plate_gap = prod_verify._fcl(comps[0], comps[1]) if len(comps) == 2 else (True, 0.0)
    record("companion_plate_2_components_and_gap", (len(comps) == 2 and comp_wt and plate_gap >= 7.5), {
        "component_count": len(comps), "all_watertight": comp_wt, "gap_mm": round(plate_gap, 3),
    })

    for tmp_name in ("_tmp_vnom.stl", "_tmp_mnom.stl", "_tmp_mp35.stl", "_tmp_sur.stl"):
        p_tmp = out_dir / tmp_name
        if p_tmp.exists():
            p_tmp.unlink()

    report["wall_s"] = round(monotonic() - t0, 2)
    (out_dir / "fittool237_verification.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cast235-out", type=Path, required=True)
    args = ap.parse_args()
    rep = build_and_verify_companion(args.out, args.cast235_out)
    print(f"[fittool237] all_passed={rep['all_passed']} in {rep['wall_s']} s")
    for k, v in rep["checks"].items():
        print(f"  {'PASS' if v['passed'] else 'FAIL'} {k}: { {kk: vv for kk, vv in v.items() if kk != 'passed'} }")
    if not rep["all_passed"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
