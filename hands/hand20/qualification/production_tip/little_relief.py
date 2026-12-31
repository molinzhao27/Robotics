"""Additive Option-C net-shaped split-mold tooling for the removable A2 right-hand little cup.

Standalone additive module for `qualification/production_tip/` (`no_certification: true`,
`physical_casting_and_strength_on_hold: true`). Preserves stock cups, other digits, pins,
and the existing `prod_c_little_mandrel` unchanged.

Applies the validated A2 radial-cheek crescent relief (`R = 9.65 mm` centered on DIP axis
`(Y=0, Z=0)`, `X in [-12.0, -3.5]`, `Z in [-10.0, +6.2]`, `1.4 mm` blend fillet on `+X/+Z`
edges) directly to the live Option-C `seated_cav` before splitting into `+X`/`-X` mold halves
under the `cast224` production-tip rules (runner `z = -12.2 mm`, `Ø2.6 mm` palmar gate at
`y = 12.8 mm`, apex riser, dorsal cuticle bleeder, 4x M3 clamp bolts, 4x registration cones,
keyed 6-DOF mandrel socket, support-free PETG `0.40 mm` nozzle orientation).
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
from time import monotonic
from typing import Any

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

# Resolve qualification/production_tip sibling modules portably without hardcoded host paths
_THIS_DIR = Path(__file__).resolve().parent
_BASE_PROD_TIP_DIR: Path | None = None
for _cand in [_THIS_DIR, *(Path(p) / "qualification/production_tip" for p in sys.path if p)]:
    if (_cand / "build.py").is_file() and (_cand / "verify.py").is_file():
        _BASE_PROD_TIP_DIR = _cand
        break
if _BASE_PROD_TIP_DIR is None:
    raise ImportError("Could not locate qualification/production_tip/{build,verify}.py on sys.path")
if str(_BASE_PROD_TIP_DIR) not in sys.path:
    sys.path.insert(0, str(_BASE_PROD_TIP_DIR))

import build as prod_build  # noqa: E402
from qualification.production_tip.envelope import OptionCEnvelope, sha256_file  # noqa: E402
from qualification.production_tip.lineage import checked_working_cup  # noqa: E402
import slim.mechanical_digits as md  # noqa: E402
import verify as prod_verify  # noqa: E402

SCHEMA = "hand20.production_tip.little_a2_relief.v0.1"
SUBJECT_HAND = "right"
SUBJECT_DIGIT = "little"
VARIANT_TAG = "R_little_A2"

# Exact validated A2 crescent relief recipe in little_dip local frame
A2_RELIEF_SPEC: dict[str, Any] = {
    "variant_id": VARIANT_TAG,
    "subject_hand": SUBJECT_HAND,
    "subject_digit": SUBJECT_DIGIT,
    "base_mouth_can_r_mm": float(md.MOUTH_CAN_R),
    "crescent_relief_mm": 1.10,
    "relief_radius_mm": round(float(md.MOUTH_CAN_R) + 1.10, 3),  # 9.65 mm
    "x_bounds_mm": [-12.0, -3.5],
    "z_bounds_mm": [-10.0, 6.2],
    "blend_fillet_mm": 1.4,
    "bead_stations_y_mm": list(md.BEAD),
    "runner_z_mm": -12.2,
    "gate_y_mm": 12.8,
    "gate_diameter_mm": 2.6,
    "casting_tolerance_mm": 0.20,
    "status": "unvalidated_unpowered_cold_bench_tooling_only",
}


def a2_part_names(hand: str = SUBJECT_HAND) -> dict[str, str]:
    """Explicit left/right part labels so right-hand A2 tooling cannot be mixed with stock or left-hand."""
    if hand not in ("right", "left"):
        raise ValueError(f"Unsupported hand {hand!r}; expected 'right' or 'left'")
    tag = f"{'R' if hand == 'right' else 'L'}_little_A2"
    return {
        "mandrel": f"prod_c_{tag}_mandrel",
        "mold_pos": f"prod_c_{tag}_mold_pos",
        "mold_neg": f"prod_c_{tag}_mold_neg",
        "plate": f"prod_c_{tag}_tooling_plate",
        "cup_void_ref": f"prod_c_{tag}_cast_void_ref",
    }


def make_a2_crescent_cutter() -> cq.Shape:
    """Build exact non-coincident filleted B-Rep crescent cutter in `little_dip` local coordinates."""
    r_rel = float(A2_RELIEF_SPEC["relief_radius_mm"])
    x0, x1 = A2_RELIEF_SPEC["x_bounds_mm"]
    z0, z1 = A2_RELIEF_SPEC["z_bounds_mm"]
    fillet_r = float(A2_RELIEF_SPEC["blend_fillet_mm"])

    cyl = cq.Workplane("YZ", origin=(x0, 0.0, 0.0)).circle(r_rel).extrude(x1 - x0)
    clip = cq.Workplane("XY", origin=(0.5 * (x0 + x1), 0.0, 0.5 * (z0 + z1))).box(
        x1 - x0, 2.0 * r_rel + 2.0, z1 - z0
    )
    return cyl.intersect(clip).edges(">X or >Z").fillet(fillet_r).val()


def derive_little_a2_prims() -> dict[str, Any]:
    """Derive live Option-C little primitives with A2 relief applied ONLY to outer `seated_cav`."""
    prims = prod_build.derive_digit_option_c("little")
    cutter = make_a2_crescent_cutter()
    seated_cav_stock = prims["seated_cav"]
    seated_cav_a2 = md.largest(seated_cav_stock.cut(cutter))
    cup_a2_nominal = md.largest(prims["cup_actual"].cut(cutter))

    out = dict(prims)
    out["seated_cav_stock"] = seated_cav_stock
    out["cup_stock_actual"] = prims["cup_actual"]
    out["seated_cav"] = seated_cav_a2
    out["mouth"] = prims["mouth"].fuse(cutter)
    out["cup_a2_nominal"] = cup_a2_nominal
    out["a2_cutter"] = cutter
    return out


def build_little_a2_tooling(out_dir: Path) -> tuple[dict[str, Any], dict[str, Any]]:
    """Build exact net-shaped 2-half mold + reused mandrel + 3-part print plate for R_little_A2."""
    prims = derive_little_a2_prims()
    names = a2_part_names(SUBJECT_HAND)
    out_dir.mkdir(parents=True, exist_ok=True)

    # Mandrel is 100% identical to stock prod_c_little_mandrel (reusable unchanged!)
    mandrel_anat = prod_build.build_exact_mandrel_anatomical(prims, clearance=0.0)
    pos_anat, neg_anat = prod_build.build_exact_mold_halves_anatomical(prims)
    cast_void_a2 = md.largest(prims["seated_cav"].cut(mandrel_anat))

    m_p = prod_build.cast57_build._place_on_bed(prod_build.cast57_build.to_print_mandrel(mandrel_anat), 0.0, 0.0)
    p_p = prod_build.cast57_build._place_on_bed(prod_build.cast57_build.to_print_mold_pos(pos_anat), 0.0, 0.0)
    n_p = prod_build.cast57_build._place_on_bed(prod_build.cast57_build.to_print_mold_neg(neg_anat), 0.0, 0.0)

    gap = prod_build.SPEC["plate_gap_mm"]
    g_m = prod_build.cast57_build._place_on_bed(m_p, 0.0, 0.0)
    g_p = prod_build.cast57_build._place_on_bed(p_p, g_m.BoundingBox().xmax + gap, 0.0)
    g_n = prod_build.cast57_build._place_on_bed(n_p, g_p.BoundingBox().xmax + gap, 0.0)
    y_mid = 0.5 * max(g_p.BoundingBox().ymax, g_n.BoundingBox().ymax)
    g_m = g_m.translate((0.0, y_mid - 0.5 * g_m.BoundingBox().ymax, 0.0))
    plate = cq.Compound.makeCompound([g_m, g_p, g_n])

    parts = {
        names["mandrel"]: prod_build.export_part(m_p, out_dir, names["mandrel"]),
        names["mold_pos"]: prod_build.export_part(p_p, out_dir, names["mold_pos"]),
        names["mold_neg"]: prod_build.export_part(n_p, out_dir, names["mold_neg"]),
        names["plate"]: prod_build.export_part(plate, out_dir, names["plate"]),
        names["cup_void_ref"]: prod_build.export_part(cast_void_a2, out_dir, names["cup_void_ref"]),
    }

    summary = {
        "schema": SCHEMA,
        "research_only": True,
        "no_certification": True,
        "physical_casting_on_hold": True,
        "subject_hand": SUBJECT_HAND,
        "digit": SUBJECT_DIGIT,
        "variant": VARIANT_TAG,
        "a2_relief_spec": A2_RELIEF_SPEC,
        "part_names": names,
        "source": prims["source"],
        "profile_sha256": prims["profile_sha256"],
        "skeleton_sha256": prims["skeleton_sha256"],
        "envelope": asdict(prims["envelope"]),
        "spec": prod_build.SPEC,
        "parts": parts,
    }
    (out_dir / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary, prims


def _sym_surface_diff(m_a: trimesh.Trimesh, m_b: trimesh.Trimesh, n_samples: int = 5000) -> dict[str, float]:
    pts_a, _ = trimesh.sample.sample_surface(m_a, n_samples, seed=235)
    pts_b, _ = trimesh.sample.sample_surface(m_b, n_samples, seed=236)
    d_ab = trimesh.proximity.closest_point(m_b, pts_a)[1]
    d_ba = trimesh.proximity.closest_point(m_a, pts_b)[1]
    return {
        "sym_p50_mm": round(max(float(np.median(d_ab)), float(np.median(d_ba))), 4),
        "sym_p99_mm": round(max(float(np.percentile(d_ab, 99)), float(np.percentile(d_ba, 99))), 4),
        "sym_max_mm": round(max(float(np.max(d_ab)), float(np.max(d_ba))), 4),
    }


def verify_little_a2_tooling(
    out_dir: Path,
    prims: dict[str, Any],
    ref_a2_step: Path | None = None,
    working_manifest: Path | None = None,
) -> dict[str, Any]:
    """Full independent verification of R_little_A2 tooling: equality, mating, withdrawal, thin walls, controls."""
    env: OptionCEnvelope = prims["envelope"]
    names = a2_part_names(SUBJECT_HAND)

    prod_build.checked_build(out_dir, SUBJECT_DIGIT, names, variant=VARIANT_TAG)
    report: dict[str, Any] = {
        "schema": f"{SCHEMA}.verify",
        "build_summary_sha256": sha256_file(out_dir / "build_summary.json"),
        "part_names": names,
        "digit": SUBJECT_DIGIT,
        "working_little_is_a2": False,
        "research_only": True,
        "no_certification": True,
        "physical_casting_on_hold": True,
        "variant": VARIANT_TAG,
        "source": prims["source"],
        "profile_sha256": prims["profile_sha256"],
        "skeleton_sha256": prims["skeleton_sha256"],
        "checks": {},
        "parts": {},
        "all_passed": True,
    }

    def record(name: str, passed: bool, detail: dict[str, Any]) -> None:
        report["checks"][name] = {"passed": bool(passed), **detail}
        if not passed:
            report["all_passed"] = False

    # 1. Void-to-void PETG wall clearance (>= 1.25 mm) + runner z = -12.2 mm
    record("void_to_void_wall_and_runner", bool(env.wall_audit_passed and abs(env.pour_channel_z_mm - (-12.2)) < 1e-6), {
        "runner_z_mm": env.pour_channel_z_mm,
        "gate_y_mm": env.pour_gate_y_mm,
        "worst_void_pair": env.worst_void_pair,
        "worst_void_wall_mm": env.worst_void_wall_mm,
        "limit_mm": prod_build.SPEC["min_void_wall_mm"],
    })

    # 2. Independent STEP & STL readback + overhangs on all 4 printable files
    expected = {names["mandrel"]: 1, names["mold_pos"]: 1, names["mold_neg"]: 1, names["plate"]: 3}
    stl_meshes: dict[str, trimesh.Trimesh] = {}
    for pname, n_exp in expected.items():
        sh = cq.importers.importStep(str(out_dir / f"{pname}.step")).val()
        brep_ok = bool(BRepCheck_Analyzer(sh.wrapped).IsValid())
        solids = sh.Solids()
        bb = sh.BoundingBox()
        svol = float(sum(s.Volume() for s in solids))
        mesh = trimesh.load(str(out_dir / f"{pname}.stl"), force="mesh")
        stl_meshes[pname] = mesh
        vdiff = abs(float(mesh.volume) - svol) / max(svol, 1e-9) * 100.0
        oh = prod_verify._check_overhangs(mesh) if pname != names["plate"] else None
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
        report["parts"][pname] = info
        ok = (
            brep_ok and len(solids) == n_exp and bool(mesh.is_watertight)
            and bool(mesh.is_winding_consistent) and vdiff < 0.8
            and abs(bb.zmin) < 0.01 and abs(float(mesh.bounds[0, 2])) < 0.01
        )
        record(f"readback_{pname}", ok, {
            "brep_valid": brep_ok, "solids": len(solids), "watertight": bool(mesh.is_watertight),
            "vol_diff_pct": round(vdiff, 3),
        })

    # 3. Proof of equality: molded A2 cast void vs live A2 cup AND vs external padresolve233 reference STEP
    void_step = cq.importers.importStep(str(out_dir / f"{names['cup_void_ref']}.step")).val()
    m_void = trimesh.load(str(out_dir / f"{names['cup_void_ref']}.stl"), force="mesh")
    void_genus = int((2 - m_void.euler_number) // 2) if m_void.is_watertight else -1
    void_vol = float(void_step.Volume())

    m_live_a2 = prod_verify._to_trimesh(prims["cup_a2_nominal"], out_dir / "_tmp_live_a2.stl")
    live_vol = float(prims["cup_a2_nominal"].Volume())
    live_diff = _sym_surface_diff(m_void, m_live_a2)
    live_vdiff_pct = abs(void_vol - live_vol) / max(live_vol, 1e-9) * 100.0
    record("a2_cast_void_vs_live_a2_parity", (
        void_genus == 0 and bool(m_void.is_watertight)
        and live_vdiff_pct <= 1.0 and live_diff["sym_p99_mm"] <= 0.025 and live_diff["sym_max_mm"] <= 0.045
    ), {
        "genus": void_genus, "cast_void_vol_mm3": round(void_vol, 2),
        "live_a2_vol_mm3": round(live_vol, 2), "vol_diff_pct": round(live_vdiff_pct, 3), **live_diff,
    })

    if ref_a2_step is not None and ref_a2_step.is_file():
        ref_sh = cq.importers.importStep(str(ref_a2_step)).val()
        m_ref = prod_verify._to_trimesh(ref_sh, out_dir / "_tmp_ref_a2.stl")
        ref_vol = float(ref_sh.Volume())
        ref_diff = _sym_surface_diff(m_void, m_ref)
        ref_vdiff_pct = abs(void_vol - ref_vol) / max(ref_vol, 1e-9) * 100.0
        record("proof_of_equality_vs_padresolve233_a2_step", (
            ref_vdiff_pct <= 1.0 and ref_diff["sym_p99_mm"] <= 0.025 and ref_diff["sym_max_mm"] <= 0.045
        ), {
            "cast_void_vol_mm3": round(void_vol, 2), "ref_a2_vol_mm3": round(ref_vol, 2),
            "vol_diff_pct": round(ref_vdiff_pct, 3), **ref_diff,
        })

    if working_manifest is not None:
        row = checked_working_cup(working_manifest)
        w_vol = float(row["volume_mm3"])
        stock_live_vol = float(prims["cup_stock_actual"].Volume())
        w_vdiff_pct = abs(w_vol - stock_live_vol) / max(stock_live_vol, 1e-9) * 100.0
        record("working_unrelieved_little_cup_parity", w_vdiff_pct <= 1.0, {
            "stl_sha256": row["stl_sha256"],
            "working_little_is_a2": False,
            "working_little_cup_vol_mm3": round(w_vol, 2),
            "live_stock_little_cup_vol_mm3": round(stock_live_vol, 2),
            "vol_diff_pct": round(w_vdiff_pct, 3),
        })

    # 4. Negative Control 1: Stock cup is UNALTERED and genuinely distinct from A2 cast void
    m_stock = prod_verify._to_trimesh(prims["cup_stock_actual"], out_dir / "_tmp_stock.stl")
    stock_vol = float(prims["cup_stock_actual"].Volume())
    stock_diff = _sym_surface_diff(m_void, m_stock)
    vol_removed = stock_vol - void_vol
    record("neg_control_distinct_from_unaltered_stock", (
        15.0 <= vol_removed <= 28.0 and stock_diff["sym_max_mm"] >= 0.90
    ), {
        "stock_vol_mm3": round(stock_vol, 2), "a2_void_vol_mm3": round(void_vol, 2),
        "vol_removed_mm3": round(vol_removed, 2), "sym_max_vs_stock_mm": stock_diff["sym_max_mm"],
    })

    # 5. Mandrel reusability proof: A2 mandrel == stock prod_c_little_mandrel (0.00 mm3 diff)
    stock_prims = prod_build.derive_digit_option_c("little")
    stock_mandrel = prod_build.build_exact_mandrel_anatomical(stock_prims, clearance=0.0)
    a2_mandrel_vol = report["parts"][names["mandrel"]]["step_volume_mm3"]
    stock_mandrel_vol = round(float(stock_mandrel.Volume()), 2)
    record("existing_mandrel_reusable_unchanged", abs(a2_mandrel_vol - stock_mandrel_vol) < 0.05, {
        "a2_mandrel_vol_mm3": a2_mandrel_vol, "stock_mandrel_vol_mm3": stock_mandrel_vol,
    })

    # 6. FCL registration + Negative Control 2 (intentional 0.25 mm mandrel shift must collide!)
    m_anat, p_anat, n_anat = prod_verify.reconstruct_anatomical_meshes(
        stl_meshes[names["mandrel"]], stl_meshes[names["mold_pos"]], stl_meshes[names["mold_neg"]], env
    )
    col_mp, d_mp = prod_verify._fcl(m_anat, p_anat)
    col_mn, d_mn = prod_verify._fcl(m_anat, n_anat)
    p_sep = p_anat.copy(); p_sep.apply_translation([0.01, 0.0, 0.0])
    n_sep = n_anat.copy(); n_sep.apply_translation([-0.01, 0.0, 0.0])
    col_pn, _ = prod_verify._fcl(p_sep, n_sep)
    record("fcl_assembled_registration", (not col_mp and not col_mn and not col_pn and d_mp >= 0.08 and d_mn >= 0.08), {
        "mandrel_vs_mold_pos_col": col_mp, "mandrel_vs_mold_pos_gap_mm": d_mp,
        "mandrel_vs_mold_neg_col": col_mn, "mandrel_vs_mold_neg_gap_mm": d_mn,
        "mold_halves_at_0p02mm_col": col_pn,
    })

    m_shift = m_anat.copy(); m_shift.apply_translation([-0.25, 0.0, 0.0])
    col_shift_neg, _ = prod_verify._fcl(m_shift, n_anat)
    record("neg_control_mandrel_0p25mm_shift_detected", bool(col_shift_neg), {
        "shifted_mandrel_vs_mold_neg_collision": col_shift_neg,
    })

    # 7. Withdrawal / zero-undercut check specifically on the NEW A2 crescent relief boss in mold_neg (-X pull)
    # Faces on the R=9.65 mm A2 crescent surface (X in [-9.2, -3.5], sqrt(y^2+z^2) in [9.45, 9.85], Z in [-5.5, 6.2])
    # must have outward normal n_x >= -0.05 so pulling mold_neg along -X has zero undercut.
    nc = n_anat.triangles_center
    nn = n_anat.face_normals
    r_yz = np.hypot(nc[:, 1], nc[:, 2])
    a2_boss = (nc[:, 0] > -9.2) & (nc[:, 0] < -3.5) & (r_yz >= 9.45) & (r_yz <= 9.85) & (nc[:, 2] >= -5.5) & (nc[:, 2] <= 6.2)
    min_nx_a2 = float(nn[a2_boss, 0].min()) if np.any(a2_boss) else 0.0
    record("mold_neg_a2_boss_clean_withdrawal_no_undercut", bool(np.any(a2_boss) and min_nx_a2 >= -0.05), {
        "a2_boss_face_count": int(np.sum(a2_boss)),
        "min_outward_nx_in_pull_dir": round(min_nx_a2, 4),
    })

    def _check_mold_thin_walls_portable(
        mesh: trimesh.Trimesh,
        min_wall_mm: float = 0.36,
        min_area_mm2: float = 0.06,
        z_step_mm: float = 0.24,
    ) -> dict[str, Any]:
        """Portable 0.40 mm nozzle morphological thin-wall scan using pure shapely.ops.polygonize."""
        from shapely.geometry import LineString
        from shapely.ops import polygonize, unary_union

        half = 0.5 * min_wall_mm
        z_top = min(float(mesh.bounds[1, 2]) - 0.04, 15.96)
        hits: list[dict[str, Any]] = []
        for zb in np.arange(0.32, z_top, z_step_mm):
            lines = trimesh.intersections.mesh_plane(
                mesh, plane_normal=[0.0, 0.0, 1.0], plane_origin=[0.0, 0.0, float(zb)]
            )
            if lines is None or len(lines) == 0:
                continue
            segs = [LineString([(float(s[0, 0]), float(s[0, 1])), (float(s[1, 0]), float(s[1, 1]))]) for s in lines]
            raw_polys = [p for p in polygonize(segs) if p.area > 0.01]
            if not raw_polys:
                continue
            raw_polys.sort(key=lambda p: p.area, reverse=True)
            solid = raw_polys[0]
            for p in raw_polys[1:]:
                pt = p.representative_point()
                if solid.contains(pt):
                    solid = solid.difference(p)
                else:
                    solid = solid.union(p)
            u = unary_union([solid])
            thin = u.difference(u.buffer(-half).buffer(half + 0.02))
            if thin.is_empty:
                continue
            geoms = list(thin.geoms) if hasattr(thin, "geoms") else [thin]
            for g in geoms:
                if g.area >= min_area_mm2:
                    hits.append({
                        "z_bed_mm": round(float(zb), 2),
                        "area_mm2": round(float(g.area), 3),
                        "x_bed_mm": [round(float(g.bounds[0]), 2), round(float(g.bounds[2]), 2)],
                        "y_bed_mm": [round(float(g.bounds[1]), 2), round(float(g.bounds[3]), 2)],
                    })
        return {
            "min_wall_mm": min_wall_mm,
            "hit_count": len(hits),
            "max_area_mm2": round(max((h["area_mm2"] for h in hits), default=0.0), 3),
            "hits": hits[:10],
        }

    # 8. FDM 0.40 mm nozzle morphological thin-wall scan on BOTH mold halves (zero knife-edge slivers!)
    tw_pos = _check_mold_thin_walls_portable(stl_meshes[names["mold_pos"]])
    tw_neg = _check_mold_thin_walls_portable(stl_meshes[names["mold_neg"]])
    record("fdm_0p40mm_nozzle_thin_wall_scan", (tw_pos["hit_count"] == 0 and tw_neg["hit_count"] == 0), {
        "mold_pos_hits": tw_pos["hit_count"], "mold_pos_max_area_mm2": tw_pos["max_area_mm2"],
        "mold_neg_hits": tw_neg["hit_count"], "mold_neg_max_area_mm2": tw_neg["max_area_mm2"],
    })

    # 9. Support-free PETG overhang gates + 3-part print plate separation (>= 7.5 mm)
    oh_m = report["parts"][names["mandrel"]]["overhangs"]
    oh_p = report["parts"][names["mold_pos"]]["overhangs"]
    oh_n = report["parts"][names["mold_neg"]]["overhangs"]
    oh_ok = (
        oh_m["non_bead_gt_45_area_mm2"] <= 2.0 and oh_m["bead_band_gt_45_area_mm2"] <= 15.0
        and oh_p["overhang_gt_45_area_mm2"] <= 10.0 and oh_n["overhang_gt_45_area_mm2"] <= 10.0
    )
    record("support_free_petg_overhangs", oh_ok, {
        "mandrel_non_bead_mm2": oh_m["non_bead_gt_45_area_mm2"],
        "mandrel_bead_mm2": oh_m["bead_band_gt_45_area_mm2"],
        "mold_pos_mm2": oh_p["overhang_gt_45_area_mm2"],
        "mold_neg_mm2": oh_n["overhang_gt_45_area_mm2"],
    })

    comps = stl_meshes[names["plate"]].split(only_watertight=False)
    comp_wt = all(bool(c.is_watertight) for c in comps)
    min_gap = float("inf")
    for i in range(len(comps)):
        for j in range(i + 1, len(comps)):
            _, d = prod_verify._fcl(comps[i], comps[j])
            min_gap = min(min_gap, d)
    record("print_plate_3_components_and_gaps", (len(comps) == 3 and comp_wt and min_gap >= 7.5), {
        "component_count": len(comps), "all_watertight": comp_wt, "min_component_gap_mm": round(min_gap, 3),
    })

    (out_dir / "verification_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def checked_a2(out_dir: Path) -> dict:
    """The companion may reuse only a verified, held right-little A2 build."""
    names = a2_part_names()
    summary = prod_build.checked_build(out_dir, SUBJECT_DIGIT, names, variant=VARIANT_TAG)
    report = prod_build.checked_report(out_dir, summary, {
        "void_to_void_wall_and_runner", "a2_cast_void_vs_live_a2_parity",
        "neg_control_distinct_from_unaltered_stock", "existing_mandrel_reusable_unchanged",
        "fcl_assembled_registration", "neg_control_mandrel_0p25mm_shift_detected",
        "mold_neg_a2_boss_clean_withdrawal_no_undercut", "fdm_0p40mm_nozzle_thin_wall_scan",
        "support_free_petg_overhangs", "print_plate_3_components_and_gaps",
        *(f"readback_{name}" for role, name in names.items() if role != "cup_void_ref"),
    })
    if (summary.get("subject_hand") != SUBJECT_HAND or summary.get("a2_relief_spec") != A2_RELIEF_SPEC
            or report.get("working_little_is_a2") is not False
            or any(data.get(key) is not True for data in (summary, report)
                   for key in ("research_only", "no_certification", "physical_casting_on_hold"))):
        raise ValueError("Invalid A2 variant or missing bench holds")
    return report


def write_placement_guide_svg(out_dir: Path, summary: dict[str, Any]) -> Path:
    """Write a crisp standalone SVG callout diagram of the 3-part print plate & A2 crescent relief."""
    svg = """<svg xmlns="http://www.w3.org/2000/svg" width="820" height="360" viewBox="0 0 820 360">
  <rect width="820" height="360" fill="#fafafa" stroke="#d0d7de"/>
  <text x="20" y="28" font-family="sans-serif" font-size="16" font-weight="bold" fill="#1f2328">HAND20 Option-C Right Little Cup A2 Relief Tooling (prod_c_R_little_A2)</text>
  <text x="20" y="48" font-family="sans-serif" font-size="12" fill="#57606a">Print-bed XY layout (PETG, 0.40 mm nozzle, 0.12-0.16 mm layer, 0 supports, 8.0 mm plate gaps) — Cold bench trial only</text>

  <!-- Mandrel -->
  <rect x="40" y="110" width="90" height="150" rx="10" fill="#ddf4ff" stroke="#0969da" stroke-width="2"/>
  <text x="85" y="175" text-anchor="middle" font-family="sans-serif" font-size="12" font-weight="bold" fill="#0550ae">Mandrel</text>
  <text x="85" y="193" text-anchor="middle" font-family="sans-serif" font-size="10" fill="#0550ae">R_little_A2</text>
  <text x="85" y="210" text-anchor="middle" font-family="sans-serif" font-size="9" fill="#57606a">(identical to stock)</text>
  <text x="85" y="280" text-anchor="middle" font-family="sans-serif" font-size="10" fill="#1f2328">Base Y=0 on bed</text>
  <text x="85" y="294" text-anchor="middle" font-family="sans-serif" font-size="9" fill="#57606a">0.25 mm bead @ Z=13.0-13.6</text>

  <!-- Mold +X -->
  <rect x="190" y="80" width="220" height="210" rx="6" fill="#dafbe1" stroke="#1a7f37" stroke-width="2"/>
  <rect x="255" y="135" width="90" height="110" rx="18" fill="#ffffff" stroke="#1a7f37" stroke-dasharray="4,2"/>
  <text x="300" y="102" text-anchor="middle" font-family="sans-serif" font-size="12" font-weight="bold" fill="#116329">Mold Half +X (mold_pos)</text>
  <text x="300" y="185" text-anchor="middle" font-family="sans-serif" font-size="10" fill="#116329">+X Cavity (unchanged)</text>
  <text x="300" y="200" text-anchor="middle" font-family="sans-serif" font-size="9" fill="#57606a">4x reg cones + 4x M3 holes</text>
  <line x1="210" y1="265" x2="390" y2="265" stroke="#cf222e" stroke-width="3"/>
  <text x="300" y="282" text-anchor="middle" font-family="sans-serif" font-size="9" fill="#cf222e">Palmar runner Z=-12.2 mm | Gate O2.6 @ Y=12.8</text>
  <text x="300" y="310" text-anchor="middle" font-family="sans-serif" font-size="10" fill="#1f2328">Outer +X face flat on bed (Z_bed=0)</text>

  <!-- Mold -X (A2 Relief Boss) -->
  <rect x="470" y="80" width="220" height="210" rx="6" fill="#fff8c5" stroke="#9a6700" stroke-width="2"/>
  <rect x="535" y="135" width="90" height="110" rx="18" fill="#ffffff" stroke="#9a6700" stroke-dasharray="4,2"/>
  <path d="M 535 195 Q 555 215 535 235 Z" fill="#fd8c73" stroke="#cf222e" stroke-width="1.5"/>
  <text x="580" y="102" text-anchor="middle" font-family="sans-serif" font-size="12" font-weight="bold" fill="#7d4e00">Mold Half -X (mold_neg)</text>
  <text x="580" y="175" text-anchor="middle" font-family="sans-serif" font-size="10" fill="#7d4e00">-X Cavity + A2 Boss</text>
  <text x="580" y="190" text-anchor="middle" font-family="sans-serif" font-size="9" fill="#cf222e" font-weight="bold">+1.10 mm crescent (R9.65)</text>
  <text x="580" y="205" text-anchor="middle" font-family="sans-serif" font-size="9" fill="#57606a">X=[-12,-3.5], Z=[-10,+6.2]</text>
  <text x="580" y="220" text-anchor="middle" font-family="sans-serif" font-size="9" fill="#57606a">1.4 mm blend, 0 undercut</text>
  <text x="580" y="310" text-anchor="middle" font-family="sans-serif" font-size="10" fill="#1f2328">Outer -X face flat on bed (Z_bed=0)</text>

  <!-- Callouts -->
  <text x="20" y="340" font-family="sans-serif" font-size="10" fill="#57606a">Note: Trim gate stub (Y=12.8 palmar) and dorsal cuticle vent flash cleanly; keep 0.25 mm bead groove &amp; dorsal lip (Z=+5.85) flash-free (+/-0.20 mm tol).</text>
</svg>
"""
    svg_p = out_dir / "R_little_A2_placement_guide.svg"
    svg_p.write_text(svg, encoding="utf-8")
    return svg_p


def main() -> None:
    t0 = monotonic()
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--ref-a2-step", type=Path, default=None)
    ap.add_argument("--working-manifest", type=Path, default=None)
    args = ap.parse_args()

    if args.working_manifest is not None:
        checked_working_cup(args.working_manifest)
    summary, prims = build_little_a2_tooling(args.out)
    report = verify_little_a2_tooling(
        args.out, prims, ref_a2_step=args.ref_a2_step, working_manifest=args.working_manifest
    )
    if report["all_passed"]:
        write_placement_guide_svg(args.out, summary)
    print(f"[R_little_A2] all_passed={report['all_passed']} in {monotonic() - t0:.2f} s")
    for k, v in report["checks"].items():
        print(f"  {'PASS' if v['passed'] else 'FAIL'} {k}: { {kk: vv for kk, vv in v.items() if kk != 'passed'} }")
    if not report["all_passed"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
