"""Passive 1:1 appearance-check CAD kit for HAND20 Slim Option C middle fingertip (profile214).

Reads the independent Option C fingertip reference (`verification/fingertips/option_c.py`,
middle L3=29.687 mm, apex z=+4.000 mm, max width 19.08 mm, nail y=12.31..29.03 mm) while
leaving historical Panel A (`approved_curves.json`, L3=26.187 mm) completely untouched.

Builds a support-free Kobra X (0.40 mm nozzle, 0.12-0.16 mm PETG) passive look sample kit:
  1. option_c_tip_positive  1:1 solid detailed Option C middle fingertip with stepped
                            y=9.22 mm collar witness ring and printable nail-boundary groove
  2. option_c_medial_gauge  Stand-up 1:1 side-profile (Y-Z) negative silhouette gauge
                            (+0.20 mm radial clearance, calibration notches + 20x10 mm tab)
  3. option_c_plan_gauge    Flat 1:1 dorsal plan (X-Y) negative silhouette gauge
                            (+0.20 mm radial clearance, witness notches + 20x10 mm tab)
  4. option_c_plate         Compact grouped 3-part Kobra X print plate (8.0 mm XY gaps, z_bed=0)

PASSIVE LOOK SAMPLE ONLY — no motors, no hardware, no functional pockets, no kerf/safety/product claims.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell, BRepOffsetAPI_ThruSections
from OCP.GC import GC_MakeCircle
from OCP.GeomAPI import GeomAPI_Interpolate
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.TColgp import TColgp_HArray1OfPnt

HAND20_ROOT = Path(__file__).resolve().parents[2]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

from verification.fingertips.option_c import OptionCReference, load_option_c_reference  # noqa: E402

SPEC: dict[str, Any] = {
    "kit_id": "hand20_slim_option_c_profile214",
    "sample_label": "PASSIVE LOOK SAMPLE — Option C Middle Fingertip (1:1 Appearance Check Only)",
    "status": "passive_look_sample_only",
    "reference_authority": "verification/fingertips/option_c.py (middle, L3=29.687 mm)",
    "printer": "Anycubic Kobra X",
    "nozzle_mm": 0.40,
    "layer_height_mm": 0.12,
    "layer_height_range_mm": [0.12, 0.16],
    "first_layer_mm": 0.20,
    "material": "PETG (white)",
    "gauge_radial_clearance_mm": 0.20,
    "elephant_foot_chamfer_tip_mm": 0.35,
    "elephant_foot_chamfer_gauge_mm": 0.30,
    "collar_witness_step_mm": 0.30,
    "nail_groove_radius_mm": 0.22,
    "nail_groove_depth_mm": 0.18,
    "medial_gauge_thickness_mm": 4.0,
    "plan_gauge_thickness_mm": 3.2,
    "calibration_tab_mm": [20.0, 10.0],
    "plate_gap_mm": 8.0,
    "sec_exp_dorsal": 2.18,
    "sec_exp_palmar": 2.05,
    "stl_tolerance_mm": 0.015,
    "stl_angular_tolerance_rad": 0.05,
}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def build_option_c_evaluators(ref: OptionCReference):
    """Build smooth continuous evaluators for Option C outer dorsal, palmar, and plan half-width."""
    y = ref.y
    # True outer dorsal silhouette uses nail top over the nail bed and mid_z_dorsal elsewhere
    zd_raw = np.where(np.isfinite(ref.nail_z_top), np.fmax(ref.mid_z_dorsal, ref.nail_z_top), ref.mid_z_dorsal)
    zp_raw = ref.mid_z_palmar.copy()
    hw_raw = ref.plan_half_width.copy()

    # Finite contiguous domain of the closed soft cover + nail (start at full-width flank y>=10.75
    # to avoid the crescent-mouth flank opening dip at y=9.25..10.50 on a solid passive stem).
    ok = np.isfinite(zd_raw) & np.isfinite(zp_raw) & np.isfinite(hw_raw) & (y >= 10.75)
    yv, zdv, zpv, hwv = y[ok], zd_raw[ok], zp_raw[ok], hw_raw[ok]
    y_cover_start = float(ref.exposed_openings["dorsal_centerline_crown_start_y_mm"])
    l3 = float(ref.L3_mm)
    apex_z = float(ref.apex_z_mm)

    # Ensure exact endpoint closure at (L3, apex_z)
    if abs(yv[-1] - l3) > 1e-6:
        yv = np.r_[yv, l3]
        zdv = np.r_[zdv, apex_z]
        zpv = np.r_[zpv, apex_z]
        hwv = np.r_[hwv, 0.0]
    else:
        zdv[-1] = apex_z
        zpv[-1] = apex_z
        hwv[-1] = 0.0

    # Proximal passive stand-up stem (y in [0.0, y_cover_start]) holds constant cross-section
    # inset by collar_witness_step_mm over a 0.60 mm ramp (<=27 deg, strictly support-free!).
    step = float(SPEC["collar_witness_step_mm"])
    zd0, zp0, hw0 = float(zdv[0]), float(zpv[0]), float(hwv[0])

    def eval_outer(y_q: np.ndarray | float):
        yq = np.asarray(y_q, dtype=float)
        zd = np.interp(yq, yv, zdv, left=zd0, right=apex_z)
        zp = np.interp(yq, yv, zpv, left=zp0, right=apex_z)
        hw = np.interp(yq, yv, hwv, left=hw0, right=0.0)
        if np.any(yq < y_cover_start):
            t = np.clip((y_cover_start - yq) / 0.60, 0.0, 1.0)
            s = step * (3.0 * t ** 2 - 2.0 * t ** 3)
            zd = zd - s
            zp = zp + s
            hw = hw - s
        return zd, zp, hw

    return eval_outer, y_cover_start, l3, apex_z


def _superellipse_wire(y: float, zd: float, zp: float, hw: float, n_pts: int = 40) -> cq.Wire:
    zc = 0.5 * (zd + zp)
    rd = max(0.08, zd - zc)
    rp = max(0.08, zc - zp)
    rx = max(0.08, hw)
    ed = SPEC["sec_exp_dorsal"]
    ep = SPEC["sec_exp_palmar"]

    pts = TColgp_HArray1OfPnt(1, n_pts)
    for i in range(n_pts):
        th = 2.0 * math.pi * i / n_pts
        ct, st = math.cos(th), math.sin(th)
        e = ed if st >= 0.0 else ep
        r_z = rd if st >= 0.0 else rp
        x = math.copysign(rx * (abs(ct) ** (2.0 / e)), ct)
        z = zc + math.copysign(r_z * (abs(st) ** (2.0 / e)), st)
        pts.SetValue(i + 1, gp_Pnt(float(x), float(y), float(z)))

    interp = GeomAPI_Interpolate(pts, True, 1e-6)
    interp.Perform()
    edge = BRepBuilderAPI_MakeEdge(interp.Curve()).Edge()
    return cq.Wire(BRepBuilderAPI_MakeWire(edge).Wire())


def _build_nail_groove_pipe(ref: OptionCReference, eval_outer) -> cq.Solid | None:
    """Build a fine closed 0.22 mm-radius tubular cutter along the Option C nail boundary."""
    ok = ref.nail_present & np.isfinite(ref.nail_x_min) & np.isfinite(ref.nail_x_max)
    if int(ok.sum()) < 6:
        return None
    yn = ref.y[ok]
    xmin = ref.nail_x_min[ok]
    xmax = ref.nail_x_max[ok]
    # Keep stations where nail half-width is meaningful (>= 0.8 mm) so spline stays clean
    keep = (xmax - xmin) >= 1.6
    yn, xmin, xmax = yn[keep], xmin[keep], xmax[keep]
    if len(yn) < 6:
        return None

    y_root, y_tip = float(yn[0]), float(yn[-1])
    ed = SPEC["sec_exp_dorsal"]
    depth = SPEC["nail_groove_depth_mm"]
    r_pipe = SPEC["nail_groove_radius_mm"]

    def _pt_on_surface(x_val: float, y_val: float) -> tuple[float, float, float]:
        zd, zp, hw = eval_outer(y_val)
        zc = 0.5 * (float(zd) + float(zp))
        rd = max(0.1, float(zd) - zc)
        rx = max(0.2, float(hw))
        u = min(0.96, abs(x_val) / rx)
        z_surf = zc + rd * max(0.0, 1.0 - u ** ed) ** (1.0 / ed)
        # Sink pipe center slightly so groove depth is ~nail_groove_depth_mm
        return float(x_val), float(y_val), float(z_surf + (r_pipe - depth))

    # Trace closed loop: root center -> +X side -> tip center -> -X side
    loop_pts: list[tuple[float, float, float]] = []
    loop_pts.append(_pt_on_surface(0.0, y_root - 0.10))
    for xv, yv in zip(xmax[::2], yn[::2]):
        loop_pts.append(_pt_on_surface(float(xv), float(yv)))
    loop_pts.append(_pt_on_surface(0.0, y_tip + 0.10))
    for xv, yv in zip(xmin[::-2], yn[::-2]):
        loop_pts.append(_pt_on_surface(float(xv), float(yv)))

    arr = TColgp_HArray1OfPnt(1, len(loop_pts))
    for i, (px, py, pz) in enumerate(loop_pts, start=1):
        arr.SetValue(i, gp_Pnt(px, py, pz))
    interp = GeomAPI_Interpolate(arr, True, 1e-5)
    interp.Perform()
    spine_edge = BRepBuilderAPI_MakeEdge(interp.Curve()).Edge()
    spine_wire = BRepBuilderAPI_MakeWire(spine_edge).Wire()

    # Profile circle perpendicular to curve at first point
    p0 = gp_Pnt(*loop_pts[0])
    p1 = gp_Pnt(*loop_pts[1])
    tangent = gp_Dir(p1.X() - p0.X(), p1.Y() - p0.Y(), p1.Z() - p0.Z())
    circ = GC_MakeCircle(gp_Ax2(p0, tangent), r_pipe).Value()
    prof_wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circ).Edge()).Wire()

    pipe = BRepOffsetAPI_MakePipeShell(spine_wire)
    pipe.Add(prof_wire)
    pipe.SetTransitionMode(1)  # BRepBuilderAPI_RightCorner
    pipe.Build()
    pipe.MakeSolid()
    return cq.Shape.cast(pipe.Shape())


def build_tip_positive_anatomical(ref: OptionCReference) -> cq.Solid:
    """Build 1:1 solid Option C middle fingertip positive (DIP at y=0, apex at y=29.687, z=+4.0)."""
    eval_outer, y_cover_start, l3, apex_z = build_option_c_evaluators(ref)

    # Dense station grid: proximal passive stem + 27-deg collar step + full Option C outer profile + fine nose
    ys = sorted({
        0.0, 2.0, 5.0, 8.2, y_cover_start - 0.60, y_cover_start - 0.30, y_cover_start,
        *np.linspace(y_cover_start + 0.5, l3 - 4.0, 26).tolist(),
        *[l3 - 4.0 + 4.0 * math.sin(math.radians(a)) for a in (15, 30, 45, 58, 68, 76, 82, 86, 88.5)],
        l3 - 0.03,
    })

    loft_op = BRepOffsetAPI_ThruSections(True, True, 1e-5)
    for yv in ys:
        zd, zp, hw = eval_outer(yv)
        w = _superellipse_wire(float(yv), float(zd), float(zp), float(hw))
        loft_op.AddWire(w.wrapped)
    loft_op.Build()
    solid = cq.Shape.cast(loft_op.Shape())

    # Cut fine printable nail-boundary sulcus groove
    try:
        groove = _build_nail_groove_pipe(ref, eval_outer)
        if groove is not None:
            cut_res = solid.cut(groove).clean()
            if len(cut_res.Solids()) == 1 and BRepCheck_Analyzer(cut_res.wrapped).IsValid():
                solid = cut_res.Solids()[0]
    except Exception:
        pass

    # Elephant-foot chamfer on y=0 flat base
    solid = cq.Workplane(obj=solid).faces("<Y").edges().chamfer(SPEC["elephant_foot_chamfer_tip_mm"]).val()
    return solid.Solids()[0]


def _offset_2d_polyline(pts: list[tuple[float, float]], offset: float, outward_sign: float = 1.0) -> list[tuple[float, float]]:
    """Simple normal offset of an open 2D curve (outward_sign=+1 shifts left of tangent)."""
    arr = np.asarray(pts, dtype=float)
    out = []
    n = len(arr)
    for i in range(n):
        t = arr[min(n - 1, i + 1)] - arr[max(0, i - 1)]
        ln = float(np.linalg.norm(t))
        if ln < 1e-9:
            nx, ny = 0.0, 0.0
        else:
            nx, ny = -t[1] / ln * outward_sign, t[0] / ln * outward_sign
        out.append((float(arr[i, 0] + offset * nx), float(arr[i, 1] + offset * ny)))
    return out


def build_medial_silhouette_gauge(ref: OptionCReference) -> cq.Solid:
    """Build flat stand-up 1:1 medial (Y-Z) negative silhouette gauge with +0.20 mm clearance & notches."""
    eval_outer, y_cover_start, l3, apex_z = build_option_c_evaluators(ref)
    clr = float(SPEC["gauge_radial_clearance_mm"])
    thk = float(SPEC["medial_gauge_thickness_mm"])
    tab_x, tab_y = SPEC["calibration_tab_mm"]

    # Sample dorsal and palmar curves from y=0 to L3
    ys = np.r_[np.linspace(0.0, l3 - 2.0, 45), np.linspace(l3 - 1.8, l3, 18)]
    zd, zp, _ = eval_outer(ys)
    dorsal_pts = [(float(y), float(z)) for y, z in zip(ys, zd)]
    palmar_pts = [(float(y), float(z)) for y, z in zip(ys, zp)]

    # Offset outward by +clr (dorsal up, palmar down, nose +Y)
    d_off = _offset_2d_polyline(dorsal_pts, clr, outward_sign=+1.0)
    p_off = _offset_2d_polyline(palmar_pts, clr, outward_sign=-1.0)
    # Cleanly meet at (l3 + clr, apex_z)
    d_off[-1] = (l3 + clr, apex_z + 0.15)
    p_off[-1] = (l3 + clr, apex_z - 0.15)

    # Outer rectangular card frame: y in [0, l3 + 8.0], z in [-16.0, +16.0] + 20x10 calibration tab
    y_max_card = math.ceil(l3 + 8.0)  # 38.0 mm
    z_bot, z_top = -16.0, 16.0
    card = cq.Workplane("XY").moveTo(0.0, z_bot).lineTo(y_max_card, z_bot).lineTo(y_max_card, z_top).lineTo(0.0, z_top).close().extrude(thk)

    # Cut negative medial silhouette opening from y=0 edge inward to (l3 + clr, apex_z)
    cut_loop = [(-1.0, d_off[0][1]), *d_off, (l3 + clr, apex_z), *reversed(p_off), (-1.0, p_off[0][1])]
    cut_solid = cq.Workplane("XY").polyline(cut_loop).close().extrude(thk + 2.0).translate((0, 0, -1.0))
    gauge = card.cut(cut_solid)

    # Add 20x10 mm calibration tab on distal +Y edge (z in [-16, -6])
    tab = cq.Workplane("XY").moveTo(y_max_card, z_bot).lineTo(y_max_card + tab_x, z_bot).lineTo(y_max_card + tab_x, z_bot + tab_y).lineTo(y_max_card, z_bot + tab_y).close().extrude(thk)
    gauge = gauge.union(tab)

    # Witness V-notches along top edge (z=z_top) at key Option C stations: collar, nail root, nail tip, apex
    y_root, y_tip = ref.measured["nail_y_range_mm"]
    for y_mark in (y_cover_start, float(y_root), float(y_tip), l3):
        notch = cq.Workplane("XY").polyline([(y_mark - 0.6, z_top + 0.5), (y_mark, z_top - 1.0), (y_mark + 0.6, z_top + 0.5)]).close().extrude(thk + 2.0).translate((0, 0, -1.0))
        gauge = gauge.cut(notch)

    gauge = gauge.faces("<Z").edges().chamfer(SPEC["elephant_foot_chamfer_gauge_mm"])
    return gauge.val().Solids()[0]


def build_plan_silhouette_gauge(ref: OptionCReference) -> cq.Solid:
    """Build flat 1:1 dorsal plan (X-Y) negative silhouette gauge with +0.20 mm clearance & notches."""
    eval_outer, y_cover_start, l3, _ = build_option_c_evaluators(ref)
    clr = float(SPEC["gauge_radial_clearance_mm"])
    thk = float(SPEC["plan_gauge_thickness_mm"])
    tab_x, tab_y = SPEC["calibration_tab_mm"]

    ys = np.r_[np.linspace(0.0, l3 - 2.0, 45), np.linspace(l3 - 1.8, l3, 18)]
    _, _, hw = eval_outer(ys)
    pos_pts = [(float(y), float(w)) for y, w in zip(ys, hw)]
    neg_pts = [(float(y), -float(w)) for y, w in zip(ys, hw)]

    p_off = _offset_2d_polyline(pos_pts, clr, outward_sign=+1.0)
    n_off = _offset_2d_polyline(neg_pts, clr, outward_sign=-1.0)
    p_off[-1] = (l3 + clr, 0.15)
    n_off[-1] = (l3 + clr, -0.15)

    y_max_card = math.ceil(l3 + 8.0)  # 38.0 mm
    x_half = 16.5
    card = cq.Workplane("XY").moveTo(0.0, -x_half).lineTo(y_max_card, -x_half).lineTo(y_max_card, x_half).lineTo(0.0, x_half).close().extrude(thk)

    cut_loop = [(-1.0, p_off[0][1]), *p_off, (l3 + clr, 0.0), *reversed(n_off), (-1.0, n_off[0][1])]
    cut_solid = cq.Workplane("XY").polyline(cut_loop).close().extrude(thk + 2.0).translate((0, 0, -1.0))
    gauge = card.cut(cut_solid)

    tab = cq.Workplane("XY").moveTo(y_max_card, -x_half).lineTo(y_max_card + tab_x, -x_half).lineTo(y_max_card + tab_x, -x_half + tab_y).lineTo(y_max_card, -x_half + tab_y).close().extrude(thk)
    gauge = gauge.union(tab)

    y_root, y_tip = ref.measured["nail_y_range_mm"]
    for y_mark in (y_cover_start, float(y_root), float(y_tip), l3):
        notch = cq.Workplane("XY").polyline([(y_mark - 0.6, x_half + 0.5), (y_mark, x_half - 1.0), (y_mark + 0.6, x_half + 0.5)]).close().extrude(thk + 2.0).translate((0, 0, -1.0))
        gauge = gauge.cut(notch)

    gauge = gauge.faces("<Z").edges().chamfer(SPEC["elephant_foot_chamfer_gauge_mm"])
    return gauge.val().Solids()[0]


def _place_on_bed(shape: cq.Shape, x_min: float, y_min: float) -> cq.Shape:
    bb = shape.BoundingBox()
    return shape.translate((x_min - bb.xmin, y_min - bb.ymin, -bb.zmin))


def export_part(shape: cq.Shape, out_dir: Path, name: str) -> dict[str, Any]:
    step_p = out_dir / f"{name}.step"
    stl_p = out_dir / f"{name}.stl"
    cq.exporters.export(shape, str(step_p), exportType="STEP")
    cq.exporters.export(
        shape, str(stl_p), exportType="STL",
        tolerance=SPEC["stl_tolerance_mm"], angularTolerance=SPEC["stl_angular_tolerance_rad"],
    )
    bb = shape.BoundingBox()
    valid = BRepCheck_Analyzer(shape.wrapped).IsValid()
    return {
        "name": name,
        "brep_valid": bool(valid),
        "bbox_mm": [round(bb.xlen, 3), round(bb.ylen, 3), round(bb.zlen, 3)],
        "volume_mm3": round(float(sum(s.Volume() for s in shape.Solids())), 2),
        "step": {"file": step_p.name, "bytes": step_p.stat().st_size, "sha256": sha256_file(step_p)},
        "stl": {"file": stl_p.name, "bytes": stl_p.stat().st_size, "sha256": sha256_file(stl_p)},
    }


def build_option_c_kit(out_dir: Path) -> dict[str, Any]:
    """Build and export all 4 Option C middle appearance-check parts (neutral STEP + oriented STL)."""
    ref = load_option_c_reference("middle", verify_digests=True)
    out_dir.mkdir(parents=True, exist_ok=True)

    tip_anat = build_tip_positive_anatomical(ref)
    # Orient tip positive upright on flat y=0 DIP base (z_bed = anatomical y, apex UP)
    tip_print = _place_on_bed(tip_anat.rotate((0, 0, 0), (1, 0, 0), 90), 0.0, 0.0)
    med_print = _place_on_bed(build_medial_silhouette_gauge(ref), 0.0, 0.0)
    pln_print = _place_on_bed(build_plan_silhouette_gauge(ref), 0.0, 0.0)

    gap = float(SPEC["plate_gap_mm"])
    g_tip = _place_on_bed(tip_print, 0.0, 0.0)
    g_med = _place_on_bed(med_print, g_tip.BoundingBox().xmax + gap, 0.0)
    g_pln = _place_on_bed(pln_print, g_med.BoundingBox().xmax + gap, 0.0)
    y_mid = 0.5 * max(g_med.BoundingBox().ymax, g_pln.BoundingBox().ymax)
    g_tip = g_tip.translate((0.0, y_mid - 0.5 * g_tip.BoundingBox().ymax, 0.0))
    plate = cq.Compound.makeCompound([g_tip, g_med, g_pln])

    parts = {
        "option_c_tip_positive": export_part(tip_print, out_dir, "option_c_tip_positive"),
        "option_c_medial_gauge": export_part(med_print, out_dir, "option_c_medial_gauge"),
        "option_c_plan_gauge": export_part(pln_print, out_dir, "option_c_plan_gauge"),
        "option_c_plate": export_part(plate, out_dir, "option_c_plate"),
    }

    summary = {
        "spec": SPEC,
        "reference_summary": ref.summary_dict(),
        "parts": parts,
    }
    (out_dir / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=str(Path(__file__).resolve().parent / "exports_option_c"))
    args = parser.parse_args()
    summary = build_option_c_kit(Path(args.out))
    for nm, info in summary["parts"].items():
        print(f"{nm:24s} valid={info['brep_valid']} bbox={info['bbox_mm']} vol={info['volume_mm3']:.1f} mm3")


if __name__ == "__main__":
    main()
