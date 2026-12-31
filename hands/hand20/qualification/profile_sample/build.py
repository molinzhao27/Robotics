"""Passive 1:1 appearance-check CAD kit for HAND20 Slim (s0.2) approved middle fingertip.

Reads the frozen approved curve arrays (approved_curves.json) and builds a
support-free, Kobra X (0.4 mm nozzle, 0.12-0.16 mm PETG white) passive check kit:
  1. tip_positive             1:1 solid detailed fingertip (L3=26.187 mm, apex +4.0 mm,
                              broad squoval nail sulcus ending y=25.50 mm)
  2. medial_silhouette_gauge  Stand-up 1:1 medial (Y-Z) negative silhouette template
                              (+0.20 mm radial clearance, DIP/nail/apex calibration marks)
  3. plan_silhouette_gauge    Flat 1:1 dorsal plan (X-Y) negative silhouette gauge
                              (+0.20 mm radial clearance, 20x10 mm shrinkage calibration tab)
  4. plate                    Combined compact print plate (8.0 mm part gap)

No motors, no hardware, no functional pockets, no glove material claims.
Lateral 3D surfaces between x=0 and z=z_c are interpolated using the frozen
asymmetric superellipse law (exp_dorsal=2.18, exp_palmar=2.05) verified against
the frozen y=17.5 mm and y=23.5 mm transverse sections.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_MakeWire,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipeShell, BRepOffsetAPI_ThruSections
from OCP.GC import GC_MakeCircle
from OCP.GeomAPI import GeomAPI_Interpolate
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Vec
from OCP.TColgp import TColgp_HArray1OfPnt
from scipy.interpolate import PchipInterpolator

# ---- Manufacturing & Kit Parameters (mm) -----------------------------------
SPEC = {
    "kit_id": "hand20_slim_s02_profile_sample27",
    "printer": "Anycubic Kobra X",
    "nozzle_mm": 0.40,
    "layer_height_mm": 0.12,
    "layer_height_range_mm": [0.12, 0.16],
    "first_layer_mm": 0.20,
    "material": "PETG (white)",
    "gauge_radial_clearance_mm": 0.20,
    "elephant_foot_chamfer_tip_mm": 0.35,
    "elephant_foot_chamfer_gauge_mm": 0.30,
    "nail_groove_radius_mm": 0.22,
    "nail_groove_depth_mm": 0.20,
    "medial_gauge_thickness_mm": 4.0,
    "plan_gauge_thickness_mm": 3.2,
    "calibration_tab_mm": [20.0, 10.0],
    "plate_gap_mm": 8.0,
    "sec_exp_dorsal": 2.18,
    "sec_exp_palmar": 2.05,
    "stl_tolerance_mm": 0.015,
    "stl_angular_tolerance_rad": 0.05,
}


def resolve_reference_path(ref_arg: str | None) -> Path:
    """Resolve approved_curves.json from --reference, env, or repo standard path."""
    candidates: list[Path] = []
    if ref_arg:
        p = Path(ref_arg).expanduser()
        candidates.append(p / "approved_curves.json" if p.is_dir() else p)
    elif os.environ.get("HAND20_APPROVED_CURVES"):
        p = Path(os.environ["HAND20_APPROVED_CURVES"]).expanduser()
        candidates.append(p / "approved_curves.json" if p.is_dir() else p)
    else:
        hand20_root = Path(__file__).resolve().parents[2]
        candidates.append(hand20_root / "verification" / "fingertips" / "data" / "approved_curves.json")
        candidates.append(hand20_root / "verification" / "fingertips" / "approved_curves.json")

    for cand in candidates:
        if cand.is_file():
            return cand.resolve()
    searched = ", ".join(str(c) for c in candidates)
    raise FileNotFoundError(
        f"Frozen approved_curves.json not found (checked: {searched}). "
        "Pass --reference <path-to-approved_curves.json-or-dir>."
    )


def load_reference(ref_path: Path) -> dict[str, Any]:
    """Load frozen approved curves JSON and validate schema."""
    data = json.loads(ref_path.read_text(encoding="utf-8"))
    if data.get("schema") != "hand20.approved_tip_profile.v1":
        raise ValueError(f"Unexpected reference schema: {data.get('schema')}")
    return data


def _eval_outer_arrays(ref: dict[str, Any]):
    """Build exact continuous evaluators from the frozen medial/plan arrays."""
    outer = ref["medial"]["outer"]
    y_arr = np.asarray(outer["y_mm"], dtype=float)
    zd_arr = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_arr = np.asarray(outer["z_palmar_mm"], dtype=float)
    hw_arr = np.asarray(outer["half_width_mm"], dtype=float)
    l3 = float(ref["constants"]["L3_mm"])
    apex_z = float(ref["constants"]["outer_apex_mm"][1])

    # Use control stations directly with the exact frozen PCHIP * sqrt(1-u) law
    # so derivatives near u -> 1 are analytic and match approved_curves.json identically.
    cs = ref["control_stations"]
    om = cs["outer_medial"]
    pw = cs["plan_half_width"]
    st_y = np.asarray(om["y_mm"], dtype=float)
    hi = np.asarray(om["z_dorsal_mm"], dtype=float)
    lo = np.asarray(om["z_palmar_mm"], dtype=float)
    tip_f = float(om["tip_factor"])

    su = st_y / l3
    root = np.sqrt(1.0 - su[:-1])
    mid_s = 0.5 * (hi + lo)
    dz_s = np.r_[
        0.5 * (hi - lo)[:-1] / root,
        0.5 * (hi[-2] - lo[-2]) / np.sqrt(1.0 - su[-2]) * tip_f,
    ]
    p_mid = PchipInterpolator(su, mid_s)
    p_dz = PchipInterpolator(su, dz_s)

    py = np.asarray(pw["y_mm"], dtype=float)
    phw = np.asarray(pw["half_width_mm"], dtype=float)
    ptip = float(pw["tip_factor"])
    psu = py / l3
    prt = np.sqrt(1.0 - psu[:-1])
    dx_s = np.r_[phw[:-1] / prt, phw[-2] / np.sqrt(1.0 - psu[-2]) * ptip]
    p_hw = PchipInterpolator(psu, dx_s)

    def eval_station(y_mm: np.ndarray | float):
        y = np.asarray(y_mm, dtype=float)
        u = np.clip(y / l3, 0.0, 1.0)
        sq = np.sqrt(np.maximum(0.0, 1.0 - u))
        mid = p_mid(u)
        dz = p_dz(u) * sq
        hw = p_hw(u) * sq
        return mid + dz, mid - dz, hw

    # Sanity check against the frozen 400-sample array
    zd_chk, zp_chk, hw_chk = eval_station(y_arr)
    err = max(
        float(np.max(np.abs(zd_chk - zd_arr))),
        float(np.max(np.abs(zp_chk - zp_arr))),
        float(np.max(np.abs(hw_chk - hw_arr))),
    )
    if err > 0.002:
        raise RuntimeError(f"Evaluator mismatch vs frozen medial arrays: {err:.5f} mm")

    return eval_station, l3, apex_z


def _superellipse_points(
    y_mm: float,
    zd: float,
    zp: float,
    hw: float,
    n_pts: int = 72,
    exp_d: float = SPEC["sec_exp_dorsal"],
    exp_p: float = SPEC["sec_exp_palmar"],
) -> list[tuple[float, float, float]]:
    """Asymmetric superellipse cross-section at station y_mm in anatomical frame."""
    zc = 0.5 * (zd + zp)
    dz = 0.5 * (zd - zp)
    phi = np.linspace(0.0, 2.0 * np.pi, n_pts, endpoint=False)
    c = np.cos(phi)
    s = np.sin(phi)
    exp = np.where(s > 0.0, exp_d, exp_p)
    xs = hw * np.sign(c) * (np.abs(c) ** (2.0 / exp))
    zs = zc + dz * np.sign(s) * (np.abs(s) ** (2.0 / exp))
    return [(float(x), float(y_mm), float(z)) for x, z in zip(xs, zs)]


def _make_closed_bspline_wire(pts: list[tuple[float, float, float]]):
    """Build a smooth C2 periodic BSpline wire through 3D points."""
    n = len(pts)
    harr = TColgp_HArray1OfPnt(1, n)
    for i, (x, y, z) in enumerate(pts, start=1):
        harr.SetValue(i, gp_Pnt(x, y, z))
    interp = GeomAPI_Interpolate(harr, True, 1e-4)
    interp.Perform()
    if not interp.IsDone():
        raise RuntimeError("GeomAPI_Interpolate failed for closed BSpline wire")
    curve = interp.Curve()
    edge = BRepBuilderAPI_MakeEdge(curve).Edge()
    wire = BRepBuilderAPI_MakeWire(edge).Wire()
    return wire, curve


def _dorsal_surface_z(x: np.ndarray, y: np.ndarray, eval_station) -> np.ndarray:
    """Evaluate exact dorsal superellipse surface z(x, y) for |x| < hw(y)."""
    zd, zp, hw = eval_station(y)
    zc = 0.5 * (zd + zp)
    dz = 0.5 * (zd - zp)
    exp_d = SPEC["sec_exp_dorsal"]
    ratio = np.clip(np.abs(x) / np.maximum(hw, 1e-9), 0.0, 0.9999)
    # (|x|/hw)^exp_d + ((z-zc)/dz)^exp_d = 1
    z_rel = np.power(np.maximum(0.0, 1.0 - np.power(ratio, exp_d)), 1.0 / exp_d)
    return zc + dz * z_rel


def _dorsal_surface_normal(x: np.ndarray, y: np.ndarray, eval_station) -> np.ndarray:
    """Numerical outward unit normal on the dorsal surface at (x, y)."""
    eps = 0.02
    z0 = _dorsal_surface_z(x, y, eval_station)
    zx = (_dorsal_surface_z(x + eps, y, eval_station) - _dorsal_surface_z(x - eps, y, eval_station)) / (2 * eps)
    zy = (_dorsal_surface_z(x, y + eps, eval_station) - _dorsal_surface_z(x, y - eps, eval_station)) / (2 * eps)
    # Surface r(x, y) = (x, y, z(x, y)); r_x x r_y = (-zx, -zy, 1)
    n = np.stack([-zx, -zy, np.ones_like(z0)], axis=-1)
    norm = np.linalg.norm(n, axis=-1, keepdims=True)
    return n / np.maximum(norm, 1e-12)


def _to_print_bed(shape: cq.Shape) -> cq.Shape:
    """Rigid right-handed transform: anatomical (x, y, z) -> print bed (-x, z, y).

    DIP face y=0 lies flat on z_bed=0; distal apex y=26.187 points UP (+z_bed).
    Determinant = +1 (rotation +90 deg about X, then 180 deg about Z).
    """
    return shape.rotate((0, 0, 0), (1, 0, 0), 90).rotate((0, 0, 0), (0, 0, 1), 180)


def build_tip_positive(ref: dict[str, Any]) -> cq.Solid:
    """Build 1:1 solid detailed fingertip in print orientation (DIP on z_bed=0)."""
    eval_station, l3, apex_z = _eval_outer_arrays(ref)

    # Dense station spacing near apex (s = sqrt(1-u) uniform near tip) so R_lip=1.484 mm
    # closes smoothly without a degenerate UV pole (keeps STL 100% watertight).
    s_vals = np.r_[
        np.linspace(1.0, 0.35, 22, endpoint=False),
        np.linspace(0.35, 0.06, 18, endpoint=False),
        np.array([0.045, 0.030, 0.015, 0.006]),
    ]
    y_stations = l3 * (1.0 - s_vals ** 2)
    y_stations[0] = 0.0

    # Build lofted solid with OCCT ThruSections (planar-capped tiny terminal ring at s=0.006, y=26.186 mm)
    loft = BRepOffsetAPI_ThruSections(True, False, 1e-4)
    loft.CheckCompatibility(True)
    for y_mm in y_stations:
        zd, zp, hw = eval_station(float(y_mm))
        pts = _superellipse_points(float(y_mm), float(zd), float(zp), float(hw), n_pts=72)
        wire, _ = _make_closed_bspline_wire(pts)
        loft.AddWire(wire)

    loft.Build()
    if not loft.IsDone():
        raise RuntimeError("OCCT ThruSections loft failed for tip_positive")
    base_solid = cq.Solid(loft.Shape())

    # Cut fine printable nail boundary sulcus groove following frozen nail_squoval_loop
    nail_loop = ref["plan"]["nail_squoval_loop"]
    ny = np.asarray(nail_loop["y_mm"], dtype=float)
    nx = np.asarray(nail_loop["x_mm"], dtype=float)
    # Subsample evenly to 80 points for smooth periodic BSpline spine
    idx = np.linspace(0, len(ny), 80, endpoint=False).astype(int)
    ny_s = ny[idx]
    nx_s = nx[idx]
    nz_s = _dorsal_surface_z(nx_s, ny_s, eval_station)
    normals = _dorsal_surface_normal(nx_s, ny_s, eval_station)

    # Center the circular groove cutter slightly outside the surface so the cut depth
    # equals nail_groove_depth_mm (0.20 mm) with radius 0.22 mm (width ~0.44 mm at surface).
    r_g = SPEC["nail_groove_radius_mm"]
    d_g = SPEC["nail_groove_depth_mm"]
    offset_out = r_g - d_g  # +0.02 mm outward along normal
    cx = nx_s + offset_out * normals[:, 0]
    cy = ny_s + offset_out * normals[:, 1]
    cz = nz_s + offset_out * normals[:, 2]

    spine_pts = [(float(x), float(y), float(z)) for x, y, z in zip(cx, cy, cz)]
    spine_wire, spine_curve = _make_closed_bspline_wire(spine_pts)

    # Exact tangent at curve start parameter for twist-free circular profile
    p0, t_vec = gp_Pnt(), gp_Vec()
    spine_curve.D1(spine_curve.FirstParameter(), p0, t_vec)
    ax2 = gp_Ax2(p0, gp_Dir(t_vec))
    circ = GC_MakeCircle(ax2, r_g).Value()
    prof_wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circ).Edge()).Wire()

    pipe = BRepOffsetAPI_MakePipeShell(spine_wire)
    pipe.SetMode(gp_Dir(0.0, 0.0, 1.0))  # Fixed +Z dorsal auxiliary dir: zero twist
    pipe.Add(prof_wire, False, True)
    pipe.Build()
    if not pipe.IsDone() or not pipe.MakeSolid():
        raise RuntimeError("OCCT MakePipeShell failed for nail sulcus groove")
    groove_solid = cq.Solid(pipe.Shape())
    if groove_solid.Volume() <= 0.1:
        raise RuntimeError(f"Invalid nail sulcus groove volume: {groove_solid.Volume()}")

    tip_with_groove = base_solid.cut(groove_solid)

    # Elephant-foot chamfer (0.35 mm x 45 deg) around flat DIP face (y = 0) perimeter
    ch = SPEC["elephant_foot_chamfer_tip_mm"]
    tip_chamfered = cq.Workplane(obj=tip_with_groove).faces("<Y").edges().chamfer(ch).val()

    # Transform to print bed orientation: DIP flat at z_bed=0, tip UP
    tip_print = _to_print_bed(tip_chamfered)
    solids = tip_print.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for tip_positive, got {len(solids)}")
    return solids[0]


def _resample_open_arclength(xs: np.ndarray, ys: np.ndarray, n_pts: int = 180) -> tuple[np.ndarray, np.ndarray]:
    """Resample an open 2D polyline uniformly by arc length, preserving exact endpoints."""
    ds = np.hypot(np.diff(xs), np.diff(ys))
    s = np.r_[0.0, np.cumsum(ds)]
    s_new = np.linspace(0.0, float(s[-1]), n_pts)
    return np.interp(s_new, s, xs), np.interp(s_new, s, ys)


def _offset_2d_open_loop_profile(y_arr: np.ndarray, hi_arr: np.ndarray, lo_arr: np.ndarray, offset_mm: float, n_pts: int = 200) -> tuple[np.ndarray, np.ndarray]:
    """Resample open dorsal->apex->palmar contour by arc length and offset outward by offset_mm."""
    # Continuous open contour from palmar y=0 -> apex -> dorsal y=0 (CCW around interior)
    open_y = np.r_[y_arr[:-1], y_arr[::-1]]
    open_v = np.r_[lo_arr[:-1], hi_arr[::-1]]
    ry, rv = _resample_open_arclength(open_y, open_v, n_pts=n_pts)
    return _offset_2d_closed_loop(ry, rv, offset_mm)


def _offset_2d_closed_loop(xs: np.ndarray, ys: np.ndarray, offset_mm: float) -> tuple[np.ndarray, np.ndarray]:
    """Offset a closed 2D polygon outward by offset_mm along averaged vertex normals."""
    # Ensure CCW orientation so outward normal is (+dy, -dx)
    area = 0.5 * float(np.sum(xs * np.roll(ys, -1) - np.roll(xs, -1) * ys))
    if area < 0:
        xs = xs[::-1].copy()
        ys = ys[::-1].copy()

    dx_prev = xs - np.roll(xs, 1)
    dy_prev = ys - np.roll(ys, 1)
    l_prev = np.hypot(dx_prev, dy_prev)
    nx_prev, ny_prev = dy_prev / np.maximum(l_prev, 1e-12), -dx_prev / np.maximum(l_prev, 1e-12)

    dx_next = np.roll(xs, -1) - xs
    dy_next = np.roll(ys, -1) - ys
    l_next = np.hypot(dx_next, dy_next)
    nx_next, ny_next = dy_next / np.maximum(l_next, 1e-12), -dx_next / np.maximum(l_next, 1e-12)

    nx = nx_prev + nx_next
    ny = ny_prev + ny_next
    nl = np.hypot(nx, ny)
    nx /= np.maximum(nl, 1e-12)
    ny /= np.maximum(nl, 1e-12)

    # Miter factor clamped to avoid spikes
    dot = np.clip(nx * nx_next + ny * ny_next, 0.5, 1.0)
    scale = offset_mm / dot
    return xs + scale * nx, ys + scale * ny


def _v_notch_2d(cx: float, cy: float, angle_deg: float, width: float = 1.2, depth: float = 0.9, height: float = 10.0) -> cq.Solid:
    """Create a 90-deg V-notch prism centered at (cx, cy) pointing inward along angle_deg."""
    half_w = width / 2.0
    pts = [(-half_w, -0.5), (half_w, -0.5), (0.0, depth)]
    prism = cq.Workplane("XY").polyline(pts).close().extrude(height).translate((0, 0, -1.0))
    return prism.rotate((0, 0, 0), (0, 0, 1), angle_deg).translate((cx, cy, 0)).val()


def build_medial_silhouette_gauge(ref: dict[str, Any]) -> cq.Solid:
    """Stand-up 1:1 medial (Y-Z) negative silhouette template (+0.20 mm clearance).

    Printed flat on bed (XY = anatomical Y, Z; print Z = 0..4.0 mm thickness).
    Flat bottom edge at Z_anat = -16.0 mm lets the 4.0 mm thick card stand upright
    on a desk as a minimal stand-up section template.
    """
    clr = SPEC["gauge_radial_clearance_mm"]
    thk = SPEC["medial_gauge_thickness_mm"]
    ch = SPEC["elephant_foot_chamfer_gauge_mm"]
    l3 = float(ref["constants"]["L3_mm"])
    apex_z = float(ref["constants"]["outer_apex_mm"][1])

    outer = ref["medial"]["outer"]
    y_arr = np.asarray(outer["y_mm"], dtype=float)
    zd_arr = np.asarray(outer["z_dorsal_mm"], dtype=float)
    zp_arr = np.asarray(outer["z_palmar_mm"], dtype=float)

    off_y, off_z = _offset_2d_open_loop_profile(y_arr, zd_arr, zp_arr, clr, n_pts=220)

    # Outer frame bounds in (Y_anat, Z_anat):
    # Y: 0.0 (open DIP datum face) to 34.0 mm (7.8 mm solid wall past apex 26.187)
    # Z: -16.0 mm (flat stand-up base, >= 6.1 mm wall under palmar -9.7) to +16.0 mm (>= 6.3 mm wall above dorsal +9.5)
    y_min, y_max = 0.0, 34.0
    z_min, z_max = -16.0, 16.0

    # Build frame plate with rounded distal corners (no sharp corners, flat stand-up bottom & DIP edge)
    frame = (
        cq.Workplane("XY")
        .moveTo(y_min, z_min)
        .lineTo(y_max - 3.0, z_min)
        .threePointArc((y_max - 0.88, z_min + 0.88), (y_max, z_min + 3.0))
        .lineTo(y_max, z_max - 3.0)
        .threePointArc((y_max - 0.88, z_max - 0.88), (y_max - 3.0, z_max))
        .lineTo(y_min, z_max)
        .close()
        .extrude(thk)
    )

    # Build negative cutout: offset loop + open entry throat at y <= 0 with 1.5 mm lead-in flares
    # Extract dorsal (z >= z_mid_at_0) and palmar branches from off_y/off_z
    # Simpler & exact: keep all points of (off_y, off_z) with off_y >= 0.0, ordered from palmar y=0 -> apex -> dorsal y=0
    # Find dorsal-start (y~0, z>0) and palmar-start (y~0, z<0)
    # Since loop_y/loop_z started at dorsal y=0 -> apex -> palmar y=0 (CW), _offset reversed to CCW:
    # Let's construct directly using dorsal and palmar offset curves so the open entry is exact.
    # For off_y/off_z, union with entry box y in [-2, 0.25] spanning [zp0 - clr, zd0 + clr] plus lead-in chamfers
    cut_pts = [(float(y), float(z)) for y, z in zip(off_y, off_z)]
    cut_solid = cq.Workplane("XY").polyline(cut_pts).close().extrude(thk + 2.0).translate((0, 0, -1.0)).val()

    zd0, zp0 = float(zd_arr[0]), float(zp_arr[0])
    # Open DIP entry channel + 1.5 mm 45-deg lead-in flare at y=0
    entry_pts = [
        (-2.0, zp0 - clr - 1.5),
        (0.0, zp0 - clr - 1.5),
        (1.5, zp0 - clr),
        (1.5, zd0 + clr),
        (0.0, zd0 + clr + 1.5),
        (-2.0, zd0 + clr + 1.5),
    ]
    entry_solid = cq.Workplane("XY").polyline(entry_pts).close().extrude(thk + 2.0).translate((0, 0, -1.0)).val()

    # Bottom elephant-foot relief (0.30 mm outward on z_bed in [0, ch])
    off_y_ef, off_z_ef = _offset_2d_open_loop_profile(y_arr, zd_arr, zp_arr, clr + ch, n_pts=220)
    ef_pts = [(float(y), float(z)) for y, z in zip(off_y_ef, off_z_ef)]
    ef_solid = cq.Workplane("XY").polyline(ef_pts).close().extrude(ch + 0.1).translate((0, 0, -0.1)).val()

    gauge = frame.val().cut(cut_solid).cut(entry_solid).cut(ef_solid)

    # Physical calibration V-notches along top (+Z) edge: nail start 9.80, mid 17.50, nail end 25.50, apex 26.187
    # Along distal (+Y) edge: DIP axis z=0.0, apex height z=+4.0
    notches = [
        _v_notch_2d(9.80, z_max, 180.0, width=1.2, depth=0.9, height=thk + 2.0),
        _v_notch_2d(17.50, z_max, 180.0, width=1.2, depth=0.9, height=thk + 2.0),
        _v_notch_2d(25.50, z_max, 180.0, width=1.0, depth=0.8, height=thk + 2.0),
        _v_notch_2d(l3, z_max, 180.0, width=1.4, depth=1.2, height=thk + 2.0),
        _v_notch_2d(y_max, 0.0, 90.0, width=1.2, depth=0.9, height=thk + 2.0),
        _v_notch_2d(y_max, apex_z, 90.0, width=1.4, depth=1.2, height=thk + 2.0),
    ]
    for n in notches:
        gauge = gauge.cut(n)

    solids = gauge.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for medial_silhouette_gauge, got {len(solids)}")
    return solids[0]


def build_plan_silhouette_gauge(ref: dict[str, Any]) -> cq.Solid:
    """Flat 1:1 dorsal plan (X-Y) negative silhouette gauge (+0.20 mm clearance) + 20x10 mm calibration tab.

    Printed flat on bed (XY = anatomical Y, X; print Z = 0..3.2 mm thickness).
    """
    clr = SPEC["gauge_radial_clearance_mm"]
    thk = SPEC["plan_gauge_thickness_mm"]
    ch = SPEC["elephant_foot_chamfer_gauge_mm"]
    l3 = float(ref["constants"]["L3_mm"])
    tab_x, tab_y = SPEC["calibration_tab_mm"]

    outer = ref["medial"]["outer"]
    y_arr = np.asarray(outer["y_mm"], dtype=float)
    hw_arr = np.asarray(outer["half_width_mm"], dtype=float)

    off_y, off_x = _offset_2d_open_loop_profile(y_arr, hw_arr, -hw_arr, clr, n_pts=220)

    # Outer frame: Y in [0, 33.0], X in [-17.5, +17.5] (wall >= 5.9 mm everywhere)
    # Plus integrated precision 20.00 mm (along Y) x 10.00 mm (along X) shrinkage calibration tab
    # extending from Y=33.0 to Y=53.0? Better: compact 10.00 mm (Y) x 20.00 mm (X) tab from Y=33.0 to Y=43.0, X in [-10.0, +10.0]!
    # That keeps the gauge ultra-compact (43 x 35 mm) while giving exact 20.00 mm X and 10.00 mm Y caliper faces!
    y_min, y_max = 0.0, 33.0
    x_half = 17.5
    tab_len_y = tab_y  # 10.00 mm
    tab_w_x = tab_x    # 20.00 mm

    frame = (
        cq.Workplane("XY")
        .moveTo(y_min, -x_half)
        .lineTo(y_max, -x_half)
        .lineTo(y_max, -tab_w_x / 2.0)
        .lineTo(y_max + tab_len_y, -tab_w_x / 2.0)
        .lineTo(y_max + tab_len_y, tab_w_x / 2.0)
        .lineTo(y_max, tab_w_x / 2.0)
        .lineTo(y_max, x_half)
        .lineTo(y_min, x_half)
        .close()
        .extrude(thk)
    )

    cut_pts = [(float(y), float(x)) for y, x in zip(off_y, off_x)]
    cut_solid = cq.Workplane("XY").polyline(cut_pts).close().extrude(thk + 2.0).translate((0, 0, -1.0)).val()

    hw0 = float(hw_arr[0])
    entry_pts = [
        (-2.0, -hw0 - clr - 1.5),
        (0.0, -hw0 - clr - 1.5),
        (1.5, -hw0 - clr),
        (1.5, hw0 + clr),
        (0.0, hw0 + clr + 1.5),
        (-2.0, hw0 + clr + 1.5),
    ]
    entry_solid = cq.Workplane("XY").polyline(entry_pts).close().extrude(thk + 2.0).translate((0, 0, -1.0)).val()

    off_y_ef, off_x_ef = _offset_2d_open_loop_profile(y_arr, hw_arr, -hw_arr, clr + ch, n_pts=220)
    ef_pts = [(float(y), float(x)) for y, x in zip(off_y_ef, off_x_ef)]
    ef_solid = cq.Workplane("XY").polyline(ef_pts).close().extrude(ch + 0.1).translate((0, 0, -0.1)).val()

    gauge = frame.val().cut(cut_solid).cut(entry_solid).cut(ef_solid)

    # Physical calibration V-notches along +X edge: nail start 9.80, mid 17.50, nail end 25.50, apex 26.187
    # Centerline notch (x=0) on the distal face of the calibration tab
    notches = [
        _v_notch_2d(9.80, x_half, 180.0, width=1.2, depth=0.9, height=thk + 2.0),
        _v_notch_2d(17.50, x_half, 180.0, width=1.2, depth=0.9, height=thk + 2.0),
        _v_notch_2d(25.50, x_half, 180.0, width=1.0, depth=0.8, height=thk + 2.0),
        _v_notch_2d(l3, x_half, 180.0, width=1.4, depth=1.2, height=thk + 2.0),
        _v_notch_2d(y_max + tab_len_y, 0.0, 90.0, width=1.2, depth=0.9, height=thk + 2.0),
    ]
    for n in notches:
        gauge = gauge.cut(n)

    solids = gauge.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for plan_silhouette_gauge, got {len(solids)}")
    return solids[0]


def _place_on_bed(solid: cq.Solid, x0: float, y0: float) -> cq.Solid:
    """Translate solid so its bbox min is at (x0, y0, 0.0)."""
    bb = solid.BoundingBox()
    return solid.translate((x0 - bb.xmin, y0 - bb.ymin, -bb.zmin))


def build_plate(
    tip: cq.Solid,
    medial_gauge: cq.Solid,
    plan_gauge: cq.Solid,
    gap: float = SPEC["plate_gap_mm"],
) -> tuple[cq.Compound, dict[str, tuple[float, float, float]]]:
    """Arrange all 3 parts on a compact Kobra X plate with >= gap mm XY spacing."""
    t_p = _place_on_bed(tip, 0.0, 0.0)
    bb_t = t_p.BoundingBox()

    m_p = _place_on_bed(medial_gauge, bb_t.xmax + gap, 0.0)
    bb_m = m_p.BoundingBox()

    p_p = _place_on_bed(plan_gauge, bb_m.xmax + gap, 0.0)
    bb_p = p_p.BoundingBox()

    # Center the tip vertically in Y relative to the gauges for tidy plate layout
    y_center_target = 0.5 * max(bb_m.ymax, bb_p.ymax)
    t_p = t_p.translate((0.0, y_center_target - 0.5 * bb_t.ymax, 0.0))

    comp = cq.Compound.makeCompound([t_p, m_p, p_p])
    placements = {
        "tip_positive": (t_p.BoundingBox().xmin, t_p.BoundingBox().ymin, t_p.BoundingBox().zmin),
        "medial_silhouette_gauge": (m_p.BoundingBox().xmin, m_p.BoundingBox().ymin, m_p.BoundingBox().zmin),
        "plan_silhouette_gauge": (p_p.BoundingBox().xmin, p_p.BoundingBox().ymin, p_p.BoundingBox().zmin),
    }
    return comp, placements


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def export_part(shape: cq.Shape, out_dir: Path, name: str) -> dict[str, Any]:
    """Export STEP and fine watertight STL for a single part or compound."""
    step_path = out_dir / f"{name}.step"
    stl_path = out_dir / f"{name}.stl"
    cq.exporters.export(shape, str(step_path), exportType="STEP")
    cq.exporters.export(
        shape,
        str(stl_path),
        exportType="STL",
        tolerance=SPEC["stl_tolerance_mm"],
        angularTolerance=SPEC["stl_angular_tolerance_rad"],
    )
    bb = shape.BoundingBox()
    valid = BRepCheck_Analyzer(shape.wrapped).IsValid()
    return {
        "name": name,
        "brep_valid": bool(valid),
        "bbox_mm": [round(bb.xlen, 3), round(bb.ylen, 3), round(bb.zlen, 3)],
        "volume_mm3": round(float(shape.Volume()), 2),
        "step": {"file": step_path.name, "bytes": step_path.stat().st_size, "sha256": sha256_file(step_path)},
        "stl": {"file": stl_path.name, "bytes": stl_path.stat().st_size, "sha256": sha256_file(stl_path)},
    }


def build_all(ref_path: Path, out_dir: Path) -> dict[str, Any]:
    """Build and export all CAD parts to out_dir."""
    ref = load_reference(ref_path)
    out_dir.mkdir(parents=True, exist_ok=True)

    tip = build_tip_positive(ref)
    medial_gauge = build_medial_silhouette_gauge(ref)
    plan_gauge = build_plan_silhouette_gauge(ref)
    plate, placements = build_plate(tip, medial_gauge, plan_gauge)

    parts = {
        "tip_positive": export_part(_place_on_bed(tip, 0.0, 0.0), out_dir, "tip_positive"),
        "medial_silhouette_gauge": export_part(_place_on_bed(medial_gauge, 0.0, 0.0), out_dir, "medial_silhouette_gauge"),
        "plan_silhouette_gauge": export_part(_place_on_bed(plan_gauge, 0.0, 0.0), out_dir, "plan_silhouette_gauge"),
        "plate": export_part(plate, out_dir, "plate"),
    }
    summary = {
        "spec": SPEC,
        "reference_schema": ref["schema"],
        "reference_sha256": sha256_file(ref_path),
        "plate_placements_mm": {k: [round(v, 3) for v in pos] for k, pos in placements.items()},
        "parts": parts,
    }
    (out_dir / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", help="Path to approved_curves.json or its containing directory")
    parser.add_argument(
        "--out",
        default=str(Path(__file__).resolve().parent / "exports"),
        help="Output directory for STEP/STL artifacts (default: ./exports)",
    )
    args = parser.parse_args()
    ref_path = resolve_reference_path(args.reference)
    summary = build_all(ref_path, Path(args.out))
    for name, info in summary["parts"].items():
        print(
            f"{name:24s} valid={info['brep_valid']} bbox={info['bbox_mm']} "
            f"vol={info['volume_mm3']:.1f} mm3"
        )


if __name__ == "__main__":
    main()
