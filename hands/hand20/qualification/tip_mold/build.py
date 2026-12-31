"""Removable fingertip sleeve split-mold + unpowered tip44 mandrel prototype kit.

Unvalidated passive process demo for trial-forming a thin flexible sleeve/cap at
1:1 full size over an unpowered version of the actual printed middle tip44 core.
Strictly reuses:
  - Frozen approved outer contour (hands/hand20/verification/fingertips/data/approved_curves.json)
  - Actual drive-local middle tip44 hard core (slim.tipshape.finger_tip_form(26.187))

Parts exported in print-ready Kobra X orientation (0.40 mm nozzle, PETG, zero supports):
  1. tip44_mandrel   Unpowered solid tip44 core (no screw holes or tongue pocket -> zero
                     elastomer lock-in) with keyed 6-DOF registration shank & standing base.
  2. mold_half_pos   +X split mold half (cavity UP, flat outer back on bed) with 4 tapered
                     alignment cones, bottom-up pour gate, apex riser vent, dorsal bleeder.
  3. mold_half_neg   -X split mold half (cavity UP, flat outer back on bed) with 4 matching
                     +0.15 mm clearance alignment sockets and mirrored channels.
  4. plate           Grouped compact trial plate (8.0 mm XY gaps, bed clear at z_bed=0).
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
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.GeomAPI import GeomAPI_Interpolate
from OCP.gp import gp_Pnt
from OCP.TColgp import TColgp_HArray1OfPnt
from scipy.interpolate import PchipInterpolator

# Ensure hands/hand20 is importable regardless of cwd
HAND20_ROOT = Path(__file__).resolve().parents[2]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

from slim.tipshape import FINGER_TIP_START, finger_tip_form  # noqa: E402
from verification.fingertips.approved import DATA_DIR, load_approved  # noqa: E402

# ---- Kit Manufacturing & Mold Parameters (mm) ------------------------------
SPEC: dict[str, Any] = {
    "kit_id": "hand20_slim_s02_tip_mold_cast57",
    "status": "unvalidated_passive_process_demo",
    "printer": "Anycubic Kobra X",
    "nozzle_mm": 0.40,
    "layer_height_recommended_mm": 0.12,
    "layer_height_range_mm": [0.12, 0.16],
    "first_layer_mm": 0.20,
    "material": "PETG",
    "L3_mm": 26.187,
    "sleeve_y_start_mm": FINGER_TIP_START,  # 12.30 mm
    "mold_half_thickness_x_mm": 16.0,       # total closed X = 32.0 mm
    "mold_y_range_mm": [0.0, 34.0],         # 34.0 mm tall
    "mold_z_range_mm": [-18.8, 18.2],       # 37.0 mm deep (>= 1.40 mm solid PETG wall everywhere)
    "mandrel_base_y_mm": 4.0,
    "mandrel_base_half_x_mm": 11.0,
    "mandrel_base_half_z_mm": 9.0,
    "mandrel_shank_half_x_mm": 7.2,
    "mandrel_shank_z_range_mm": [-6.4, 6.0],
    "mandrel_dorsal_key_chamfer_mm": 2.0,
    "mandrel_radial_clearance_mm": 0.15,    # snug slip fit to preserve 0.811 mm palmar corner budget
    "mandrel_axial_clearance_mm": 0.15,     # 0.15 mm axial shoulder relief for 0.40 mm nozzle PETG
    "cone_base_r_mm": 2.4,
    "cone_top_r_mm": 1.2,
    "cone_height_mm": 2.0,
    "cone_radial_clearance_mm": 0.20,       # 0.20 mm radial + 0.35 mm mouth chamfer prevents base-seam bind
    "cone_depth_clearance_mm": 0.40,
    "cone_mouth_chamfer_mm": 0.35,
    "cone_positions_yz_mm": [
        [9.2, 13.4],
        [9.0, -14.0],
        [30.0, 14.2],
        [29.5, -3.5],
    ],
    "clamp_hole_r_mm": 1.7,  # Ø3.4 mm for optional M3 bolts (or use rubber bands / clamps)
    "clamp_positions_yz_mm": [
        [3.2, 14.2],
        [3.2, -15.0],
        [23.0, 14.2],
        [18.5, -15.2],
    ],
    "pour_channel_r_mm": 1.5,   # Ø3.0 mm bottom-up side feed channel on x=0 parting face
    "pour_gate_r_mm": 1.3,      # Ø2.6 mm entry into palmar rim y=12.8
    "pour_cup_r_mm": 3.0,       # Ø6.0 mm top syringe/pour cup at y=34.0
    "pour_channel_z_mm": -10.0,
    "apex_vent_r_mm": 0.85,     # Ø1.7 mm vertical riser vent from apex (26.187, +4.0)
    "dorsal_vent_r_mm": 0.65,   # 1.3 mm closed planar dorsal-rim bleeder vent
    "dorsal_vent_z_mm": 9.5,
    "elephant_foot_chamfer_mm": 0.35,
    "sec_exp_dorsal": 2.18,
    "sec_exp_palmar": 2.05,
    "plate_gap_mm": 8.0,
    "stl_tolerance_mm": 0.015,
    "stl_angular_tolerance_rad": 0.05,
}


def load_frozen_curves() -> dict[str, Any]:
    """Load and SHA-256 verify the built-in frozen approved_curves.json."""
    load_approved(verify_digest=True)
    return json.loads((DATA_DIR / "approved_curves.json").read_text(encoding="utf-8"))


def _eval_outer_arrays(ref: dict[str, Any]):
    """Exact continuous evaluator matching frozen approved_curves.json control stations."""
    l3 = float(ref["constants"]["L3_mm"])
    apex_z = float(ref["constants"]["outer_apex_mm"][1])
    cs = ref["control_stations"]
    om, pw = cs["outer_medial"], cs["plan_half_width"]

    st_y = np.asarray(om["y_mm"], dtype=float)
    hi = np.asarray(om["z_dorsal_mm"], dtype=float)
    lo = np.asarray(om["z_palmar_mm"], dtype=float)
    su = st_y / l3
    root = np.sqrt(1.0 - su[:-1])
    mid_s = 0.5 * (hi + lo)
    dz_s = np.r_[
        0.5 * (hi - lo)[:-1] / root,
        0.5 * (hi[-2] - lo[-2]) / np.sqrt(1.0 - su[-2]) * float(om["tip_factor"]),
    ]
    p_mid = PchipInterpolator(su, mid_s)
    p_dz = PchipInterpolator(su, dz_s)

    py = np.asarray(pw["y_mm"], dtype=float)
    phw = np.asarray(pw["half_width_mm"], dtype=float)
    psu = py / l3
    prt = np.sqrt(1.0 - psu[:-1])
    dx_s = np.r_[phw[:-1] / prt, phw[-2] / np.sqrt(1.0 - psu[-2]) * float(pw["tip_factor"])]
    p_hw = PchipInterpolator(psu, dx_s)

    def eval_station(y_mm: np.ndarray | float):
        y = np.asarray(y_mm, dtype=float)
        u = np.clip(y / l3, 0.0, 1.0)
        sq = np.sqrt(np.maximum(0.0, 1.0 - u))
        mid = p_mid(u)
        dz = p_dz(u) * sq
        hw = p_hw(u) * sq
        return mid + dz, mid - dz, hw

    return eval_station, l3, apex_z


def _superellipse_points(y_mm: float, zd: float, zp: float, hw: float, n_pts: int = 72) -> list[tuple[float, float, float]]:
    zc = 0.5 * (zd + zp)
    dz = 0.5 * (zd - zp)
    phi = np.linspace(0.0, 2.0 * np.pi, n_pts, endpoint=False)
    c, s = np.cos(phi), np.sin(phi)
    exp = np.where(s > 0.0, SPEC["sec_exp_dorsal"], SPEC["sec_exp_palmar"])
    xs = hw * np.sign(c) * (np.abs(c) ** (2.0 / exp))
    zs = zc + dz * np.sign(s) * (np.abs(s) ** (2.0 / exp))
    return [(float(x), float(y_mm), float(z)) for x, z in zip(xs, zs)]


def _periodic_wire(pts: list[tuple[float, float, float]]):
    harr = TColgp_HArray1OfPnt(1, len(pts))
    for i, (x, y, z) in enumerate(pts, start=1):
        harr.SetValue(i, gp_Pnt(x, y, z))
    interp = GeomAPI_Interpolate(harr, True, 1e-4)
    interp.Perform()
    if not interp.IsDone():
        raise RuntimeError("GeomAPI_Interpolate failed")
    return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(interp.Curve()).Edge()).Wire()


def build_outer_sleeve_cavity_anatomical(ref: dict[str, Any]) -> cq.Solid:
    """Build exact frozen outer sleeve solid from y=12.30 to y=26.187 in anatomical frame."""
    eval_station, l3, _ = _eval_outer_arrays(ref)
    y_start = SPEC["sleeve_y_start_mm"]
    s_start = math.sqrt(max(0.0, 1.0 - y_start / l3))

    s_vals = np.r_[
        np.linspace(s_start, 0.35, 16, endpoint=False),
        np.linspace(0.35, 0.06, 18, endpoint=False),
        np.array([0.045, 0.030, 0.015, 0.006]),
    ]
    y_stations = l3 * (1.0 - s_vals ** 2)
    y_stations[0] = y_start

    loft = BRepOffsetAPI_ThruSections(True, False, 1e-4)
    loft.CheckCompatibility(True)
    for y_mm in y_stations:
        zd, zp, hw = eval_station(float(y_mm))
        loft.AddWire(_periodic_wire(_superellipse_points(float(y_mm), float(zd), float(zp), float(hw), n_pts=72)))
    loft.Build()
    if not loft.IsDone():
        raise RuntimeError("Outer sleeve cavity loft failed")
    return cq.Solid(loft.Shape())


def _shank_profile_2d(hx: float, z0: float, z1: float, d_chamf: float) -> list[tuple[float, float]]:
    """Asymmetric keyed rectangle in XZ: +Z dorsal corners have 2.0 mm chamfer; -Z palmar have 0.6 mm."""
    p_chamf = 0.6
    return [
        (-hx + p_chamf, z0),
        (hx - p_chamf, z0),
        (hx, z0 + p_chamf),
        (hx, z1 - d_chamf),
        (hx - d_chamf, z1),
        (-hx + d_chamf, z1),
        (-hx, z1 - d_chamf),
        (-hx, z0 + p_chamf),
    ]


def _extrude_xz_along_y(pts_xz: list[tuple[float, float]], y0: float, y1: float) -> cq.Solid:
    """Extrude an XZ polygon along +Y from y0 to y1 (anatomical frame)."""
    # In CadQuery, Workplane('XZ') has normal = -Y, so extrude(-(y1 - y0)) goes along +Y!
    # Verify explicitly via BoundingBox to avoid sign mistakes.
    wp = cq.Workplane("XZ", origin=(0.0, y0, 0.0)).polyline(pts_xz).close().extrude(-(y1 - y0)).val()
    bb = wp.BoundingBox()
    if bb.ymax < y1 - 0.1:
        wp = cq.Workplane("XZ", origin=(0.0, y0, 0.0)).polyline(pts_xz).close().extrude(y1 - y0).val()
    return wp


def build_mandrel_anatomical(clearance: float = 0.0, axial_clr: float = 0.0) -> cq.Solid:
    """Build unpowered solid tip44 mandrel (clearance=0) or its mold register cavity (clearance>0).

    When clearance==0:
      - y in [12.30, 24.187]: exact slim.tipshape.finger_tip_form(26.187) (no screw holes / pocket)
      - y in [4.00, 12.30]:   keyed registration shank (dorsal +Z 2.0 mm polarization chamfers)
      - y in [0.00, 4.00]:    flat extraction/standing base with 0.35 mm bottom elephant-foot chamfer
    When clearance>0 (for cutting into mold halves):
      - Returns only the registration socket (y in [-1.0, 12.30]) expanded radially by `clearance`
        and axially at the y=4.00 shoulder by `axial_clr` so the mandrel registers cleanly.
    """
    y_base = SPEC["mandrel_base_y_mm"]
    y_tip = SPEC["sleeve_y_start_mm"]
    bhx = SPEC["mandrel_base_half_x_mm"] + clearance
    bhz = SPEC["mandrel_base_half_z_mm"] + clearance
    shx = SPEC["mandrel_shank_half_x_mm"] + clearance
    sz0 = SPEC["mandrel_shank_z_range_mm"][0] - clearance
    sz1 = SPEC["mandrel_shank_z_range_mm"][1] + clearance
    d_ch = SPEC["mandrel_dorsal_key_chamfer_mm"]

    base_pts = _shank_profile_2d(bhx, -bhz, bhz, 1.2)
    shank_pts = _shank_profile_2d(shx, sz0, sz1, d_ch)

    if clearance > 0.0:
        # Mold registration socket only (y <= 12.30); extends to y=-1.0 for clean open face cut
        base_sock = _extrude_xz_along_y(base_pts, -1.0, y_base + axial_clr)
        shank_sock = _extrude_xz_along_y(shank_pts, y_base, y_tip + 0.05)
        return base_sock.fuse(shank_sock).clean()

    # Actual printable unpowered mandrel
    tip44_core = finger_tip_form(SPEC["L3_mm"])
    # Overlap shank slightly (+0.3 mm into y=12.30) to guarantee manifold fuse with tip44_core
    base = _extrude_xz_along_y(base_pts, 0.0, y_base)
    shank = _extrude_xz_along_y(shank_pts, y_base - 0.1, y_tip + 0.30)
    # Trim shank at y=12.30? No, shank (7.2 x 6.4/6.0) is slightly wider than tip44_core at y=12.30
    # (6.965 x 6.2/5.6), so trim shank cleanly at y=12.30 and overlap inside tip44_core by a smaller inner boss!
    shank = _extrude_xz_along_y(shank_pts, y_base - 0.1, y_tip)
    inner_bridge = _extrude_xz_along_y(_shank_profile_2d(5.8, -5.0, 4.6, 1.5), y_tip - 0.5, y_tip + 1.0)
    mandrel = base.fuse(shank).fuse(inner_bridge).fuse(tip44_core).clean()
    # Elephant-foot chamfer (0.35 mm) around flat y=0 base perimeter
    mandrel = cq.Workplane(obj=mandrel).faces("<Y").edges().chamfer(SPEC["elephant_foot_chamfer_mm"]).val()
    solids = mandrel.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for tip44_mandrel, got {len(solids)}")
    return solids[0]


def _make_capsule_channel(p0: tuple[float, float, float], p1: tuple[float, float, float], radius: float) -> cq.Solid:
    """Create a cylinder with hemispherical end-caps between p0 and p1 for smooth fluid channels."""
    v = np.array(p1, dtype=float) - np.array(p0, dtype=float)
    length = float(np.linalg.norm(v))
    if length < 1e-6:
        return cq.Solid.makeSphere(radius, cq.Vector(*p0))
    d = cq.Vector(*(v / length))
    cyl = cq.Solid.makeCylinder(radius, length, cq.Vector(*p0), d)
    s0 = cq.Solid.makeSphere(radius, cq.Vector(*p0))
    s1 = cq.Solid.makeSphere(radius, cq.Vector(*p1))
    return cyl.fuse(s0).fuse(s1).clean()


def build_mold_halves_anatomical(ref: dict[str, Any]) -> tuple[cq.Solid, cq.Solid]:
    """Build registered +X and -X split mold halves in assembled anatomical coordinates."""
    hx = SPEC["mold_half_thickness_x_mm"]
    y0, y1 = SPEC["mold_y_range_mm"]
    z0, z1 = SPEC["mold_z_range_mm"]
    l3 = float(ref["constants"]["L3_mm"])
    apex_z = float(ref["constants"]["outer_apex_mm"][1])

    outer_cav = build_outer_sleeve_cavity_anatomical(ref)
    mandrel_sock = build_mandrel_anatomical(
        clearance=SPEC["mandrel_radial_clearance_mm"],
        axial_clr=SPEC["mandrel_axial_clearance_mm"],
    )

    # ---- Fluid channels on the x=0 parting plane ----
    zp_ch = SPEC["pour_channel_z_mm"]
    r_ch = SPEC["pour_channel_r_mm"]
    r_gate = SPEC["pour_gate_r_mm"]
    r_cup = SPEC["pour_cup_r_mm"]

    # Bottom-up side pour channel: top funnel at (0, y1, zp_ch) down to (0, 12.8, zp_ch),
    # then short horizontal gate into palmar rim of sleeve cavity at (0, 13.0, -7.8).
    pour_vert = _make_capsule_channel((0.0, 12.8, zp_ch), (0.0, y1 + 1.0, zp_ch), r_ch)
    pour_cup = cq.Solid.makeCone(r_ch, r_cup, 4.5, cq.Vector(0.0, y1 - 4.0, zp_ch), cq.Vector(0, 1, 0))
    pour_gate = _make_capsule_channel((0.0, 12.8, zp_ch), (0.0, 13.1, -7.6), r_gate)

    # Distal apex vertical air riser vent: exact apex (0, L3, +4.0) straight UP to y1
    apex_vent = _make_capsule_channel((0.0, l3 - 0.3, apex_z), (0.0, y1 + 1.0, apex_z), SPEC["apex_vent_r_mm"])

    # Secondary dorsal-rim bleeder vent: planar 45-deg diamond channel (0.65 mm half-width -> 1.3 mm closed)
    # exiting radially at proximal rim (12.8, 7.5) -> (13.3, dv_z) -> (35.0, dv_z) so Panel A (y >= 14) is untouched.
    dv_r = SPEC["dorsal_vent_r_mm"]
    dv_z = SPEC["dorsal_vent_z_mm"]
    dv_pts = [
        (12.6, 7.5 - dv_r),
        (13.3 + dv_r, dv_z - dv_r),
        (y1 + 1.0, dv_z - dv_r),
        (y1 + 1.0, dv_z + dv_r),
        (13.3 - dv_r, dv_z + dv_r),
        (12.6, 7.5 + dv_r),
    ]
    dorsal_vent = (
        cq.Workplane("YZ", origin=(-dv_r, 0.0, 0.0))
        .polyline(dv_pts)
        .close()
        .extrude(2.0 * dv_r)
        .val()
    )

    # Combine all internal cavity & channel cuts
    internal_cut = (
        outer_cav
        .fuse(mandrel_sock)
        .fuse(pour_vert)
        .fuse(pour_cup)
        .fuse(pour_gate)
        .fuse(apex_vent)
        .fuse(dorsal_vent)
        .clean()
    )

    # 4 clamping bolt through-holes (Ø3.4 mm along X)
    clamp_cuts = [
        cq.Solid.makeCylinder(
            SPEC["clamp_hole_r_mm"], 2.0 * hx + 4.0,
            cq.Vector(-hx - 2.0, cy, cz), cq.Vector(1, 0, 0),
        )
        for cy, cz in SPEC["clamp_positions_yz_mm"]
    ]

    # Build +X half block (x in [0, +hx]) and -X half block (x in [-hx, 0])
    # Slightly chamfer outer long edges (1.0 mm) for comfortable bench handling
    blk_pos = cq.Solid.makeBox(hx, y1 - y0, z1 - z0, cq.Vector(0.0, y0, z0))
    blk_neg = cq.Solid.makeBox(hx, y1 - y0, z1 - z0, cq.Vector(-hx, y0, z0))

    # Tapered registration cones on x=0 parting face:
    # Bosses protrude from +X half into -X direction (-1, 0, 0); matching sockets cut into -X half
    # with +0.20 mm radial clearance, +0.40 mm depth clearance, and a 0.35 mm x 45 deg mouth lead-in
    # chamfer so 0.40 mm nozzle PETG top-layer seams never prevent flush x=0 seating.
    r_b = SPEC["cone_base_r_mm"]
    r_t = SPEC["cone_top_r_mm"]
    h_c = SPEC["cone_height_mm"]
    c_r = SPEC["cone_radial_clearance_mm"]
    c_d = SPEC["cone_depth_clearance_mm"]
    c_m = SPEC["cone_mouth_chamfer_mm"]

    for cy, cz in SPEC["cone_positions_yz_mm"]:
        boss = cq.Solid.makeCone(r_b, r_t, h_c, cq.Vector(0.0, cy, cz), cq.Vector(-1, 0, 0))
        blk_pos = blk_pos.fuse(boss)
        slope = (r_b - r_t) / h_c
        h_sock = h_c + c_d
        r_b_sock = r_b + c_r
        r_t_sock = max(0.4, r_b_sock - slope * h_sock)
        sock = cq.Solid.makeCone(r_b_sock, r_t_sock, h_sock, cq.Vector(0.05, cy, cz), cq.Vector(-1, 0, 0))
        mouth = cq.Solid.makeCone(r_b_sock + c_m, r_b_sock, c_m + 0.05, cq.Vector(0.05, cy, cz), cq.Vector(-1, 0, 0))
        blk_neg = blk_neg.cut(sock).cut(mouth)

    half_pos = blk_pos.cut(internal_cut)
    half_neg = blk_neg.cut(internal_cut)
    for cc in clamp_cuts:
        half_pos = half_pos.cut(cc)
        half_neg = half_neg.cut(cc)

    half_pos = half_pos.clean()
    half_neg = half_neg.clean()

    for lbl, sh in (("mold_half_pos", half_pos), ("mold_half_neg", half_neg)):
        if len(sh.Solids()) != 1:
            raise RuntimeError(f"Expected 1 solid for {lbl}, got {len(sh.Solids())}")
    return half_pos.Solids()[0], half_neg.Solids()[0]


def to_print_mandrel(solid: cq.Solid) -> cq.Solid:
    """Right-handed rotation: anatomical (x, y, z) -> (-x, z, y) so flat y=0 base sits on z_bed=0."""
    return solid.rotate((0, 0, 0), (1, 0, 0), 90).rotate((0, 0, 0), (0, 0, 1), 180)


def to_print_mold_pos(solid: cq.Solid) -> cq.Solid:
    """Rotate +X half so outer back x=+16 lies flat on z_bed=0 and parting face x=0 faces UP (+z_bed).

    Rotation +90 deg about Y maps (x, y, z) -> (z, y, -x): x=+16 -> z_bed=-16 (bottom), x=0 -> z_bed=0 (top).
    """
    return solid.rotate((0, 0, 0), (0, 1, 0), 90)


def to_print_mold_neg(solid: cq.Solid) -> cq.Solid:
    """Rotate -X half so outer back x=-16 lies flat on z_bed=0 and parting face x=0 faces UP (+z_bed).

    Rotation -90 deg about Y maps (x, y, z) -> (-z, y, x): x=-16 -> z_bed=-16 (bottom), x=0 -> z_bed=0 (top).
    """
    return solid.rotate((0, 0, 0), (0, 1, 0), -90)


def _place_on_bed(solid: cq.Solid, x0: float, y0: float) -> cq.Solid:
    bb = solid.BoundingBox()
    return solid.translate((x0 - bb.xmin, y0 - bb.ymin, -bb.zmin))


def build_plate(
    mandrel_p: cq.Solid,
    pos_p: cq.Solid,
    neg_p: cq.Solid,
    gap: float = SPEC["plate_gap_mm"],
) -> tuple[cq.Compound, dict[str, list[float]]]:
    """Arrange all 3 parts on a compact bed-clear Kobra X trial plate."""
    m = _place_on_bed(mandrel_p, 0.0, 0.0)
    bb_m = m.BoundingBox()

    p = _place_on_bed(pos_p, bb_m.xmax + gap, 0.0)
    bb_p = p.BoundingBox()

    n = _place_on_bed(neg_p, bb_p.xmax + gap, 0.0)
    bb_n = n.BoundingBox()

    # Center mandrel vertically in Y relative to the mold halves
    y_mid = 0.5 * max(bb_p.ymax, bb_n.ymax)
    m = m.translate((0.0, y_mid - 0.5 * bb_m.ymax, 0.0))

    comp = cq.Compound.makeCompound([m, p, n])
    placements = {
        "tip44_mandrel": [round(m.BoundingBox().xmin, 3), round(m.BoundingBox().ymin, 3), 0.0],
        "mold_half_pos": [round(p.BoundingBox().xmin, 3), round(p.BoundingBox().ymin, 3), 0.0],
        "mold_half_neg": [round(n.BoundingBox().xmin, 3), round(n.BoundingBox().ymin, 3), 0.0],
    }
    return comp, placements


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def export_part(shape: cq.Shape, out_dir: Path, name: str) -> dict[str, Any]:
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


def build_all(out_dir: Path) -> dict[str, Any]:
    """Build and export all split-mold + mandrel STEP/STL artifacts to out_dir."""
    ref = load_frozen_curves()
    out_dir.mkdir(parents=True, exist_ok=True)

    mandrel_anat = build_mandrel_anatomical(clearance=0.0)
    pos_anat, neg_anat = build_mold_halves_anatomical(ref)

    mandrel_p = _place_on_bed(to_print_mandrel(mandrel_anat), 0.0, 0.0)
    pos_p = _place_on_bed(to_print_mold_pos(pos_anat), 0.0, 0.0)
    neg_p = _place_on_bed(to_print_mold_neg(neg_anat), 0.0, 0.0)
    plate, placements = build_plate(mandrel_p, pos_p, neg_p)

    parts = {
        "tip44_mandrel": export_part(mandrel_p, out_dir, "tip44_mandrel"),
        "mold_half_pos": export_part(pos_p, out_dir, "mold_half_pos"),
        "mold_half_neg": export_part(neg_p, out_dir, "mold_half_neg"),
        "plate": export_part(plate, out_dir, "plate"),
    }
    summary = {
        "spec": SPEC,
        "reference_schema": ref["schema"],
        "reference_sha256": sha256_file(DATA_DIR / "approved_curves.json"),
        "plate_placements_mm": placements,
        "parts": parts,
    }
    (out_dir / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out",
        default=str(Path(__file__).resolve().parent / "exports"),
        help="Output directory for STEP/STL artifacts (default: ./exports)",
    )
    args = parser.parse_args()
    summary = build_all(Path(args.out))
    for name, info in summary["parts"].items():
        print(
            f"{name:20s} valid={info['brep_valid']} bbox={info['bbox_mm']} "
            f"vol={info['volume_mm3']:.1f} mm3"
        )


if __name__ == "__main__":
    main()
