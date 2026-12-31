"""HISTORICAL PRE-C (p58 26.187 mm) parameterized seated finger-sleeve split-mold specimen kit.

For live Option-C production cups (28.110 / 29.687 / 27.607 / 25.455 mm, _mouth(slope)),
use qualification/production_tip/ instead. This module is retained solely as the clearly
distinguished historical pre-C (cast173) solid-core geometry specimen reference and fails
closed if invoked on Option-C lengths.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
import shutil
import sys
from pathlib import Path
from typing import Any

import cadquery as cq
from OCP.BRepCheck import BRepCheck_Analyzer

HAND20_ROOT = Path(__file__).resolve().parents[2]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

TIP_MOLD_DIR = Path(__file__).resolve().parent.parent / "tip_mold"

FINGER_DIGITS: tuple[str, ...] = ("index", "middle", "ring", "little")


def _load_sibling_module(mod_name: str, file_path: Path):
    spec = importlib.util.spec_from_file_location(mod_name, str(file_path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


cast57_build = _load_sibling_module("hand20_tip_mold_build", TIP_MOLD_DIR / "build.py")

import numpy as np  # noqa: E402
from slim.links import TONGUE_Z, _tip, _tip_sizes  # noqa: E402
from slim.mechanical_digits import (  # noqa: E402
    CUTICLE_FLAT_MM,
    NAIL_EDGE_BLUNT_MM,
    NAIL_GAP,
    NAIL_RECESS_Y_MM,
    NAIL_RECESS_Z_MM,
    SEAT_FLOOR_MIN_MM,
    TAPE,
    largest,
)
from slim.tipshape import distal_tongue, finger_tip_form  # noqa: E402
from verification.fingertips.approved import DATA_DIR, load_approved  # noqa: E402

SPEC: dict[str, Any] = {
    **cast57_build.SPEC,
    "kit_id": "hand20_slim_s02_seated_mold_110",
    "collection_kit_id": "hand20_slim_s02_seated_mold_p58_4finger",
    "era": "historical_pre_c_p58_26p187mm",
    "superseded_for_option_c_by": "qualification/production_tip/",
    "status": "unvalidated_passive_process_demo",
    "seat_authority": "historical pre-C p58 solid-core specimen (34 mm block); see qualification/production_tip/ for live Option C",
    "supported_digits": list(FINGER_DIGITS),
    "sleeve_y_start_mm": 8.77,
    "mandrel_shank_y_range_mm": [4.0, 8.70],
    "nail_tape_bond_line_mm": TAPE,
    "nail_side_gap_mm": NAIL_GAP,
    "nail_recess_z_mm": NAIL_RECESS_Z_MM,
    "nail_recess_y_mm": NAIL_RECESS_Y_MM,
    "seat_floor_min_mm": SEAT_FLOOR_MIN_MM,
    "required_min_floor_mm": 0.50,
    "nail_edge_blunt_mm": NAIL_EDGE_BLUNT_MM,
    "cuticle_flat_mm": CUTICLE_FLAT_MM,
    "nail_skirt_floor_z_mm": 4.50,
    "little_nail_skirt_floor_z_mm": 4.20,
    "dorsal_vent_z_mm": 9.5,
    "nail_print_note": "Print nail_<digit>_on_edge with 3 mm brim (cuticle down on-edge); mold & mandrel need no brim or supports.",
}


def part_names_for_digit(digit: str) -> dict[str, str]:
    """Canonical export stems for a finger digit (preserves exact legacy names for middle)."""
    if digit not in FINGER_DIGITS:
        raise ValueError(f"Unsupported finger digit {digit!r}; expected one of {FINGER_DIGITS}")
    mandrel_name = "tip44_crescent_mandrel" if digit == "middle" else f"{digit}_crescent_mandrel"
    return {
        "mandrel": mandrel_name,
        "mold_pos": "seated_mold_half_pos",
        "mold_neg": "seated_mold_half_neg",
        "nail": f"nail_{digit}_on_edge",
        "plate": "plate",
        "sleeve_ref": "seated_sleeve_nominal_ref",
    }


_OVERLAY_CACHE: dict[str, Any] = {}


def load_digits_module(overlay_path: Path | None = None):
    """Return slim.mechanical_digits or an isolated in-process overlay (never mutates repo)."""
    import slim.mechanical_digits as base_md
    if overlay_path is None:
        return base_md
    key = str(Path(overlay_path).resolve())
    if key in _OVERLAY_CACHE:
        return _OVERLAY_CACHE[key]
    mod_name = "slim._mechanical_digits_overlay"
    spec = importlib.util.spec_from_file_location(mod_name, key)
    mod = importlib.util.module_from_spec(spec)
    mod.__package__ = "slim"
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    _OVERLAY_CACHE[key] = mod
    return mod


def derive_digit_adopted_plate(digit: str = "middle", digits_overlay: Path | None = None) -> dict[str, Any]:
    """Derive exact drive-local p58 Plate cup, outer+seat cavity, nail, hard core, and metal tongue."""
    if digit not in FINGER_DIGITS:
        raise ValueError(f"Unsupported finger digit {digit!r}; expected one of {FINGER_DIGITS}")
    md = load_digits_module(digits_overlay)
    joint = f"{digit}_dip"
    length = float(md.lengths(digit)[2])
    if length > 26.5 or not hasattr(md, "_palmar_wedge"):
        raise RuntimeError(
            f"qualification/seated_tip/ is historical pre-C (34 mm block, p58 L3<=26.2 mm) specimen tooling "
            f"and cannot build live Option-C {digit} (L3={length:.3f} mm). "
            f"Use qualification/production_tip/ for live Option-C production cups."
        )
    frame = md.drive_frame(joint)
    inv_f = np.linalg.inv(frame)

    # Exact cup & nail directly from md.tip_parts (zero drift!)
    parts = {p.name: md.place(p.shape, inv_f) for p in md.tip_parts(joint)}
    cup_actual = parts[f"plate_{joint}_cup"]
    nail_actual = parts[f"plate_{joint}_nail"]

    # Outer shell minus crescent mouth, palmar wedge, and nail seat (exact mold outer cavity!)
    outer = md._tip_loft(digit, length, y0=md.TIP_Y0)
    nd_b = md.NAIL_SHOULDER_ND_BUMP.get(digit, 0.0) if hasattr(md, "NAIL_SHOULDER_ND_BUMP") else 0.0
    nail_outer = (
        md._tip_loft(digit, length, z_shift=md._NAIL_PROUD, y0=md.TIP_Y0, nd_bump=nd_b)
        if nd_b > 0.0
        else outer.translate((0.0, 0.0, md._NAIL_PROUD))
    )
    nail_under = nail_outer.translate((0.0, -md.NAIL_RECESS_Y_MM, -md.NAIL_RECESS_Z_MM))
    w_frac, y_cuticle, y_reveal, lean, w_sc, z_sc = md._NAIL_SPEC[digit]
    y_tip = length - y_reveal
    z_skirt = SPEC["little_nail_skirt_floor_z_mm"] if digit == "little" else SPEC["nail_skirt_floor_z_mm"]

    def side(y: float, t: float) -> float:
        y_m = min(length, y + y_reveal * t ** 3)
        return md._pchip_hw(md._PLAN_Y_MID, md._PLAN_HW_MID, md._map_y_to_middle(y_m, length), 0.92) * w_sc

    # Live adopted 5795a09b (fillet169) architecture: asymmetric nail_side + _core_guard + drafted crown_block
    y_mid = 0.5 * (y_cuticle + y_tip)
    x0_vis, x1_vis, *_ = md._tip_outer_section(digit, length, y_mid, inset=0.0)
    visible_dorsal_w, cx_nail = x1_vis - x0_vis, 0.5 * (x0_vis + x1_vis)
    left, right = (
        md.nail_side(y_cuticle, y_tip, side, y_mid, f * 0.5 * visible_dorsal_w)
        for f in md.NAIL_SIDE_FRAC[digit]
    )

    def crown_block(rim: float) -> cq.Shape:
        def slim_fn(hfn, by: float):
            return lambda y: max(0.0, hfn(y) - by * min(1.0, hfn(y) / 3.0))
        draft = math.tan(math.radians(2.5))
        return md.loft([
            md.nail_wire(cx_nail, y_cuticle, y_tip, slim_fn(right, rim + (z - 5.0) * draft), z, slim_fn(left, rim + (z - 5.0) * draft))
            for z in (0.0, 14.0)
        ], ruled=True)

    def grown(by: float):
        def out_fn(hfn):
            return lambda y: hfn(min(y_tip - 1e-3, max(y_cuticle + 1e-3, y))) + by if y_cuticle - by < y < y_tip + by else 0.0
        return md.nail_outline(cx_nail, y_cuticle - by, y_tip + by, out_fn(right), 0.0, 14.0, out_fn(left))

    floor_mm = md.SEAT_FLOOR_MIN_MM + (0.012 if digit == "middle" else 0.0)
    guard = md._core_guard(length, round(0.15 + floor_mm, 4))
    slope = md._relief_slope(joint)
    mouth_cut = md._mouth(slope)
    rear_fn = md._mouth_y(slope)
    seat = md.largest(md.carve(
        grown(md.NAIL_GAP),
        nail_under.translate((0.0, 0.0, -md.TAPE)).intersect(crown_block(md.NAIL_EDGE_BLUNT_MM + md.NAIL_GAP)),
        md.box(-12.0, 12.0, 0.0, y_cuticle + md.CUTICLE_FLAT_MM - md.NAIL_GAP, -10.0, 15.0),
        md.box(-15.0, 15.0, 0.0, length + 2.0, -10.0, z_skirt - md.TAPE),
        guard, md._neck_void(length, floor_mm),
    ))

    def _on_rear(edge) -> bool:
        return all(abs(p.y - rear_fn(p.x, p.z)) < 0.03 for p in (edge.positionAt(t) for t in (0.0, 0.25, 0.5, 0.75, 1.0)))

    shell, _ = md.edge_break(md.largest(outer.cut(mouth_cut)), _on_rear, (0.40, 0.28))
    seated_cav = md.largest(shell.cut(seat))

    tip44 = finger_tip_form(length)
    tip44_pow = _tip(length)
    w_t, p_t, d_t, end_t = _tip_sizes(length)
    tongue = distal_tongue(length, w_t, end_t, TONGUE_Z)

    _, _, z_palmar_gate, _, _, _ = md._tip_outer_section(digit, length, 13.1, inset=0.0)
    cup_bb = cup_actual.BoundingBox()
    y_dorsal_mouth = float(cup_bb.ymin) + 0.45
    _, _, _, z_dorsal_mouth, _, _ = md._tip_outer_section(digit, length, y_dorsal_mouth, inset=0.0)

    return {
        "digit": digit,
        "joint": joint,
        "digits_overlay": str(digits_overlay) if digits_overlay is not None else None,
        "digits_overlay_sha256": sha256_file(Path(digits_overlay)) if digits_overlay is not None else None,
        "length": length,
        "w_frac": w_frac,
        "y_cuticle": y_cuticle,
        "y_tip": y_tip,
        "lean_mm": lean,
        "w_scale": w_sc,
        "z_scale": z_sc,
        "apex_z_mm": 4.0 * z_sc,
        "z_skirt_mm": z_skirt,
        "seat_floor_param_mm": floor_mm,
        "tip_sizes": (float(w_t), float(p_t), float(d_t), float(end_t)),
        "z_palmar_gate_mm": float(z_palmar_gate) + 1.25,
        "y_dorsal_mouth_mm": y_dorsal_mouth,
        "z_dorsal_mouth_mm": float(z_dorsal_mouth) - 0.15,
        "cup_actual": cup_actual,
        "nail": nail_actual,
        "seat": seat,
        "seated_cav": seated_cav,
        "tip44": tip44,
        "tip44_pow": tip44_pow,
        "tongue": tongue,
    }


def derive_middle_adopted_plate() -> dict[str, Any]:
    """Backwards-compatible middle-finger helper."""
    return derive_digit_adopted_plate("middle")


def build_crescent_mandrel_anatomical(length: float, clearance: float = 0.0, axial_clr: float = 0.0) -> cq.Solid:
    """Unpowered solid hard-tip + crescent-mouth neck mandrel (clearance=0) or mold register socket (>0).

    Reuses the exact common keyed 6-DOF base & shank on y in [0.0, 8.70] across all four
    fingers, while scaling the crescent-mouth neck on y in [8.70, 12.35] from live
    _tip_sizes(length) so index/middle/ring (tip44) and little (little42) seat cleanly.
    """
    y_base = SPEC["mandrel_base_y_mm"]
    y_sh_end = SPEC["mandrel_shank_y_range_mm"][1]
    bhx = SPEC["mandrel_base_half_x_mm"] + clearance
    bhz = SPEC["mandrel_base_half_z_mm"] + clearance
    shx = SPEC["mandrel_shank_half_x_mm"] + clearance
    sz0 = SPEC["mandrel_shank_z_range_mm"][0] - clearance
    sz1 = SPEC["mandrel_shank_z_range_mm"][1] + clearance
    d_ch = SPEC["mandrel_dorsal_key_chamfer_mm"]

    w_t, p_t, d_t, _ = _tip_sizes(length)
    neck_hx = float(w_t) - 0.015
    neck_z0 = -float(p_t) + 0.02
    neck_z1 = float(d_t) - 0.02

    base_pts = cast57_build._shank_profile_2d(bhx, -bhz, bhz, 1.2)
    shank_pts = cast57_build._shank_profile_2d(shx, sz0, sz1, d_ch)

    if clearance > 0.0:
        base_sock = cast57_build._extrude_xz_along_y(base_pts, -1.0, y_base + axial_clr)
        shank_sock = cast57_build._extrude_xz_along_y(shank_pts, y_base, y_sh_end + 0.10)
        neck_sock_pts = cast57_build._shank_profile_2d(neck_hx + clearance, neck_z0 - clearance, neck_z1 + clearance, 1.6)
        neck_sock = cast57_build._extrude_xz_along_y(neck_sock_pts, y_sh_end - 0.10, 12.40)
        return base_sock.fuse(shank_sock).fuse(neck_sock).clean()

    tip44_core = finger_tip_form(length)
    neck_pts = cast57_build._shank_profile_2d(neck_hx, neck_z0, neck_z1, 1.6)
    base = cast57_build._extrude_xz_along_y(base_pts, 0.0, y_base)
    shank = cast57_build._extrude_xz_along_y(shank_pts, y_base - 0.1, y_sh_end)
    neck = cast57_build._extrude_xz_along_y(neck_pts, y_sh_end - 0.2, 12.35)
    bridge = cast57_build._extrude_xz_along_y(
        cast57_build._shank_profile_2d(neck_hx - 1.15, neck_z0 + 1.18, neck_z1 - 0.98, 1.5),
        11.8, 13.3,
    )
    mandrel = base.fuse(shank).fuse(neck).fuse(bridge).fuse(tip44_core).clean()
    mandrel = cq.Workplane(obj=mandrel).faces("<Y").edges().chamfer(SPEC["elephant_foot_chamfer_mm"]).val()
    solids = mandrel.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for crescent_mandrel (L={length:.3f}), got {len(solids)}")
    return solids[0]


def build_seated_mold_halves_anatomical(ref: dict[str, Any], prims: dict[str, Any]) -> tuple[cq.Solid, cq.Solid]:
    """Build registered +X/-X split mold halves reusing the common block, cones & M3 clamps."""
    hx = SPEC["mold_half_thickness_x_mm"]
    y0, y1 = SPEC["mold_y_range_mm"]
    z0, z1 = SPEC["mold_z_range_mm"]
    l3 = float(prims["length"])
    apex_z = float(prims["apex_z_mm"])

    seated_cav = prims["seated_cav"]
    mandrel_sock = build_crescent_mandrel_anatomical(
        l3,
        clearance=SPEC["mandrel_radial_clearance_mm"],
        axial_clr=SPEC["mandrel_axial_clearance_mm"],
    )

    zp_ch = SPEC["pour_channel_z_mm"]
    z_gate_top = float(prims["z_palmar_gate_mm"])
    pour_vert = cast57_build._make_capsule_channel((0.0, 12.8, zp_ch), (0.0, y1 + 1.0, zp_ch), SPEC["pour_channel_r_mm"])
    pour_cup = cq.Solid.makeCone(SPEC["pour_channel_r_mm"], SPEC["pour_cup_r_mm"], 4.5, cq.Vector(0.0, y1 - 4.0, zp_ch), cq.Vector(0, 1, 0))
    pour_gate = cast57_build._make_capsule_channel((0.0, 12.8, zp_ch), (0.0, 13.1, z_gate_top), SPEC["pour_gate_r_mm"])
    apex_vent = cast57_build._make_capsule_channel((0.0, l3 - 0.4, apex_z), (0.0, y1 + 1.0, apex_z), SPEC["apex_vent_r_mm"])

    dv_r = SPEC["dorsal_vent_r_mm"]
    dv_z = SPEC["dorsal_vent_z_mm"]
    y_dm = float(prims["y_dorsal_mouth_mm"])
    z_dm = float(prims["z_dorsal_mouth_mm"])
    dv_pts = [
        (y_dm, z_dm - dv_r),
        (y_dm + 0.7 + dv_r, dv_z - dv_r),
        (y1 + 1.0, dv_z - dv_r),
        (y1 + 1.0, dv_z + dv_r),
        (y_dm + 0.7 - dv_r, dv_z + dv_r),
        (y_dm, z_dm + dv_r),
    ]
    dorsal_vent = cq.Workplane("YZ", origin=(-dv_r, 0.0, 0.0)).polyline(dv_pts).close().extrude(2.0 * dv_r).val()

    channel_tools = [
        pour_vert,
        pour_cup,
        pour_gate,
        apex_vent,
        dorsal_vent,
    ]

    clamp_cuts = [
        cq.Solid.makeCylinder(
            SPEC["clamp_hole_r_mm"], 2.0 * hx + 4.0,
            cq.Vector(-hx - 2.0, cy, cz), cq.Vector(1, 0, 0),
        )
        for cy, cz in SPEC["clamp_positions_yz_mm"]
    ]

    blk_pos = cq.Solid.makeBox(hx, y1 - y0, z1 - z0, cq.Vector(0.0, y0, z0))
    blk_neg = cq.Solid.makeBox(hx, y1 - y0, z1 - z0, cq.Vector(-hx, y0, z0))

    # Cut mandrel_sock, then seated_cav (with a 1-micron OCCT seam-break fallback if OCCT
    # drops a coplanar x=0 cut on a leaning digit like little), then channels & clamps.
    def _cut_cav(base_sh: cq.Shape, lbl: str) -> cq.Shape:
        before_v = float(base_sh.Volume())
        for dx in (0.0, 1e-3, -1e-3):
            tool = seated_cav if dx == 0.0 else seated_cav.translate((dx, 0.0, 0.0))
            res = base_sh.cut(tool)
            if before_v - float(res.Volume()) >= 250.0:
                return res
        raise RuntimeError(f"OCCT dropped seated_cav cut on {lbl} ({prims['digit']})")

    half_pos = _cut_cav(blk_pos.cut(mandrel_sock), "seated_mold_half_pos")
    half_neg = _cut_cav(blk_neg.cut(mandrel_sock), "seated_mold_half_neg")

    for tool in (*channel_tools, *clamp_cuts):
        half_pos = half_pos.cut(tool)
        half_neg = half_neg.cut(tool)

    r_b, r_t, h_c = SPEC["cone_base_r_mm"], SPEC["cone_top_r_mm"], SPEC["cone_height_mm"]
    c_r, c_d, c_m = SPEC["cone_radial_clearance_mm"], SPEC["cone_depth_clearance_mm"], SPEC["cone_mouth_chamfer_mm"]
    slope = (r_b - r_t) / h_c

    for cy, cz in SPEC["cone_positions_yz_mm"]:
        cone = cq.Solid.makeCone(r_b, r_t, h_c, cq.Vector(0.0, cy, cz), cq.Vector(-1, 0, 0))
        root = cq.Solid.makeCylinder(r_b, 0.5, cq.Vector(0.0, cy, cz), cq.Vector(1, 0, 0))
        half_pos = half_pos.fuse(cone.fuse(root))
        h_sock = h_c + c_d
        r_b_sock = r_b + c_r
        r_t_sock = max(0.4, r_b_sock - slope * h_sock)
        sock = cq.Solid.makeCone(r_b_sock, r_t_sock, h_sock, cq.Vector(0.05, cy, cz), cq.Vector(-1, 0, 0))
        mouth = cq.Solid.makeCone(r_b_sock + c_m, r_b_sock, c_m + 0.05, cq.Vector(0.05, cy, cz), cq.Vector(-1, 0, 0))
        half_neg = half_neg.cut(sock).cut(mouth)

    half_pos = half_pos.clean()
    half_neg = half_neg.clean()

    def _main_solid(sh: cq.Shape, lbl: str) -> cq.Solid:
        solids = sorted(sh.Solids(), key=lambda s: float(s.Volume()), reverse=True)
        if not solids:
            raise RuntimeError(f"Empty solid for {lbl} ({prims['digit']})")
        extra = [round(float(s.Volume()), 3) for s in solids[1:] if float(s.Volume()) >= 1.0]
        if extra:
            raise RuntimeError(f"Expected 1 solid for {lbl} ({prims['digit']}), got extra solids >=1 mm3: {extra}")
        return solids[0]

    s_pos = _main_solid(half_pos, "seated_mold_half_pos")
    s_neg = _main_solid(half_neg, "seated_mold_half_neg")
    vol_asym = abs(float(s_pos.Volume()) - float(s_neg.Volume()))
    if vol_asym > 400.0:
        raise RuntimeError(
            f"Unexpected mold half volume asymmetry on {prims['digit']}: "
            f"pos={s_pos.Volume():.1f}, neg={s_neg.Volume():.1f} (diff={vol_asym:.1f} mm3)"
        )
    return s_pos, s_neg


def to_print_nail_on_edge(nail: cq.Solid) -> cq.Solid:
    """Orient adopted Plate nail +90 deg on-edge with cuticle land on z_bed=0, distal UP."""
    return nail.rotate((0, 0, 0), (1, 0, 0), 90).rotate((0, 0, 0), (0, 0, 1), 180)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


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


def build_digit(digit: str, out_dir: Path, cast_dir: Path | None = None, digits_overlay: Path | None = None) -> dict[str, Any]:
    """Build and export all neutral STEP & oriented STL parts + bed-ready plate for one finger digit."""
    load_approved(verify_digest=True)
    ref = cast57_build.load_frozen_curves()
    prims = derive_digit_adopted_plate(digit, digits_overlay=digits_overlay)
    names = part_names_for_digit(digit)
    out_dir.mkdir(parents=True, exist_ok=True)

    mandrel_anat = build_crescent_mandrel_anatomical(prims["length"], clearance=0.0)
    pos_anat, neg_anat = build_seated_mold_halves_anatomical(ref, prims)
    sleeve_nominal = largest(prims["seated_cav"].cut(mandrel_anat))

    m_p = cast57_build._place_on_bed(cast57_build.to_print_mandrel(mandrel_anat), 0.0, 0.0)
    p_p = cast57_build._place_on_bed(cast57_build.to_print_mold_pos(pos_anat), 0.0, 0.0)
    n_p = cast57_build._place_on_bed(cast57_build.to_print_mold_neg(neg_anat), 0.0, 0.0)
    nail_p = cast57_build._place_on_bed(to_print_nail_on_edge(prims["nail"]), 0.0, 0.0)

    gap = SPEC["plate_gap_mm"]
    g_m = cast57_build._place_on_bed(m_p, 0.0, 0.0)
    g_p = cast57_build._place_on_bed(p_p, g_m.BoundingBox().xmax + gap, 0.0)
    g_n = cast57_build._place_on_bed(n_p, g_p.BoundingBox().xmax + gap, 0.0)
    g_nail = cast57_build._place_on_bed(nail_p, g_n.BoundingBox().xmax + gap, 0.0)

    y_mid = 0.5 * max(g_p.BoundingBox().ymax, g_n.BoundingBox().ymax)
    g_m = g_m.translate((0.0, y_mid - 0.5 * g_m.BoundingBox().ymax, 0.0))
    g_nail = g_nail.translate((0.0, y_mid - 0.5 * g_nail.BoundingBox().ymax, 0.0))
    plate = cq.Compound.makeCompound([g_m, g_p, g_n, g_nail])

    parts = {
        names["mandrel"]: export_part(m_p, out_dir, names["mandrel"]),
        names["mold_pos"]: export_part(p_p, out_dir, names["mold_pos"]),
        names["mold_neg"]: export_part(n_p, out_dir, names["mold_neg"]),
        names["nail"]: export_part(nail_p, out_dir, names["nail"]),
        names["plate"]: export_part(plate, out_dir, names["plate"]),
        names["sleeve_ref"]: export_part(sleeve_nominal, out_dir, names["sleeve_ref"]),
    }

    if cast_dir is not None:
        cast_dir.mkdir(parents=True, exist_ok=True)
        for key in ("mandrel", "mold_pos", "mold_neg", "nail", "plate"):
            nm = names[key]
            for ext in ("step", "stl"):
                shutil.copy2(out_dir / f"{nm}.{ext}", cast_dir / f"{nm}.{ext}")

    summary = {
        "digit": digit,
        "digits_overlay_sha256": prims["digits_overlay_sha256"],
        "part_names": names,
        "digit_params": {
            "length_mm": round(prims["length"], 3),
            "nail_chord_frac": prims["w_frac"],
            "y_cuticle_mm": prims["y_cuticle"],
            "y_tip_mm": round(prims["y_tip"], 3),
            "lean_mm": prims["lean_mm"],
            "w_scale": prims["w_scale"],
            "z_scale": prims["z_scale"],
            "apex_z_mm": round(prims["apex_z_mm"], 3),
            "z_skirt_mm": prims["z_skirt_mm"],
        },
        "spec": SPEC,
        "reference_sha256": sha256_file(DATA_DIR / "approved_curves.json"),
        "parts": parts,
    }
    (out_dir / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def build_all(out_dir: Path, cast_dir: Path | None = None, digit: str = "middle") -> dict[str, Any]:
    """Backwards-compatible entry point (defaults to middle)."""
    return build_digit(digit, out_dir, cast_dir=cast_dir)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--digit", default="middle", choices=FINGER_DIGITS, help="Single finger digit to build.")
    parser.add_argument("--out", default=str(Path(__file__).resolve().parent / "exports"))
    parser.add_argument("--cast-out", default=None)
    parser.add_argument("--digits-overlay", default=None, help="Optional candidate mechanical_digits.py overlay path.")
    args = parser.parse_args()
    summary = build_digit(
        args.digit,
        Path(args.out),
        Path(args.cast_out) if args.cast_out else None,
        digits_overlay=Path(args.digits_overlay) if args.digits_overlay else None,
    )
    for name, info in summary["parts"].items():
        print(f"[{args.digit}] {name:26s} valid={info['brep_valid']} bbox={info['bbox_mm']} vol={info['volume_mm3']:.1f} mm3")


if __name__ == "__main__":
    main()
