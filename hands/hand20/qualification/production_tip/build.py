"""Live Option-C production-cup split-mold tooling (4 fingers: middle, index, ring, little).

Single live Option-C workflow deriving exact production cups (+0.15 mm slip, 0.25 mm capture
bead, _neck_void, _mouth(slope) rear surface, closed genus-0 nail seat with TAPE & NAIL_GAP)
directly from the R120 L8 Plate geometry in slim/mechanical_digits.py.

Requires the current right-hand source table, motion inputs and wire stamp.
The four L3 lengths remain 28.110/29.687/27.607/25.455 mm.
Unpowered cold bench casting trial only; no motor contact, curing, retention, or hardware claims.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
from dataclasses import asdict
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer

HAND20_ROOT = Path(__file__).resolve().parents[2]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

TIP_MOLD_DIR = Path(__file__).resolve().parent.parent / "tip_mold"
FINGER_DIGITS: tuple[str, ...] = ("middle", "index", "ring", "little")


def _load_mod(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


cast57_build = _load_mod("hand20_prod_c_tip_mold_build", TIP_MOLD_DIR / "build.py")

from qualification.production_tip.lineage import source_identity  # noqa: E402
from qualification.production_tip.envelope import (  # noqa: E402
    OPTION_C_L3_MM,
    OPTION_C_PROFILE_SHA256,
    OPTION_C_SKELETON_SHA256,
    BBox3D,
    OptionCEnvelope,
    derive_envelope_from_geometry,
    sha256_file,
    validate_option_c_inputs,
)
import slim.mechanical_digits as md  # noqa: E402
from slim.tipshape import finger_tip_form  # noqa: E402

SPEC: dict[str, Any] = {
    "kit_id": "hand20_slim_option_c_production_tip_224",  # recipe provenance only
    "method": "hand20.production_tip.r120_l8.v1",
    "status": "unvalidated_unpowered_option_c_exact_cup_trial",
    "seat_authority": "slim/mechanical_digits.py (live Option C: _mouth(slope), +0.15 mm slip, 0.25 mm bead, _neck_void)",
    "profile_sha256": OPTION_C_PROFILE_SHA256,
    "skeleton_sha256": OPTION_C_SKELETON_SHA256,
    "option_c_l3_mm": dict(OPTION_C_L3_MM),
    "supported_digits": list(FINGER_DIGITS),
    "nozzle_mm": 0.40,
    "layer_height_mm": 0.12,
    "layer_height_range_mm": [0.12, 0.16],
    "first_layer_mm": 0.20,
    "material": "PETG",
    "plate_gap_mm": 8.0,
    "stl_tolerance_mm": 0.015,
    "stl_angular_tolerance_rad": 0.06,
    "elephant_foot_chamfer_mm": 0.40,
    "mandrel_base_half_x_mm": 8.5,
    "mandrel_base_half_z_mm": 8.5,
    "mandrel_shank_half_x_mm": 5.5,
    "mandrel_shank_z_range_mm": [-5.5, 5.0],
    "mandrel_dorsal_key_chamfer_mm": 2.0,
    "mandrel_radial_clearance_mm": 0.10,
    "mandrel_axial_clearance_mm": 0.15,
    "cone_base_r_mm": 2.0,
    "cone_top_r_mm": 1.2,
    "cone_height_mm": 3.2,
    "cone_radial_clearance_mm": 0.20,
    "cone_depth_clearance_mm": 0.35,
    "cone_mouth_chamfer_mm": 0.35,
    "clamp_hole_r_mm": 1.70,
    "pour_channel_r_mm": 1.50,
    "pour_cup_r_mm": 4.00,
    "pour_gate_r_mm": 1.30,
    "apex_vent_r_mm": 0.85,
    "dorsal_vent_r_mm": 0.65,
    "bead_stations_mm": list(md.BEAD),
    "bead_undercut_mm": 0.25,
    "cavity_slip_allowance_mm": 0.15,
    "nail_tape_bond_line_mm": md.TAPE,
    "nail_side_gap_mm": md.NAIL_GAP,
    "seat_floor_min_mm": md.SEAT_FLOOR_MIN_MM,
    "required_min_floor_mm": 0.50,
    "min_void_wall_mm": 1.25,
}


def part_names_for_digit(digit: str) -> dict[str, str]:
    if digit not in FINGER_DIGITS:
        raise ValueError(f"Unsupported digit {digit!r}; expected one of {FINGER_DIGITS}")
    return {
        "mandrel": f"prod_c_{digit}_mandrel",
        "mold_pos": f"prod_c_{digit}_mold_pos",
        "mold_neg": f"prod_c_{digit}_mold_neg",
        "plate": f"prod_c_{digit}_tooling_plate",
        "cup_void_ref": f"prod_c_{digit}_cast_void_ref",
    }


def derive_digit_option_c(digit: str) -> dict[str, Any]:
    """Derive live Option-C cup, nail, outer seated cavity, mouth solid, and validated envelope."""
    if digit not in FINGER_DIGITS:
        raise ValueError(f"Unsupported digit {digit!r}; expected one of {FINGER_DIGITS}")

    identity = source_identity(HAND20_ROOT)
    prof_sha, skel_sha = identity["profile_sha256"], identity["skeleton_sha256"]
    joint = f"{digit}_dip"
    length = float(md.lengths(digit)[2])

    inv_f = np.linalg.inv(md.drive_frame(joint))
    live_parts = {p.name: md.place(p.shape, inv_f) for p in md.tip_parts(joint)}
    cup_actual = live_parts[f"plate_{joint}_cup"]
    nail_actual = live_parts[f"plate_{joint}_nail"]
    tip_core = finger_tip_form(length)

    cb = cup_actual.BoundingBox()
    kb = tip_core.BoundingBox()
    cup_bb = BBox3D(cb.xmin, cb.xmax, cb.ymin, cb.ymax, cb.zmin, cb.zmax)
    core_bb = BBox3D(kb.xmin, kb.xmax, kb.ymin, kb.ymax, kb.zmin, kb.zmax)

    validate_option_c_inputs(digit, length, cup_bb, core_bb, prof_sha, skel_sha)

    # Rebuild exact outer seated cavity (`shell.cut(seat)`) using the exact live Option-C recipe
    outer = md._tip_loft(digit, length, y0=md.TIP_Y0)
    nd_b = md.NAIL_SHOULDER_ND_BUMP.get(digit, 0.0)
    nail_outer = (
        md._tip_loft(digit, length, z_shift=md._NAIL_PROUD, y0=md.TIP_Y0, nd_bump=nd_b)
        if nd_b > 0.0
        else outer.translate((0.0, 0.0, md._NAIL_PROUD))
    )
    nail_under = nail_outer.translate((0.0, -md.NAIL_RECESS_Y_MM, -md.NAIL_RECESS_Z_MM))

    w_frac, y_cuticle, y_reveal, lean, w_sc, z_sc = md._NAIL_SPEC[digit]
    y_tip = length - y_reveal
    y_mid = 0.5 * (y_cuticle + y_tip)
    x0_vis, x1_vis, *_ = md._tip_outer_section(digit, length, y_mid, inset=0.0)
    visible_dorsal_w, cx_nail = x1_vis - x0_vis, 0.5 * (x0_vis + x1_vis)

    def side(y: float, t: float) -> float:
        return md._tip_skin(digit, length)(min(length, y + y_reveal * t ** 3))[2]

    left, right = (
        md.nail_side(y_cuticle, y_tip, side, y_mid, f * 0.5 * visible_dorsal_w)
        for f in md.NAIL_SIDE_FRAC[digit]
    )

    def crown_block(rim: float) -> cq.Shape:
        draft = math.tan(math.radians(2.5))
        return md.loft(
            [
                md.nail_wire(cx_nail, y_cuticle, y_tip, right, z, left, -rim - (z - 5.0) * draft)
                for z in (0.0, 14.0)
            ],
            ruled=True,
        )

    z_skirt = 4.20 if digit == "little" else 4.50
    floor_mm = md.SEAT_FLOOR_MIN_MM + (0.012 if digit == "middle" else 0.0)
    guard = md._core_guard(length, round(0.15 + floor_mm, 4))
    outline = md.nail_outline(cx_nail, y_cuticle, y_tip, right, 0.0, 14.0, left, md.NAIL_GAP)
    rim = md.NAIL_EDGE_BLUNT_MM + md.NAIL_GAP
    for nudge in (0.0, 0.01, 0.02, 0.03, -0.01):
        tool = nail_under.translate((0.0, 0.0, -md.TAPE)).intersect(crown_block(rim + nudge))
        space = md.largest(outline.cut(tool))
        if abs(space.Volume() + tool.Volume() - outline.Volume()) < 0.02 * outline.Volume():
            break
    else:
        raise ValueError(f"{digit}: no valid Option-C nail seat space")

    seat = md.largest(
        md.carve(
            space,
            md.box(-12.0, 12.0, 0.0, y_cuticle + md.TIP_CUTICLE_FLAT_MM - md.NAIL_GAP, -10.0, 15.0),
            md.box(-15.0, 15.0, 0.0, length + 2.0, -10.0, z_skirt - md.TAPE),
            guard,
            md._neck_void(length, floor_mm),
        )
    )

    slope = md._relief_slope(joint)
    rear = md._mouth_y(slope)
    mouth = md._mouth(slope)

    def on_rear(edge) -> bool:
        return all(
            abs(p.y - rear(p.x, p.z)) < 0.03
            for p in (edge.positionAt(t) for t in (0.0, 0.25, 0.5, 0.75, 1.0))
        )

    shell, _ = md.edge_break(md.largest(outer.cut(mouth)), on_rear, (0.40, 0.28))
    seated_cav = md.largest(shell.cut(seat))

    apex_z = 4.0 * z_sc
    env = derive_envelope_from_geometry(digit, cup_bb, apex_z_mm=apex_z, common_block_y1_mm=38.0)

    if not env.wall_audit_passed:
        raise ValueError(f"{digit}: analytical wall check failed ({env.worst_void_pair})")

    _, _, z_palmar_gate, _, _, _ = md._tip_outer_section(digit, length, env.pour_gate_y_mm, inset=0.0)
    _, _, _, z_dorsal_mouth, _, _ = md._tip_outer_section(digit, length, env.dorsal_vent_y_start_mm, inset=0.0)

    return {
        "digit": digit,
        "joint": joint,
        "length": length,
        "source": identity,
        "profile_sha256": prof_sha,
        "skeleton_sha256": skel_sha,
        "w_frac": w_frac,
        "y_cuticle": y_cuticle,
        "y_tip": y_tip,
        "lean_mm": lean,
        "apex_z_mm": apex_z,
        "z_skirt_mm": z_skirt,
        "z_palmar_gate_mm": float(z_palmar_gate) + 1.25,
        "y_dorsal_mouth_mm": env.dorsal_vent_y_start_mm,
        "z_dorsal_mouth_mm": float(z_dorsal_mouth) - 0.15,
        "cup_bbox": cup_bb,
        "core_bbox": core_bb,
        "envelope": env,
        "mouth": mouth,
        "cup_actual": cup_actual,
        "nail": nail_actual,
        "seated_cav": seated_cav,
        "tip_core": tip_core,
    }


def build_exact_mandrel_anatomical(
    prims: dict[str, Any],
    clearance: float = 0.0,
    axial_clr: float = 0.0,
) -> cq.Solid:
    """Exact Option-C production-cup mandrel (clearance=0) or mold register socket (clearance>0)."""
    digit = prims["digit"]
    length = float(prims["length"])
    env: OptionCEnvelope = prims["envelope"]
    mouth = prims["mouth"]

    y_base = env.mandrel_base_y_mm
    y_ramp0, y_ramp1 = env.mandrel_ramp_y_range_mm
    bhx = SPEC["mandrel_base_half_x_mm"] + clearance
    bhz = SPEC["mandrel_base_half_z_mm"] + clearance
    shx = SPEC["mandrel_shank_half_x_mm"] + clearance
    sz0 = SPEC["mandrel_shank_z_range_mm"][0] - clearance
    sz1 = SPEC["mandrel_shank_z_range_mm"][1] + clearance
    d_ch = SPEC["mandrel_dorsal_key_chamfer_mm"]

    base_pts = cast57_build._shank_profile_2d(bhx, -bhz, bhz, 1.2)
    shank_pts = cast57_build._shank_profile_2d(shx, sz0, sz1, d_ch)

    nv_base = md._neck_void(length, grow=0.0)
    nv_slice_bb = nv_base.intersect(
        md.box(-15.0, 15.0, y_ramp1, y_ramp1 + 0.30, -15.0, 15.0)
    ).BoundingBox()

    def _ramp_top_pts(clr: float) -> list[tuple[float, float]]:
        x0, x1 = nv_slice_bb.xmin - clr, nv_slice_bb.xmax + clr
        z0, z1 = nv_slice_bb.zmin - clr, nv_slice_bb.zmax + clr
        return [
            (x0, z0 + 1.25), (x0 + 1.25, z0), (x1 - 1.25, z0), (x1, z0 + 1.25),
            (x1, z1 - 1.40), (x1 - 1.40, z1), (x0 + 1.40, z1), (x0, z1 - 1.40),
        ]

    if clearance > 0.0:
        base_sock = cast57_build._extrude_xz_along_y(base_pts, -1.0, y_base + axial_clr)
        shank_sock = cast57_build._extrude_xz_along_y(shank_pts, y_base, y_ramp0 + 0.20)
        w0 = cq.Workplane("XZ", origin=(0.0, y_ramp0, 0.0)).polyline(shank_pts).close().val()
        w1 = cq.Workplane("XZ", origin=(0.0, y_ramp1 + 0.20, 0.0)).polyline(_ramp_top_pts(clearance + 0.06)).close().val()
        ramp_sock = cq.Solid.makeLoft([w0, w1], ruled=True)
        # Grown _neck_void clipped behind _mouth(slope) shifted +0.35 mm forward to clear 0.28 mm edge_break
        nv_sock = md._neck_void(length, grow=clearance + 0.04)
        mouth_clip = md.box(-15.0, 15.0, y_ramp1 - 0.15, 13.5, -15.0, 15.0).intersect(
            mouth.translate((0.0, 0.35, 0.0))
        )
        nv_sock_clipped = nv_sock.intersect(mouth_clip)
        return base_sock.fuse(shank_sock).fuse(ramp_sock).fuse(nv_sock_clipped).clean()

    base = cast57_build._extrude_xz_along_y(base_pts, 0.0, y_base)
    shank = cast57_build._extrude_xz_along_y(shank_pts, y_base - 0.1, y_ramp0 + 0.15)
    cavity = md._tip_cavity_loft(digit, length)
    inside_exact = cavity.cut(md._core_bead(length)).fuse(nv_base)
    inside_trimmed = md.largest(inside_exact.cut(md.box(-15.0, 15.0, -5.0, y_ramp1, -15.0, 15.0)))

    w0 = cq.Workplane("XZ", origin=(0.0, y_ramp0, 0.0)).polyline(shank_pts).close().val()
    w1 = cq.Workplane("XZ", origin=(0.0, y_ramp1 + 0.10, 0.0)).polyline(_ramp_top_pts(0.0)).close().val()
    ramp = cq.Solid.makeLoft([w0, w1], ruled=True)

    mandrel = base.fuse(shank).fuse(ramp).fuse(inside_trimmed).clean()
    mandrel = cq.Workplane(obj=mandrel).faces("<Y").edges().chamfer(SPEC["elephant_foot_chamfer_mm"]).val()
    solids = mandrel.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"Expected 1 solid for prod_c_{digit}_mandrel, got {len(solids)}")
    return solids[0]


def build_exact_mold_halves_anatomical(prims: dict[str, Any]) -> tuple[cq.Solid, cq.Solid]:
    """Build dedicated +X/-X split mold halves from the live Option-C envelope & cavity."""
    digit = prims["digit"]
    env: OptionCEnvelope = prims["envelope"]
    hx = env.mold_half_x_mm
    y0, y1 = env.mold_y_range_mm
    z0, z1 = env.mold_z_range_mm

    seated_cav = prims["seated_cav"]
    mandrel_sock = build_exact_mandrel_anatomical(
        prims,
        clearance=SPEC["mandrel_radial_clearance_mm"],
        axial_clr=SPEC["mandrel_axial_clearance_mm"],
    )

    zp_ch = env.pour_channel_z_mm
    z_gate_top = float(prims["z_palmar_gate_mm"])
    pour_vert = cast57_build._make_capsule_channel((0.0, 12.8, zp_ch), (0.0, y1 + 1.0, zp_ch), SPEC["pour_channel_r_mm"])
    pour_cup = cq.Solid.makeCone(
        SPEC["pour_channel_r_mm"], SPEC["pour_cup_r_mm"], 4.5,
        cq.Vector(0.0, y1 - 4.0, zp_ch), cq.Vector(0, 1, 0),
    )
    pour_gate = cast57_build._make_capsule_channel(
        (0.0, env.pour_gate_y_mm, zp_ch), (0.0, env.pour_gate_y_mm, z_gate_top), SPEC["pour_gate_r_mm"]
    )
    apex_vent = cast57_build._make_capsule_channel(
        (0.0, env.apex_vent_y_start_mm, env.apex_vent_z_mm),
        (0.0, y1 + 1.0, env.apex_vent_z_mm),
        SPEC["apex_vent_r_mm"],
    )

    dv_r = SPEC["dorsal_vent_r_mm"]
    dv_z = env.dorsal_vent_z_mm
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

    channel_tools = [pour_vert, pour_cup, pour_gate, apex_vent, dorsal_vent]
    clamp_cuts = [
        cq.Solid.makeCylinder(
            SPEC["clamp_hole_r_mm"], 2.0 * hx + 4.0,
            cq.Vector(-hx - 2.0, cy, cz), cq.Vector(1, 0, 0),
        )
        for cy, cz in env.clamp_positions_yz_mm
    ]

    blk_pos = cq.Solid.makeBox(hx, y1 - y0, z1 - z0, cq.Vector(0.0, y0, z0))
    blk_neg = cq.Solid.makeBox(hx, y1 - y0, z1 - z0, cq.Vector(-hx, y0, z0))

    def _cut_cav(base_sh: cq.Shape, lbl: str) -> cq.Shape:
        before_v = float(base_sh.Volume())
        for dx in (0.0, 1e-3, -1e-3):
            tool = seated_cav if dx == 0.0 else seated_cav.translate((dx, 0.0, 0.0))
            res = base_sh.cut(tool)
            if before_v - float(res.Volume()) >= 250.0:
                return res
        raise RuntimeError(f"OCCT dropped seated_cav cut on {lbl} ({digit})")

    half_pos = _cut_cav(blk_pos.cut(mandrel_sock), "prod_c_mold_pos")
    half_neg = _cut_cav(blk_neg.cut(mandrel_sock), "prod_c_mold_neg")

    for tool in (*channel_tools, *clamp_cuts):
        half_pos = half_pos.cut(tool)
        half_neg = half_neg.cut(tool)

    r_b, r_t, h_c = SPEC["cone_base_r_mm"], SPEC["cone_top_r_mm"], SPEC["cone_height_mm"]
    c_r, c_d, c_m = SPEC["cone_radial_clearance_mm"], SPEC["cone_depth_clearance_mm"], SPEC["cone_mouth_chamfer_mm"]
    slope = (r_b - r_t) / h_c

    for cy, cz in env.cone_positions_yz_mm:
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
            raise RuntimeError(f"Empty solid for {lbl} ({digit})")
        extra = [round(float(s.Volume()), 3) for s in solids[1:] if float(s.Volume()) >= 1.0]
        if extra:
            raise RuntimeError(f"Expected 1 solid for {lbl} ({digit}), got extra solids >=1 mm3: {extra}")
        return solids[0]

    s_pos = _main_solid(half_pos, "prod_c_mold_pos")
    s_neg = _main_solid(half_neg, "prod_c_mold_neg")
    vol_asym = abs(float(s_pos.Volume()) - float(s_neg.Volume()))
    if vol_asym > 450.0:
        raise RuntimeError(
            f"Unexpected mold half volume asymmetry on {digit}: pos={s_pos.Volume():.1f}, neg={s_neg.Volume():.1f}"
        )
    return s_pos, s_neg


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


def checked_build(out_dir: Path, digit: str, names: dict[str, str], *, variant: str | None = None) -> dict:
    """Bind readback to this build, including the anatomical cast-void reference."""
    data = json.loads((out_dir / "build_summary.json").read_bytes())
    identity = source_identity(HAND20_ROOT)
    if (data.get("digit") != digit or data.get("variant") != variant or data.get("part_names") != names
            or data.get("spec") != SPEC or data.get("source") != identity
            or data.get("profile_sha256") != identity["profile_sha256"]
            or data.get("skeleton_sha256") != identity["skeleton_sha256"]
            or data.get("envelope", {}).get("wall_audit_passed") is not True
            or set(data["parts"]) != set(names.values())):
        raise ValueError(f"{digit}: stale or inconsistent R120 L8 build summary")
    for name in names.values():
        part = data["parts"][name]
        if part.get("brep_valid") is not True or part.get("name") != name:
            raise ValueError(f"Invalid build part {name}")
        for ext in ("step", "stl"):
            path = out_dir / f"{name}.{ext}"
            if (not path.is_file() or path.is_symlink() or part[ext] != {
                "file": path.name, "bytes": path.stat().st_size, "sha256": sha256_file(path),
            }):
                raise ValueError(f"Missing or changed build part {path.name}")
    return data


def checked_report(out_dir: Path, summary: dict, required: set[str]) -> dict:
    """A success flag alone cannot release failed, missing or stale checks."""
    report = json.loads((out_dir / "verification_report.json").read_bytes())
    checks = report.get("checks", {})
    if (report.get("all_passed") is not True or not required.issubset(checks)
            or any(check.get("passed") is not True for check in checks.values())
            or report.get("build_summary_sha256") != sha256_file(out_dir / "build_summary.json")
            or any(report.get(key) != summary.get(key) for key in
                   ("source", "profile_sha256", "skeleton_sha256", "digit", "variant", "part_names"))):
        raise ValueError("Missing, stale or failed tooling verification")
    return report


def checked_nominal(out_dir: Path, digit: str) -> tuple[dict, dict]:
    """Admit only a complete verification of this digit and its current files."""
    names = part_names_for_digit(digit)
    summary = checked_build(out_dir, digit, names)
    required = {
        "void_to_void_wall_clearance", "exact_cup_brep_parity", "fcl_registration_zero_interference",
        "floor_and_wall_limits", "plate_layout", "support_free_overhangs", "nozzle_thin_wall_free",
        *(f"readback_{name}" for role, name in names.items() if role != "cup_void_ref"),
    }
    return summary, checked_report(out_dir, summary, required)


def build_digit(digit: str, out_dir: Path) -> dict[str, Any]:
    """Build Option-C exact-cup tooling (mandrel, +X/-X mold halves, 3-part plate, cast void ref)."""
    prims = derive_digit_option_c(digit)
    names = part_names_for_digit(digit)
    out_dir.mkdir(parents=True, exist_ok=True)

    mandrel_anat = build_exact_mandrel_anatomical(prims, clearance=0.0)
    pos_anat, neg_anat = build_exact_mold_halves_anatomical(prims)
    cast_void = md.largest(prims["seated_cav"].cut(mandrel_anat))

    m_p = cast57_build._place_on_bed(cast57_build.to_print_mandrel(mandrel_anat), 0.0, 0.0)
    p_p = cast57_build._place_on_bed(cast57_build.to_print_mold_pos(pos_anat), 0.0, 0.0)
    n_p = cast57_build._place_on_bed(cast57_build.to_print_mold_neg(neg_anat), 0.0, 0.0)

    gap = SPEC["plate_gap_mm"]
    g_m = cast57_build._place_on_bed(m_p, 0.0, 0.0)
    g_p = cast57_build._place_on_bed(p_p, g_m.BoundingBox().xmax + gap, 0.0)
    g_n = cast57_build._place_on_bed(n_p, g_p.BoundingBox().xmax + gap, 0.0)
    y_mid = 0.5 * max(g_p.BoundingBox().ymax, g_n.BoundingBox().ymax)
    g_m = g_m.translate((0.0, y_mid - 0.5 * g_m.BoundingBox().ymax, 0.0))
    plate = cq.Compound.makeCompound([g_m, g_p, g_n])

    parts = {
        names["mandrel"]: export_part(m_p, out_dir, names["mandrel"]),
        names["mold_pos"]: export_part(p_p, out_dir, names["mold_pos"]),
        names["mold_neg"]: export_part(n_p, out_dir, names["mold_neg"]),
        names["plate"]: export_part(plate, out_dir, names["plate"]),
        names["cup_void_ref"]: export_part(cast_void, out_dir, names["cup_void_ref"]),
    }

    summary = {
        "digit": digit,
        "part_names": names,
        "source": prims["source"],
        "profile_sha256": prims["profile_sha256"],
        "skeleton_sha256": prims["skeleton_sha256"],
        "digit_params": {
            "length_mm": round(prims["length"], 3),
            "nail_chord_frac": prims["w_frac"],
            "y_cuticle_mm": prims["y_cuticle"],
            "y_tip_mm": round(prims["y_tip"], 3),
            "lean_mm": prims["lean_mm"],
            "apex_z_mm": round(prims["apex_z_mm"], 3),
            "z_skirt_mm": prims["z_skirt_mm"],
            "cup_bbox_mm": asdict(prims["cup_bbox"]),
        },
        "envelope": asdict(prims["envelope"]),
        "spec": SPEC,
        "parts": parts,
    }
    (out_dir / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--digit", default="middle", choices=FINGER_DIGITS)
    parser.add_argument("--out", default=str(Path(__file__).resolve().parent / "exports"))
    args = parser.parse_args()
    summary = build_digit(args.digit, Path(args.out))
    for name, info in summary["parts"].items():
        print(f"[prod-c:{args.digit}] {name:28s} valid={info['brep_valid']} bbox={info['bbox_mm']} vol={info['volume_mm3']:.1f} mm3")


if __name__ == "__main__":
    main()
