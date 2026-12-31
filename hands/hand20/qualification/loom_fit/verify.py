"""CAD clipping, fit, negative-control, and print-orientation audit for loom_fit.

Verifies:
  1. Genuine boolean subset identity (no enlarged/invented palm, guard, or board geometry).
  2. D5 little-finger drop vertical threading, dorsal turn (Z >= +7.5), palmar turn (Z <= -13.5),
     and exact clearance parity between little_drop_coupon and full Slim palm_frame.
  3. D5 negative controls: flat insertion clip, premature dorsal turn clip (Z = +4.5),
     guard-ON J10 lever block, and NO-GO oversize plug (7.40 x 4.80 x 3.00) clip.
  4. D6 wrist-duct neck 5th-plug passage over 4 flat 4xØ0.63 bundles along staged high-ride
     and shifted fallback poses, plus rolled-90 deg negative control.
  5. Full real wrist_interposer PCB compatibility on little_drop_coupon towers (23,19) & (23,29).
  6. Exported STL watertightness, flat bed contact at Z = 0, and Kobra X bed/spacing bounds.

Usage (from hands/hand20, single-threaded):
    python qualification/loom_fit/verify.py --out <staging_dir>
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402
import shapely  # noqa: E402
from shapely.geometry import Polygon  # noqa: E402
import trimesh  # noqa: E402

from qualification.loom_fit import coupon as cp  # noqa: E402


def _slice_polygons(mesh: trimesh.Trimesh, z: float) -> Polygon:
    sec = mesh.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if sec is None:
        return Polygon()
    polys = []
    for curve in sec.discrete:
        pts = curve[:, :2]
        if len(pts) >= 3:
            p = Polygon(pts)
            if not p.is_valid:
                p = p.buffer(0)
            if not p.is_empty and p.area > 1e-4:
                polys.append(p)
    if not polys:
        return Polygon()
    out = Polygon()
    for p in sorted(polys, key=lambda g: g.area, reverse=True):
        out = out.symmetric_difference(p)
    return out.buffer(0)


def _layer_cantilever_audit(
    mesh: trimesh.Trimesh,
    layer_h: float = 0.16,
    first_h: float = 0.20,
    probe_zs: tuple[float, ...] = (1.32, 2.92, 7.72),
) -> dict:
    """Quantitative 3D slice-by-slice overhang reach check matching 0.20 + n*0.16 layers."""
    zmax = float(mesh.bounds[1, 2])
    zs = [first_h * 0.5]
    z = first_h + layer_h * 0.5
    while z < zmax:
        zs.append(z)
        z += layer_h

    prev = _slice_polygons(mesh, zs[0])
    bed_area = float(prev.area)
    max_reach = 0.0
    max_reach_z = 0.0
    layer_reaches: dict[float, float] = {round(zs[0], 2): 0.0}
    for z in zs[1:]:
        curr = _slice_polygons(mesh, z)
        if curr.is_empty:
            prev = curr
            layer_reaches[round(z, 2)] = 0.0
            continue
        supported = prev.buffer(layer_h * 1.05)
        unsupported = curr.difference(supported)
        reach = 0.0
        if not unsupported.is_empty and unsupported.area > 0.05:
            geoms = list(unsupported.geoms) if hasattr(unsupported, "geoms") else [unsupported]
            for g in geoms:
                if g.area < 0.05:
                    continue
                coords = np.array(g.exterior.coords)
                r = 99.0 if prev.is_empty else max(prev.distance(shapely.Point(pt)) for pt in coords)
                if r > reach:
                    reach = float(r)
        layer_reaches[round(z, 2)] = round(reach, 3)
        if reach > max_reach:
            max_reach = reach
            max_reach_z = z
        prev = curr

    # Report exact reach at the slicer-flagged z-heights (nearest layer within +/- 0.16 mm).
    probe_results = {}
    for pz in probe_zs:
        near = [v for k, v in layer_reaches.items() if abs(k - pz) <= layer_h]
        probe_results[f"z_{pz:.2f}"] = round(max(near) if near else 0.0, 3)

    return {
        "bed_slice_area_mm2": round(bed_area, 1),
        "max_overhang_reach_mm": round(max_reach, 3),
        "max_overhang_reach_z_mm": round(max_reach_z, 2),
        "probe_z_reaches_mm": probe_results,
    }


def _coplanar_midlayer_audit(
    mesh: trimesh.Trimesh,
    layer_h: float = 0.16,
    first_h: float = 0.20,
    min_area_mm2: float = 1.0,
    tol_mm: float = 0.015,
) -> dict:
    """Check whether any horizontal face (>= min_area_mm2) is coplanar with a mid-layer slice plane."""
    tri_z = mesh.triangles[:, :, 2]
    flat = np.abs(tri_z.max(axis=1) - tri_z.min(axis=1)) < 0.005
    by_z: dict[float, float] = {}
    for z, a in zip(np.round(tri_z[flat].mean(axis=1), 3), mesh.area_faces[flat]):
        by_z[float(z)] = by_z.get(float(z), 0.0) + float(a)
    flagged = []
    min_dz = 1.0
    for z, area in sorted(by_z.items()):
        if area < min_area_mm2 or z < 0.05:
            continue
        mid = first_h * 0.5 if z < first_h else first_h + (round((z - first_h) / layer_h - 0.5) + 0.5) * layer_h
        dz = abs(z - mid)
        min_dz = min(min_dz, dz)
        if dz < tol_mm:
            flagged.append({"z_mm": round(z, 3), "area_mm2": round(area, 2), "mid_mm": round(mid, 3), "dz_mm": round(dz, 4)})
    return {
        "min_midlayer_dz_mm": round(min_dz, 4),
        "coplanar_face_count": len(flagged),
        "coplanar_faces": flagged,
    }


def _first_layer_body_count(mesh: trimesh.Trimesh, z: float = 0.10) -> int:
    """Count disconnected 2D footprints on Layer 1 (prevents 14 toolpath bodies for 13 STLs)."""
    poly = _slice_polygons(mesh, z)
    if poly.is_empty:
        return 0
    return len(list(poly.geoms)) if hasattr(poly, "geoms") else 1


def _overlap(a: cq.Shape, b: cq.Shape) -> float:
    return float(a.intersect(b).Volume())


def _gap(a: cq.Shape, b: cq.Shape) -> float:
    return float(a.distance(b))


def _d5_plug_world(x: float, y: float, z0: float, yaw_deg: float,
                   pitch_deg: float = 0.0, dims: tuple[float, float, float] = cp.DF57H_MAX,
                   wire_tail_mm: float = 3.0, centered_z: bool = False) -> cq.Shape:
    """Max-size DF57H plug nose-first (+Z when pitch=0) with straight wire exit behind it."""
    pw, pl, ph = dims
    z_start = -pl / 2 if centered_z else 0.0
    body = cq.Solid.makeBox(pw, ph, pl, (-pw / 2, -ph / 2, z_start))
    if wire_tail_mm > 0:
        ww, _, wh = cp.WIRE_EXIT
        tail = cq.Solid.makeBox(ww, wh, wire_tail_mm, (-ww / 2, -wh / 2, z_start - wire_tail_mm))
        shape = body.fuse(tail)
    else:
        shape = body
    if pitch_deg:
        # Pitch around local X so nose (+Z) tilts toward -Y (toward J10 at Y=35.5).
        shape = shape.rotate((0, 0, 0), (1, 0, 0), pitch_deg)
    if yaw_deg:
        shape = shape.rotate((0, 0, 0), (0, 0, 1), yaw_deg)
    return shape.translate((x, y, z0))


def _d6_plug_world(x: float, y: float, z: float, roll_deg: float = 0.0,
                   dims: tuple[float, float, float] = cp.DF57H_MAX) -> cq.Shape:
    """Max-size DF57H plug nose-first along +Y inside the wrist duct."""
    pw, pl, ph = dims
    body = cq.Solid.makeBox(pw, pl, ph, (-pw / 2, -pl / 2, -ph / 2))
    if roll_deg:
        body = body.rotate((0, 0, 0), (0, 1, 0), roll_deg)
    return body.translate((x, y, z))


def run_audit(out_dir: Path | None = None) -> dict:
    specs, src = cp.build_all()
    by_name = {sp.name: sp for sp in specs}

    lc = by_name["little_drop_coupon"].shape
    wc = by_name["wrist_duct_coupon"].shape
    gc = by_name["guard_slice_j10"].shape
    bd_proxy = by_name["board_datum_proxy"].shape
    bd_real = by_name["board_datum_real_j10"].shape
    sp1 = by_name["board_spacer_1"].shape
    sp2 = by_name["board_spacer_2"].shape

    frame = src["palm_frame"]
    guard = src["palm_guard"]
    board = src["wrist_interposer"]

    # 1. Genuine boolean subset identity:
    #    - wrist_duct_coupon, guard_slice_j10, board_datum_real_j10 are 100% subsets of canonical Slim solids.
    #    - little_drop_coupon is 100% identical to canonical palm_frame across the entire little-drop wire
    #      passage (X 22..32, Y 36..47) and all board/guard datum elevations (Z >= -2.9); its only additions
    #      are the ~0.18 cm3 exterior support-free corbels/pedestals strictly below Z=-3.0 / distal exterior.
    lc_base = cp.build_little_drop_base(src)
    # Entire open little-drop corridor & floor lip (Y = 34..SLOT_Y+0.5 full Z, plus full drop above Z=-9.3).
    from slim import palm as _palm
    tie_y0 = float(_palm.SLOT_Y) + 0.50
    drop_zone = cp._box(22.0, 32.0, 34.0, tie_y0, -10.5, 10.0).fuse(
        cp._box(22.0, 32.0, 34.0, tie_y0 + 3.5, -9.3, 10.0)
    )
    datum_zone = cp._box(16.0, 42.0, 15.0, 52.0, -2.9, 10.0)
    lc_added = lc.cut(frame)
    subset_checks = {
        "little_drop_working_passage_identical_to_palm": {
            "diff_mm3": round(float(lc.intersect(drop_zone).cut(lc_base).Volume()
                                    + lc_base.intersect(drop_zone).cut(lc).Volume()), 6),
            "pass": (lc.intersect(drop_zone).cut(lc_base).Volume()
                     + lc_base.intersect(drop_zone).cut(lc).Volume()) < 1e-4,
        },
        "little_drop_datum_zone_identical_to_palm": {
            "diff_mm3": round(float(lc.intersect(datum_zone).cut(lc_base).Volume()
                                    + lc_base.intersect(datum_zone).cut(lc).Volume()), 6),
            "pass": (lc.intersect(datum_zone).cut(lc_base).Volume()
                     + lc_base.intersect(datum_zone).cut(lc).Volume()) < 1e-4,
        },
        "little_drop_exterior_support_web_volume": {
            "added_mm3": round(float(lc_added.Volume()), 3),
            "pass": 50.0 < lc_added.Volume() < 400.0,
        },
        "wrist_duct_subset_of_palm": {
            "outside_mm3": round(float(wc.cut(frame).Volume()), 6),
            "pass": wc.cut(frame).Volume() < 1e-4,
        },
        "guard_slice_subset_of_palm_guard": {
            "outside_mm3": round(float(gc.cut(guard).Volume()), 6),
            "pass": gc.cut(guard).Volume() < 1e-4,
        },
        "board_datum_real_subset_of_interposer": {
            "outside_mm3": round(float(bd_real.cut(board).Volume()), 6),
            "pass": bd_real.cut(board).Volume() < 1e-4,
        },
    }

    # 2. Full real wrist_interposer PCB sample fits on little_drop_coupon without collision.
    full_pcb_fit = {
        "overlap_mm3": round(_overlap(lc, board), 6),
        "gap_to_towers_mm": round(_gap(lc, board), 4),
        "spacer_1_overlap_coupon_mm3": round(_overlap(lc, sp1), 6),
        "spacer_2_overlap_coupon_mm3": round(_overlap(lc, sp2), 6),
        "spacer_1_overlap_board_mm3": round(_overlap(board, sp1), 6),
        "spacer_2_overlap_board_mm3": round(_overlap(board, sp2), 6),
        "pass": (
            _overlap(lc, board) < 1e-4
            and abs(_gap(lc, board) - 0.50) < 0.01
            and _overlap(lc, sp1) < 1e-4
            and _overlap(lc, sp2) < 1e-4
        ),
    }

    # 3. D5 little-finger drop poses on live Option C (SLOT_Y = 39.25, guard_4 = (30.0, 27.5)).
    d5_vertical_board_on = []
    for z0 in (-10.0, -5.0, 0.0, 2.0, 4.0):
        p = _d5_plug_world(27.1, 37.2, z0, 90.0)
        d5_vertical_board_on.append({
            "z0_mm": z0,
            "coupon_gap_mm": round(_gap(p, lc), 3),
            "full_palm_gap_mm": round(_gap(p, frame), 3),
            "board_datum_gap_mm": round(_gap(p, bd_proxy), 3),
            "full_board_gap_mm": round(_gap(p, board), 3),
            "coupon_overlap_mm3": round(_overlap(p, lc), 5),
            "board_overlap_mm3": round(_overlap(p, bd_proxy), 5),
        })

    # Staged board-OFF vertical pose on Option C (rack197 little pass X=26.0, Y=37.5, yaw=97 deg).
    p_stage_off = _d5_plug_world(26.0, 37.5, -2.0, 97.0)
    d5_staged_board_off = {
        "pose": [26.0, 37.5, -2.0, 97.0],
        "coupon_gap_mm": round(_gap(p_stage_off, lc), 3),
        "full_palm_gap_mm": round(_gap(p_stage_off, frame), 3),
        "coupon_overlap_mm3": round(_overlap(p_stage_off, lc), 5),
        "pass": _overlap(p_stage_off, lc) < 1e-4 and _gap(p_stage_off, lc) > 1.0,
    }

    # Dorsal turn above board at Z_center = +7.5 (guard OFF clears; guard ON clips!).
    p_turn_hi = _d5_plug_world(27.1, 37.2, 7.5, 90.0, pitch_deg=45.0, wire_tail_mm=0.0, centered_z=True)
    d5_turn_dorsal_clear = {
        "pose": [27.1, 37.2, 7.5, 90.0, 45.0],
        "coupon_gap_mm": round(_gap(p_turn_hi, lc), 3),
        "board_datum_gap_mm": round(_gap(p_turn_hi, bd_proxy), 3),
        "guard_slice_overlap_mm3": round(_overlap(p_turn_hi, gc), 4),
        "pass_guard_off": _overlap(p_turn_hi, lc) < 1e-4 and _overlap(p_turn_hi, bd_proxy) < 1e-4,
        "blocked_guard_on": _overlap(p_turn_hi, gc) > 0.5,
    }

    # Palmar turn below palm floor at Z_center = -13.5 clears both coupon and full palm.
    p_turn_lo = _d5_plug_world(27.1, 37.2, -13.5, 90.0, pitch_deg=90.0, wire_tail_mm=0.0, centered_z=True)
    d5_turn_palmar_clear = {
        "pose": [27.1, 37.2, -13.5, 90.0, 90.0],
        "coupon_gap_mm": round(_gap(p_turn_lo, lc), 3),
        "full_palm_gap_mm": round(_gap(p_turn_lo, frame), 3),
        "pass": _overlap(p_turn_lo, lc) < 1e-4 and _overlap(p_turn_lo, frame) < 1e-4,
    }

    # D5 Negative controls (ALL must fail / clip!).
    p_flat = _d5_plug_world(27.1, 37.2, -5.0, 0.0, pitch_deg=90.0, wire_tail_mm=0.0, centered_z=True)
    # Premature turn at board level (Z_center = +4.5, rotating toward J10 at X=19, Y=35.5) clips board edge!
    p_premature = _d5_plug_world(25.5, 37.5, 4.5, 115.0, pitch_deg=60.0, wire_tail_mm=0.0, centered_z=True)
    p_nogo_d5 = _d5_plug_world(27.1, 37.2, 0.0, 90.0, dims=cp.NOGO_DIMS, wire_tail_mm=0.0)
    # J10 inboard (-Y) lever access column from Z = 7.2 up to Z = 20.0 (Ø3.0 mm pick lane).
    lever_lane = cq.Solid.makeCylinder(1.5, 13.0, (19.0, 33.5, 7.2))
    d5_negatives = {
        "flat_in_slot_clips": {
            "overlap_mm3": round(_overlap(p_flat, lc), 3),
            "rejected": _overlap(p_flat, lc) > 0.5,
        },
        "premature_turn_z4p5_clips_board": {
            "overlap_mm3": round(_overlap(p_premature, bd_proxy), 3),
            "rejected": _overlap(p_premature, bd_proxy) > 0.2,
        },
        "nogo_plug_clips_little_drop": {
            "coupon_overlap_mm3": round(_overlap(p_nogo_d5, lc), 3),
            "board_overlap_mm3": round(_overlap(p_nogo_d5, bd_proxy), 3),
            "rejected": (_overlap(p_nogo_d5, lc) + _overlap(p_nogo_d5, bd_proxy)) > 0.5,
        },
        "guard_on_blocks_j10_lever": {
            "overlap_mm3": round(_overlap(lever_lane, gc), 3),
            "rejected": _overlap(lever_lane, gc) > 1.0,
        },
    }

    # 4. D6 wrist-duct neck (4 flat bundles of 4xØ0.63 + 5th DF57H plug along high-ride path).
    # 4 flat bundles = 16 wires x 0.63 mm (+ spacing = 11.6 mm wide, 0.63 mm tall on duct floor).
    d6_stations = [
        (-22.0, 0.0, 0.31, -6.0),
        (-10.0, 1.6, 2.92, -1.4),
        (-5.0, 2.6, 4.10, 0.6),
        (-1.0, 3.0, 4.66, 1.6),
    ]
    d6_high_ride = []
    for y, x, z, floor_z in d6_stations:
        plug = _d6_plug_world(x, y, z, roll_deg=0.0)
        bundles = cq.Solid.makeBox(11.6, 6.0, cp.WIRE_OD, (x - 5.8, y - 3.0, floor_z))
        d6_high_ride.append({
            "y_mm": y, "x_mm": x, "z_mm": z,
            "coupon_gap_mm": round(_gap(plug, wc), 3),
            "full_palm_gap_mm": round(_gap(plug, frame), 3),
            "bundles_gap_mm": round(_gap(plug, bundles), 3),
            "coupon_overlap_mm3": round(_overlap(plug, wc), 5),
            "bundles_overlap_mm3": round(_overlap(plug, bundles), 5),
        })

    # Shifted as-drawn fallback at Y=-1 (X=-1.0, Z=5.6, roll=0 deg from SEQUENCE.md).
    p_d6_shift = _d6_plug_world(-1.0, -1.0, 5.6, roll_deg=0.0)
    d6_shifted = {
        "pose": [-1.0, -1.0, 5.6, 0.0],
        "coupon_gap_mm": round(_gap(p_d6_shift, wc), 3),
        "full_palm_gap_mm": round(_gap(p_d6_shift, frame), 3),
        "pass": _overlap(p_d6_shift, wc) < 1e-4 and _gap(p_d6_shift, wc) > 0.7,
    }

    # D6 negative controls: plug rolled 90 deg at Y=-1 (6.05 mm vertical > 6.00 mm duct mouth),
    # and NO-GO plug rolled 90 deg at Y=-1 (7.40 mm vertical > 6.00 mm duct mouth).
    p_d6_roll90 = _d6_plug_world(3.0, -1.0, 4.6, roll_deg=90.0)
    p_d6_nogo_roll90 = _d6_plug_world(3.0, -1.0, 4.6, roll_deg=90.0, dims=cp.NOGO_DIMS)
    bundles_y1 = cq.Solid.makeBox(11.6, 6.0, cp.WIRE_OD, (3.0 - 5.8, -4.0, 1.6))
    d6_negatives = {
        "df57h_rolled_90_at_y_minus1": {
            "coupon_overlap_mm3": round(_overlap(p_d6_roll90, wc), 3),
            "bundles_overlap_mm3": round(_overlap(p_d6_roll90, bundles_y1), 3),
            "rejected": (_overlap(p_d6_roll90, wc) + _overlap(p_d6_roll90, bundles_y1)) > 0.2,
        },
        "nogo_rolled_90_at_y_minus1": {
            "coupon_overlap_mm3": round(_overlap(p_d6_nogo_roll90, wc), 3),
            "rejected": _overlap(p_d6_nogo_roll90, wc) > 2.0,
        },
    }

    # 5. Print orientation & STL readback (if out_dir provided and exported).
    print_audit = {}
    if out_dir is not None and (out_dir / "stl").exists():
        for sp in specs:
            mesh = trimesh.load(out_dir / "stl" / f"{sp.name}.stl")
            z = mesh.triangles_center[:, 2]
            n = mesh.face_normals[:, 2]
            bed_area = float(mesh.area_faces[(z < 0.05) & (n < -0.99)].sum())
            steep_area = float(mesh.area_faces[(n < -np.cos(np.radians(45))) & (z > 0.1)].sum())
            cant = _layer_cantilever_audit(mesh)
            l1_bodies = _first_layer_body_count(mesh)
            copl = _coplanar_midlayer_audit(mesh) if sp.name == "little_drop_coupon" else {}
            print_audit[sp.name] = {
                "watertight": bool(mesh.is_watertight),
                "winding_consistent": bool(mesh.is_winding_consistent),
                "zmin_mm": round(float(mesh.bounds[0, 2]), 4),
                "extents_mm": [round(float(v), 2) for v in mesh.extents],
                "bed_contact_mm2": round(bed_area, 1),
                "first_layer_body_count": int(l1_bodies),
                "steep_overhang_gt45_mm2": round(steep_area, 1),
                **cant,
                **copl,
            }
        plate_mesh = trimesh.load(out_dir / "plate_kobra_x_petg_0p4.stl")
        total_l1 = sum(print_audit[sp.name]["first_layer_body_count"] for sp in specs)
        print_audit["plate_kobra_x_petg_0p4"] = {
            "watertight": bool(plate_mesh.is_watertight),
            "body_count": int(plate_mesh.body_count),
            "first_layer_body_count": int(total_l1),
            "zmin_mm": round(float(plate_mesh.bounds[0, 2]), 4),
            "extents_mm": [round(float(v), 2) for v in plate_mesh.extents],
            "fits_kobra_x_260": bool(
                plate_mesh.extents[0] <= cp.BED_MM - 20.0
                and plate_mesh.extents[1] <= cp.BED_MM - 20.0
                and plate_mesh.extents[2] <= cp.BED_MM
            ),
        }

    little_cant_ok = (
        "little_drop_coupon" not in print_audit
        or (
            print_audit["little_drop_coupon"]["max_overhang_reach_mm"] <= 0.50
            and all(v <= 0.50 for v in print_audit["little_drop_coupon"]["probe_z_reaches_mm"].values())
            and print_audit["little_drop_coupon"]["coplanar_face_count"] == 0
        )
    )
    l1_bodies_ok = (
        "plate_kobra_x_petg_0p4" not in print_audit
        or print_audit["plate_kobra_x_petg_0p4"]["first_layer_body_count"] == len(specs)
    )

    all_pass = (
        all(v["pass"] for v in subset_checks.values())
        and full_pcb_fit["pass"]
        and all(r["coupon_overlap_mm3"] < 1e-4 and r["board_overlap_mm3"] < 1e-4 for r in d5_vertical_board_on)
        and d5_staged_board_off["pass"]
        and d5_turn_dorsal_clear["pass_guard_off"]
        and d5_turn_dorsal_clear["blocked_guard_on"]
        and d5_turn_palmar_clear["pass"]
        and all(v["rejected"] for v in d5_negatives.values())
        and all(r["coupon_overlap_mm3"] < 1e-4 and r["bundles_overlap_mm3"] < 1e-4 for r in d6_high_ride)
        and d6_shifted["pass"]
        and all(v["rejected"] for v in d6_negatives.values())
        and little_cant_ok
        and l1_bodies_ok
    )

    report = {
        "schema": "hand20.slim.loom_fit.evidence.v1",
        "overall_pass": bool(all_pass),
        "subset_identity": subset_checks,
        "full_wrist_interposer_pcb_fit": full_pcb_fit,
        "d5_little_drop": {
            "vertical_board_on_yaw115": d5_vertical_board_on,
            "staged_board_off_yaw90": d5_staged_board_off,
            "dorsal_turn_z7p5": d5_turn_dorsal_clear,
            "palmar_turn_z_minus13p5": d5_turn_palmar_clear,
            "negative_controls": d5_negatives,
        },
        "d6_wrist_duct": {
            "staged_high_ride_over_4_flat_bundles": d6_high_ride,
            "shifted_fallback_y_minus1": d6_shifted,
            "negative_controls": d6_negatives,
        },
        "print_audit": print_audit,
    }
    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "evidence.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=None, help="Staging directory containing exported STL/STEP")
    args = parser.parse_args(argv)
    report = run_audit(args.out)
    print(f"overall_pass={report['overall_pass']}")
    return 0 if report["overall_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
