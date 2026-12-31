#!/usr/bin/env python3
"""Calibrated 3-step fastener measuring carrier and ear-front protrusion cradle.

From hands/hand20 (one native thread via one_thread.py):
    python hardware/sorting/fixture.py --out .work/sorting29

Two PETG Kobra X carriers + one STEP-only verifiable metal Datum-A strip:
  fastener_carrier      3 segregated bays for the 3 Slim metal-threaded lots
                        (206 screws: 100x S1r M1.6x3, 104x S2e/S3c/S4t M1.6x4,
                        2x S5th M2x5). Holds a verifiable 1.00 mm metal Datum-A
                        reference strip on top and leaves an open front/bottom
                        window for direct caliper/micrometer/dial measurement.
                        Prints support-free with -Y back wall on the bed.
  metal_datum_plate     STEP-only reference for the 12.7 x 75 x 1.00 mm steel
                        shim/strip (Datum A = top face). Never printed as STL.
  ear_protrusion_cradle Workholding cradle for a J1506 motor + metal seat
                        (+X output UP, -X rear DOWN). Holds the metal seat rear
                        face with zero clamping on the ears and 360-deg open
                        access to the X=+2.25 metal ear-front plane so a metal
                        straightedge + 0.05 mm feeler (or dial indicator) does
                        the measuring. Zero 0.05 mm accuracy is asked of PETG.

Contract dimensions are read directly from slim.architecture.stack and
slim.drives; nothing here redefines CAD or relaxes engineering limits.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
sys.path[:0] = [str(HAND20)]

import cadquery as cq  # noqa: E402
from slim import drives  # noqa: E402
from slim.architecture import stack  # noqa: E402
from slim.profile import CONFIG  # noqa: E402

sys.path[:0] = [str(HAND20 / "qualification")]
import gauges  # noqa: E402

# --- 3-step fastener measuring carrier geometry (mm) ------------------------
# Nominal coordinates in use: X along length (0..84), Y front/back (-14..+14),
# Z vertical (0=bench, 9.0=Datum A top of 1.00 mm metal reference strip).
CARRIER_L = 84.0
CARRIER_Y0, CARRIER_Y1 = -14.0, 14.0
CARRIER_H = 9.0
BACK_WALL_Y1 = -7.0          # 7 mm thick flat back wall (print bed face: Y = -14)
FOOT_W = 9.0                 # End feet X = 0..9 and 75..84
POCKET_X0, POCKET_X1 = 4.0, 80.0
POCKET_HALF_Y = 6.70         # 13.40 mm pocket for standard 12.70 mm (1/2") steel shim
POCKET_Z0 = 8.00             # 1.00 mm nominal metal strip thickness -> Datum A at Z=9.00

SHIM_X0, SHIM_X1 = 4.5, 79.5
SHIM_HALF_Y = 6.35           # 12.70 mm standard feeler-gauge / steel strip width
SHIM_Z0, SHIM_Z1 = 8.00, 9.00

# Three segregated bays: (name, x_center, step_underside_z, carrier_bore_d, shim_bore_d, notches)
# Deck+shim nominal thickness below Datum A (Z=9.0): 2.00, 3.00, 4.00 mm so
# legal screws protrude 0.80..1.10 mm into the open front/bottom inspection window.
BAYS = (
    ("S1r_M1.6x3", 18.0, 7.00, 2.00, 1.80, 1),   # 100x rotor: accept 2.80..3.10
    ("S2e_M1.6x4", 42.0, 6.00, 2.00, 1.80, 2),   # 80x ear + 8x finger tip (3.80..4.05) + 16x cheek (3.80..4.10)
    ("S5th_M2x5",  66.0, 5.00, 2.40, 2.20, 3),   # 2x thumb tip: accept 4.80..5.10
)
BAY_SPANS = ((9.0, 30.0), (30.0, 54.0), (54.0, 75.0))

# --- Ear-front protrusion workholding cradle (drive-local mm, +X output UP) --
CRADLE_BASE_X = -13.0        # Flat bench bottom; 3.45 mm below motor rear (-9.55)
CRADLE_LAND_X = stack.SEAT_BACK   # -1.75: metal seat rear face rests here
CRADLE_GUIDE_X = 0.25        # 0.50 mm BELOW motor ears (X=0.75) -> zero ear contact
CRADLE_HALF_YZ = 15.0        # 30 x 30 mm stable bench footprint
CRADLE_BARREL_BORE = 16.40   # Clears Ø16.0 J1506 barrel by 0.20 mm/side
CRADLE_SCREW_POCKET_D = 3.6  # Clears Ø2.4 ear screw heads (+0.6/side) & Ø2.5 T4 driver, inside R11.55 nest
CRADLE_SEAT_HALF = CONFIG["interface"]["seat_flat"] + 0.30   # 8.9 + 0.30 = 9.20 clearance
CRADLE_SEAT_R = CONFIG["interface"]["seat_radius"] + 0.35    # 11.2 + 0.35 = 11.55
EAR_FRONT_X = 2.25           # J1506 metal ear front plane (straightedge datum)


def _box(x0, x1, y0, y1, z0, z1) -> cq.Solid:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def _one(shape) -> cq.Solid:
    solids = shape.clean().Solids()
    gauges.require(len(solids) == 1, f"Expected 1 solid, got {len(solids)}")
    return solids[0]


def fastener_carrier_use() -> cq.Solid:
    """3-step PETG carrier in working orientation (Datum A top at Z=9.0)."""
    back = _box(0.0, CARRIER_L, CARRIER_Y0, BACK_WALL_Y1, 0.0, CARRIER_H)
    foot_l = _box(0.0, FOOT_W, BACK_WALL_Y1, CARRIER_Y1, 0.0, CARRIER_H)
    foot_r = _box(CARRIER_L - FOOT_W, CARRIER_L, BACK_WALL_Y1, CARRIER_Y1, 0.0, CARRIER_H)
    decks = [
        _box(x0, x1, BACK_WALL_Y1, CARRIER_Y1, z_bot, CARRIER_H)
        for (_, _, z_bot, _, _, _), (x0, x1) in zip(BAYS, BAY_SPANS)
    ]
    body = back.fuse(foot_l, foot_r, *decks)

    # Open-front top pocket (Y >= -6.70) for verifiable 1.00 mm metal Datum-A strip:
    # located in X by end walls (X=4..80) and in -Y by back shoulder (Y=-6.70);
    # zero overhang when printed back-wall-down (-Y on bed).
    cuts = [_box(POCKET_X0, POCKET_X1, -POCKET_HALF_Y, CARRIER_Y1 + 1.0, POCKET_Z0, CARRIER_H + 1.0)]
    for _, xc, z_bot, bore_d, _, n_notches in BAYS:
        # Open-front U-slot (rounded at Y=0, open to Y=+14): 0.00 mm² overhang when
        # printed back-wall-down (-Y on bed) and unobstructed front caliper access.
        r = bore_d / 2.0
        cuts.append(
            cq.Solid.makeCylinder(r, POCKET_Z0 - z_bot + 1.0, (xc, 0.0, z_bot - 0.5), (0, 0, 1))
        )
        cuts.append(
            _box(xc - r, xc + r, 0.0, CARRIER_Y1 + 1.0, z_bot - 0.5, POCKET_Z0 + 0.5)
        )
        # Tactile lot-ID V-notches along front deck edge (Y = +14, Z = 7.5): 1, 2, or 3 notches
        for k in range(n_notches):
            nx = xc + (k - (n_notches - 1) / 2.0) * 3.2
            notch = (
                _box(-0.7, 0.7, -0.7, 0.7, -0.5, 0.5)
                .rotate((0, 0, 0), (0, 0, 1), 45)
                .translate((nx, CARRIER_Y1, POCKET_Z0 - 0.5))
            )
            cuts.append(notch)
    return _one(body.cut(*cuts))


def fastener_carrier_print() -> cq.Solid:
    """Print orientation: back wall Y=-14 laid flat on Z=0 (ZERO overhangs/supports)."""
    s = fastener_carrier_use().rotate((0, 0, 0), (1, 0, 0), 90)
    bb = s.BoundingBox()
    return _one(s.translate((-bb.xmin, -bb.ymin, -bb.zmin)))


def metal_datum_plate() -> cq.Solid:
    """STEP-only 12.70 x 75.0 x 1.00 mm steel Datum-A reference strip (never printed)."""
    plate = _box(SHIM_X0, SHIM_X1, -SHIM_HALF_Y, SHIM_HALF_Y, SHIM_Z0, SHIM_Z1)
    cuts = [
        cq.Solid.makeCylinder(shim_d / 2.0, 3.0, (xc, 0.0, SHIM_Z0 - 1.0), (0, 0, 1))
        for _, xc, _, _, shim_d, _ in BAYS
    ]
    return _one(plate.cut(*cuts))


def ear_protrusion_cradle_drive() -> cq.Solid:
    """Workholding cradle in drive-local coords (+X output UP, seat rests at X=-1.75)."""
    base = _box(CRADLE_BASE_X, CRADLE_LAND_X,
                -CRADLE_HALF_YZ, CRADLE_HALF_YZ, -CRADLE_HALF_YZ, CRADLE_HALF_YZ)
    rim = _box(CRADLE_LAND_X, CRADLE_GUIDE_X,
               -CRADLE_HALF_YZ, CRADLE_HALF_YZ, -CRADLE_HALF_YZ, CRADLE_HALF_YZ)
    body = base.fuse(rim)

    # Seat nest pocket above CRADLE_LAND_X (clears metal seat perimeter, stops 0.50 mm below ears)
    seat_sq = _box(CRADLE_LAND_X, CRADLE_GUIDE_X + 1.0,
                   -CRADLE_SEAT_HALF, CRADLE_SEAT_HALF, -CRADLE_SEAT_HALF, CRADLE_SEAT_HALF)
    seat_cyl = cq.Solid.makeCylinder(
        CRADLE_SEAT_R, CRADLE_GUIDE_X - CRADLE_LAND_X + 1.0,
        (CRADLE_LAND_X, 0.0, 0.0), (1, 0, 0),
    )
    seat_nest = seat_sq.intersect(seat_cyl)

    cuts = [
        seat_nest,
        # Central barrel bore down to X=-10.8 (1.25 mm below J1506 rear X=-9.55)
        cq.Solid.makeCylinder(CRADLE_BARREL_BORE / 2.0, CRADLE_GUIDE_X - (-10.8) + 1.0,
                              (-10.8, 0.0, 0.0), (1, 0, 0)),
        # Rear wire/probe vent through bottom (Ø12.0)
        cq.Solid.makeCylinder(6.0, 4.0, (CRADLE_BASE_X - 0.5, 0.0, 0.0), (1, 0, 0)),
    ]
    # Four ear-screw head & T4 driver access bores from bench bottom up to SEAT_BACK
    for y, z in stack.EAR_YZ:
        cuts.append(
            cq.Solid.makeCylinder(CRADLE_SCREW_POCKET_D / 2.0,
                                  CRADLE_LAND_X - CRADLE_BASE_X + 1.0,
                                  (CRADLE_BASE_X - 0.5, y, z), (1, 0, 0))
        )
    # Anti-rotation +Z witness notch on outside edge (marks blank output station)
    cuts.append(
        _box(CRADLE_BASE_X - 0.5, CRADLE_GUIDE_X + 0.5, -1.0, 1.0, -1.0, 1.0)
        .rotate((0, 0, 0), (1, 0, 0), 45)
        .translate((0.0, 0.0, CRADLE_HALF_YZ))
    )
    return _one(body.cut(*cuts))


def ear_protrusion_cradle_print() -> cq.Solid:
    """Print orientation: flat bench base (X = -13.0) laid on Z = 0, +X pointing +Z."""
    s = ear_protrusion_cradle_drive().rotate((0, 0, 0), (0, 1, 0), -90)
    bb = s.BoundingBox()
    return _one(s.translate((-bb.xmin, -bb.ymin, -bb.zmin)))


def verify_against_vendor_cad() -> dict:
    """Verify clearances against actual J1506 vendor/actuator CAD and screw envelopes."""
    motor = drives.local_shapes()
    stator = motor["stator"]
    seat = stack.seat()
    ear_screws = stack.ear_screws()
    cradle = ear_protrusion_cradle_drive()

    # 1. Cradle must have zero positive overlap with J1506 stator, metal seat, or ear screws
    vol_stator = cradle.intersect(stator).Volume()
    vol_seat = cradle.intersect(seat).Volume()
    vol_ear_screws = sum(cradle.intersect(s).Volume() for s in ear_screws)

    # 2. Cradle must stay strictly below motor ears (X <= 0.25 vs ears X >= 0.75)
    cradle_xmax = cradle.BoundingBox().xmax
    ear_xmin = stack.SEAT_FRONT   # 0.75

    # 3. Verify metal straightedge laid tangent across one ear front face at X = +2.25
    #    clears the Ø16.0 barrel (R=8.00) while spanning the r=9.60 tapped ear hole.
    ear_y, ear_z = stack.EAR_YZ[0]   # (+6.788, +6.788) at 45 deg
    r_hole = math.hypot(ear_y, ear_z)
    # Build a 5 mm wide x 20 mm long x 1.0 mm thick straightedge sitting on X = +2.25
    # tangent at 45 deg, centered at r = 10.6 mm (spans r = 8.1..13.1, clearing R=8.0 barrel by 0.10)
    se = (
        _box(EAR_FRONT_X, EAR_FRONT_X + 1.0, 8.15, 13.15, -10.0, 10.0)
        .rotate((0, 0, 0), (1, 0, 0), 45)
    )
    vol_se_stator = se.intersect(stator).Volume()
    vol_se_nom_screw = sum(se.intersect(s).Volume() for s in ear_screws)
    # Negative control: a 4.24 mm ear screw protrudes +0.24 mm past X=+2.25 and MUST hit straightedge
    long_screw = stack._screw(4.24, stack.SEAT_BACK, False).translate((0.0, ear_y, ear_z))
    vol_se_long_screw = se.intersect(long_screw).Volume()

    # 4. Verify Datum-A seating of all 3 lot screw envelopes in fastener_carrier_use + metal_datum_plate
    carrier = fastener_carrier_use()
    shim = metal_datum_plate()
    vol_carrier_shim = carrier.intersect(shim).Volume()

    # Nominal screw envelopes seated on Datum A (Z = 9.0, tip pointing -Z):
    # M1.6x3 (head Ø2.4x0.5), M1.6x4 (head Ø2.4x0.5), M2x5 (head Ø3.8x1.3)
    lot_specs = [
        ("S1r_M1.6x3", 18.0, 3.0, 1.6, 2.4, 0.5, 7.0),
        ("S2e_M1.6x4", 42.0, 4.0, 1.6, 2.4, 0.5, 6.0),
        ("S5th_M2x5",  66.0, 5.0, 2.0, 3.8, 1.3, 5.0),
    ]
    lot_checks = {}
    for name, xc, length, major_d, head_d, head_h, z_step in lot_specs:
        shank = cq.Solid.makeCylinder(major_d / 2.0, length, (xc, 0.0, SHIM_Z1 - length), (0, 0, 1))
        head = cq.Solid.makeCylinder(head_d / 2.0, head_h, (xc, 0.0, SHIM_Z1), (0, 0, 1))
        screw = shank.fuse(head)
        lot_checks[name] = {
            "carrier_overlap_mm3": round(carrier.intersect(screw).Volume(), 6),
            "shim_overlap_mm3": round(shim.intersect(screw).Volume(), 6),
            "tip_protrusion_below_step_mm": round(z_step - (SHIM_Z1 - length), 3),
        }

    return {
        "cradle_stator_overlap_mm3": round(vol_stator, 6),
        "cradle_seat_overlap_mm3": round(vol_seat, 6),
        "cradle_ear_screws_overlap_mm3": round(vol_ear_screws, 6),
        "cradle_below_ear_gap_mm": round(ear_xmin - cradle_xmax, 3),
        "ear_hole_radius_mm": round(r_hole, 3),
        "straightedge_stator_overlap_mm3": round(vol_se_stator, 6),
        "straightedge_nominal_4mm_screw_overlap_mm3": round(vol_se_nom_screw, 6),
        "straightedge_4p24mm_negative_control_overlap_mm3": round(vol_se_long_screw, 6),
        "carrier_shim_overlap_mm3": round(vol_carrier_shim, 6),
        "lot_datum_a_checks": lot_checks,
    }


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_all(out_dir: Path) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    # Export printable PETG carriers (STL + STEP) and STEP-only metal datum strip
    parts = [
        ("fastener_carrier", fastener_carrier_print(), True),
        ("ear_protrusion_cradle", ear_protrusion_cradle_print(), True),
        ("metal_datum_plate", metal_datum_plate(), False),
    ]
    rows = []
    for name, solid, printable in parts:
        row = gauges.export(name, solid, out_dir, None if not printable else (0, 0, 0))
        if not printable:
            stl_p = out_dir / f"{name}.stl"
            if stl_p.exists():
                stl_p.unlink()
            row.pop("stl", None)
            row.pop("stl_sha256", None)
        rows.append(row)

    # Combined printable plate STL (both PETG carriers side by side, separate watertight bodies)
    m1 = gauges.trimesh.load_mesh(out_dir / "fastener_carrier.stl")
    m2 = gauges.trimesh.load_mesh(out_dir / "ear_protrusion_cradle.stl")
    m2.apply_translation((m1.bounds[1, 0] + 8.0 - m2.bounds[0, 0],
                          m1.bounds[:, 1].mean() - m2.bounds[:, 1].mean(), 0.0))
    plate = gauges.trimesh.util.concatenate([m1, m2])
    plate.merge_vertices()
    gauges.require(plate.body_count == 2 and plate.is_watertight, "Sorting plate mesh defect")
    plate_path = out_dir / "sorting_plate.stl"
    plate.export(plate_path)

    cad_check = verify_against_vendor_cad()
    manifest = {
        "module": "hardware.sorting",
        "contract": CONFIG["schema"],
        "units": "mm",
        "physical_test": False,
        "hardware_fit": "unverified",
        "note": "PETG carriers are workholding only; never depend on 0.05 mm print accuracy. "
                "Measure authentic zero and uncertainty on metal Datum-A strip / metal ear front.",
        "plate_stl": "sorting_plate.stl",
        "plate_stl_sha256": _sha256(plate_path),
        "parts": rows,
        "vendor_cad_verification": cad_check,
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument(
        "--out",
        type=Path,
        default=Path(".work/sorting29"),
        help="Output directory for generated STEP/STL/manifest exports",
    )
    args = parser.parse_args(argv)
    manifest = export_all(args.out)
    print(f"Exported {len(manifest['parts'])} parts + sorting_plate.stl to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
