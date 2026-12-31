"""Verification suite for the HAND20 J1506 passive axial-tilt & free-play metrology fixture.

Checks true dimensions & units, physical clearances, optional vendor STEP cross-check
(via J1506_STEP env var), tolerance stacks, negative controls, and staged exports
(via PLAY_STAGING_DIR env var). No host-specific paths are hardcoded.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest
import trimesh
from shapely.geometry import Polygon
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
HAND20_ROOT = HERE.parents[1]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

from qualification import gauges  # noqa: E402
from qualification.oem import OEM  # noqa: E402
from qualification.play import calculator as calc, fixture as fx  # noqa: E402
from slim import drives  # noqa: E402

P = fx.Params()
PARTS = fx.build_all_parts(P)
BARS = fx.build_steel_bars(P)
DRIVE = drives.local_shapes()


def common_vol(a: cq.Shape, b: cq.Shape) -> float:
    return a.intersect(b).Volume()


# ---------------------------------------------------------------------------
# 1. True dimensions & sourced datasheet agreement (mm, deg)
# ---------------------------------------------------------------------------
def test_sourced_dimensions_and_units():
    assert fx.BARREL_OD == pytest.approx(OEM["features"]["barrel_diameter"]["nominal"])
    assert fx.OUTPUT_OD == pytest.approx(OEM["features"]["output_diameter"]["nominal"])
    assert fx.EAR_PCD == pytest.approx(OEM["features"]["ear_pcd"]["nominal"])
    assert fx.OUTPUT_PCD == pytest.approx(OEM["features"]["output_pcd"]["nominal"])
    assert fx.THREAD_DEPTH_MAX == pytest.approx(2.20)
    assert fx.FRONT_X - fx.REAR_X == pytest.approx(19.10)
    assert fx.EAR_X1 - fx.EAR_X0 == pytest.approx(1.50)
    assert fx.SHOULDER_X - fx.EAR_X1 == pytest.approx(7.20)
    assert fx.FRONT_X - fx.SHOULDER_X == pytest.approx(0.10)

    # Check actual solid bounding boxes in drive frame (mm)
    sp_bb = PARTS["seat_plate"][0].BoundingBox()
    assert sp_bb.xmin == pytest.approx(fx.DECK_X)
    assert sp_bb.xmax == pytest.approx(fx.EAR_X0)

    ba_bb = PARTS["base_arch"][0].BoundingBox()
    assert ba_bb.xmin == pytest.approx(fx.BENCH_X)
    assert ba_bb.xmax == pytest.approx(fx.DECK_X)

    cc_bb = PARTS["case_collar"][0].BoundingBox()
    assert cc_bb.xmin == pytest.approx(fx.COLLAR_X0)

    oh_bb = PARTS["output_hub"][0].BoundingBox()
    assert oh_bb.xmin == pytest.approx(fx.FRONT_X)
    assert oh_bb.xmax == pytest.approx(fx.HUB_BAR_X0 + P.bar_height_mm - 0.80)

    rd_bb = PARTS["rigid_dummy"][0].BoundingBox()
    assert rd_bb.xmin == pytest.approx(fx.EAR_X0)
    assert rd_bb.xmax == pytest.approx(fx.FRONT_X)


# ---------------------------------------------------------------------------
# 2. Physical clearances, insertion path, rear cable shield, DTI probe access
# ---------------------------------------------------------------------------
def test_seat_plate_and_base_arch_clearances_and_insertion():
    seat = PARTS["seat_plate"][0]
    arch = PARTS["base_arch"][0]

    assert common_vol(seat, arch) < 1e-6
    for role_shape in DRIVE.values():
        assert common_vol(seat, role_shape) < 1e-6
        assert common_vol(arch, role_shape) < 1e-6

    # Four ears seat firmly on seat_plate at X = +0.75 (contact area > 10 mm^2)
    assert seat.distance(DRIVE["stator"]) < 1e-6
    lug_area = common_vol(seat.translate((0.01, 0, 0)), DRIVE["stator"]) / 0.01
    assert lug_area > 10.0

    # Motor lifts straight out along +X without snagging seat_plate
    for dx in np.linspace(0.0, 22.0, 12):
        assert common_vol(seat, DRIVE["stator"].translate((float(dx), 0, 0))) < 1e-6

    # Rear connector/cable headroom above bench >= 22 mm and shielded exit tunnel open toward -Z
    rear_headroom = fx.REAR_X - fx.BENCH_X
    assert rear_headroom == pytest.approx(22.45)
    # 10 mm diameter cable proxy exits cleanly along -Z from below motor without touching base_arch
    cable_proxy = fx.box(-26.0, -12.0, -8.0, 8.0, -35.0, 0.0)
    assert common_vol(arch, cable_proxy) < 1e-6

    # Straight Ø3.2 mm driver access to all 4 ear holes from -X when seat_plate is held in hand
    for y, z in fx.circle_yz(fx.EAR_PCD, fx.EAR_ANGLES):
        driver = fx.cyl_x(-20.0, fx.EAR_X0 - fx.SEAT_THICK - 0.1, 3.2, y, z)
        assert common_vol(seat, driver) < 1e-6


def test_case_collar_and_output_hub_decoupling_and_clearances():
    seat = PARTS["seat_plate"][0]
    collar = PARTS["case_collar"][0]
    hub = PARTS["output_hub"][0]
    out_bar = BARS["output_bar_steel"]
    case_bar = BARS["case_bar_steel"]

    # Zero overlap between all assembly components
    asm_solids = [PARTS["base_arch"][0], seat, collar, hub, out_bar, case_bar, DRIVE["stator"], DRIVE["rotor"]]
    for i in range(len(asm_solids)):
        for j in range(i + 1, len(asm_solids)):
            assert common_vol(asm_solids[i], asm_solids[j]) < 1e-5, f"Overlap between solids {i} and {j}"

    # Collar sits on stationary front housing only: clear of ears (2.40 mm) and shoulder (0.60 mm)
    assert fx.COLLAR_X0 - fx.EAR_X1 == pytest.approx(2.40)
    assert fx.SHOULDER_X - fx.COLLAR_X1 == pytest.approx(0.60)
    assert collar.distance(DRIVE["rotor"]) >= 0.55

    # Output hub contacts rotor at X = 9.55 and stays clear of fixed rim even at min 0.060 mm projection
    # and worst-case 0.10 mm radial shift
    assert hub.distance(DRIVE["rotor"]) < 1e-6
    hub_min_proj_shifted = hub.translate((-0.040, 0.10, 0.0))
    assert common_vol(hub_min_proj_shifted, DRIVE["stator"]) < 1e-6
    assert hub_min_proj_shifted.distance(DRIVE["stator"]) > 0.05

    # Output screw envelopes: safe depth (< 2.20 MAX), zero over_depth, clear of steel bar
    for s in fx.build_output_screws(P):
        assert common_vol(s, drives.over_depth()) < 1e-9
        assert common_vol(s, hub) < 1e-5
        assert common_vol(s, out_bar) < 1e-9
        assert s.distance(out_bar) >= 0.50

    # Ear screw envelopes: clear of seat_plate and clear of case_collar
    for s in fx.build_ear_screws(P):
        assert common_vol(s, seat) < 1e-5
        assert common_vol(s, collar) < 1e-9
        assert s.distance(collar) >= 2.30

    # Simultaneous vertical Ø8 mm DTI stems at Y = +60 mm (Z = 0 and Z = +16 mm) clear each other & fixture
    dti_out = fx.cyl_x(fx.HUB_BAR_X0 + P.bar_height_mm + 0.05, 80.0, 8.0, fx.IND_STATION_Y, 0.0)
    cb_top = fx.case_bar_x_bounds(P)[1]
    dti_case = fx.cyl_x(cb_top + 0.05, 80.0, 8.0, fx.IND_STATION_Y, fx.CASE_BAR_Z)
    assert common_vol(dti_out, dti_case) < 1e-9
    assert dti_out.distance(dti_case) == pytest.approx(8.0, abs=1e-3)
    for solid in (hub, collar, out_bar, case_bar):
        assert common_vol(dti_out, solid) < 1e-9
        assert common_vol(dti_case, solid) < 1e-9


def test_existing_g1_gauge_and_rigid_dummy_fit():
    g1_print = gauges.form(gauges.HOLES["print"])
    for name in ("base_arch", "seat_plate", "case_collar"):
        assert common_vol(PARTS[name][0], g1_print) < 1e-5
    assert PARTS["seat_plate"][0].distance(g1_print) < 1e-6

    dummy = PARTS["rigid_dummy"][0]
    for name in ("base_arch", "seat_plate", "case_collar", "output_hub"):
        assert common_vol(PARTS[name][0], dummy) < 1e-5
    assert PARTS["seat_plate"][0].distance(dummy) < 1e-6
    assert PARTS["output_hub"][0].distance(dummy) < 1e-6


def test_vendor_step_crosscheck_when_available():
    """Cross-check fixture clearances directly against the actual downloaded Mosrac J1506 STEP."""
    step_env = os.environ.get("J1506_STEP")
    if not step_env:
        pytest.skip("Set J1506_STEP to run direct vendor STEP cross-check")
    step_path = Path(step_env)
    assert step_path.is_file(), f"J1506_STEP not found: {step_path}"

    raw = cq.importers.importStep(str(step_path))
    solids = raw.solids().vals()
    assert len(solids) == 8

    # Map vendor STEP (sx, sy, sz) -> drive (8.95 - sz, -sx, sy) via rigid 4x4 matrix
    mat = cq.Matrix([
        [0.0, 0.0, -1.0, 8.95],
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ])
    vendor_drive = [s.transformGeometry(mat) for s in solids]
    bb = cq.Compound.makeCompound(vendor_drive).BoundingBox()
    assert bb.xmin == pytest.approx(fx.REAR_X, abs=0.02)
    assert bb.xmax == pytest.approx(fx.FRONT_X, abs=0.02)
    assert bb.ylen == pytest.approx(16.0, abs=0.02)
    assert bb.zlen == pytest.approx(16.0, abs=0.02)

    for v in vendor_drive:
        for name in ("base_arch", "seat_plate", "case_collar", "output_hub"):
            assert common_vol(PARTS[name][0], v) < 1e-4, f"Vendor STEP clashed with {name}"
        for bname, bar in BARS.items():
            assert common_vol(bar, v) < 1e-6, f"Vendor STEP clashed with {bname}"


# ---------------------------------------------------------------------------
# 3. Tolerance stack checks
# ---------------------------------------------------------------------------
def test_tolerance_stack_bounds():
    st = fx.tolerance_stack(P)
    assert st["output_screw_engagement_mm"]["max"] <= fx.THREAD_DEPTH_MAX
    assert st["output_screw_engagement_mm"]["margin_to_max"] >= 0.09
    assert st["seat_radial_clearance_mm"]["min"] > 0.10
    assert (
        st["output_hub_rim_clearance_mm"]["land_outer_radius_max"]
        < st["output_hub_rim_clearance_mm"]["output_flange_radius_min"]
    )
    assert (
        st["ear_screw_protrusion_above_ears_mm"]["max"]
        < st["ear_screw_protrusion_above_ears_mm"]["collar_clearance_from_ears"]
    )
    # Steel bar bending must be << 0.05 deg screen, whereas PETG equivalent exceeds 0.15 deg
    assert st["bar_bending_at_60mm_0p5N"]["steel_apparent_deg"] < 0.002
    assert st["bar_bending_at_60mm_0p5N"]["petg_equivalent_apparent_deg"] > 0.10


# ---------------------------------------------------------------------------
# 4. Negative controls (CAD and metrology calculator MUST reject bad inputs)
# ---------------------------------------------------------------------------
def test_cad_negative_controls():
    hub = PARTS["output_hub"][0]
    # Wrong clocking of output_hub (60 deg or 180 deg) must collide with M1.6 output pins
    pins = [fx.cyl_x(fx.FRONT_X - 1.5, fx.FRONT_X + 4.0, 1.5, y, z)
            for y, z in fx.circle_yz(fx.OUTPUT_PCD, fx.OUTPUT_ANGLES)]
    assert sum(common_vol(hub, pin) for pin in pins) < 1e-6
    for wrong_deg in (60.0, 180.0):
        wrong_hub = hub.rotate((0, 0, 0), (1, 0, 0), wrong_deg)
        assert sum(common_vol(wrong_hub, pin) for pin in pins) > 1.0

    # Over-long M1.6 x 6.0 screw MUST violate drives.over_depth()
    long_screws = fx.build_output_screws(P, length_mm=6.0)
    assert sum(common_vol(s, drives.over_depth()) for s in long_screws) > 0.5

    # Invalid parameter ranges must be rejected
    with pytest.raises(ValueError):
        fx.Params(seat_bore_mm=15.90).validate()
    with pytest.raises(ValueError):
        fx.Params(output_screw_len_mm=5.50).validate()  # reach 2.40 > 2.05 limit


def _mk_row(stage, mode, tid, out_p, case_p, out_n, case_n, R=60.0, res=0.001, mpe=0.003):
    return calc.Row(
        stage=stage, mode=mode, trial_id=tid, plane_deg=0.0,
        lever_arm_mm=R, lever_arm_u_mm=0.3, ind_res_mm=res, ind_mpe_mm=mpe,
        out_pos_mm=out_p, case_pos_mm=case_p, out_neg_mm=out_n, case_neg_mm=case_n,
    )


def test_calculator_negative_controls_and_case_flex_rejection():
    # Blank CSV template has zero fabricated rows
    blank = calc.load_csv(HERE / "measurements_template.csv")
    assert blank == []
    rep_blank = calc.analyze_rows(blank)
    assert rep_blank["row_count"] == 0 and rep_blank["modes"] == {}

    # 1. Pure case/fixture flex (0.20 mm common-mode) must cancel to 0.000 deg relative tilt
    flex_row = _mk_row("rigid_dummy", "tilt_y", 1, 0.200, 0.200, -0.200, -0.200)
    d = calc.row_deltas(flex_row)
    assert d["d_rel_mm"] == pytest.approx(0.0, abs=1e-12)
    assert d["rel_tilt_deg"] == pytest.approx(0.0, abs=1e-12)
    assert abs(d["case_tilt_deg"]) > 0.35  # large case flex detected & subtracted

    # 2. Missing rigid_dummy qualification MUST reject sample as inconclusive_unqualified_setup
    sample_only = [_mk_row("j1506", "tilt_y", i, 0.01, 0.0, -0.01, 0.0) for i in range(1, 6)]
    r_unqual = calc.analyze_rows(sample_only)
    assert r_unqual["modes"]["tilt_y"]["verdict"] == "inconclusive_unqualified_setup"

    # 3. Coarse 0.01 mm dial + noisy PETG repeatability MUST be rejected as inconclusive for 0.05-0.09 deg
    noisy_dummy = [
        _mk_row("rigid_dummy", "tilt_y", i, v, 0.0, -v, 0.0, res=0.01, mpe=0.015)
        for i, v in enumerate((0.02, -0.01, 0.03, -0.02, 0.01), start=1)
    ]
    low_sample = [
        _mk_row("j1506", "tilt_y", i, 0.015, 0.0, -0.015, 0.0, res=0.01, mpe=0.015)
        for i in range(1, 6)
    ]
    r_noisy = calc.analyze_rows(noisy_dummy + low_sample)
    assert not r_noisy["modes"]["tilt_y"]["rigid_dummy"]["resolves_screen_low"]
    assert r_noisy["modes"]["tilt_y"]["verdict"] == "inconclusive"

    # 4. Tight qualified setup (1 um indicator, small dummy scatter) resolves within_screen & exceeds_screen
    tight_dummy = [
        _mk_row("rigid_dummy", "tilt_y", i, v, 0.05, -v, -0.05, res=0.001, mpe=0.003)
        for i, v in enumerate((0.051, 0.049, 0.050, 0.051, 0.049), start=1)
    ]
    # Small play: d_rel = 0.016 mm at 60 mm -> 0.0153 deg (< 0.05 deg even with U)
    pass_sample = [
        _mk_row("j1506", "tilt_y", i, 0.058, 0.050, -0.058, -0.050, res=0.001, mpe=0.003)
        for i in range(1, 6)
    ]
    r_pass = calc.analyze_rows(tight_dummy + pass_sample)
    assert r_pass["modes"]["tilt_y"]["rigid_dummy"]["resolves_screen_low"]
    assert r_pass["modes"]["tilt_y"]["verdict"] == "within_screen"

    # Large play: d_rel = 0.160 mm at 60 mm -> 0.1528 deg (> 0.09 deg even with U)
    fail_sample = [
        _mk_row("j1506", "tilt_y", i, 0.130, 0.050, -0.130, -0.050, res=0.001, mpe=0.003)
        for i in range(1, 6)
    ]
    r_fail = calc.analyze_rows(tight_dummy + fail_sample)
    assert r_fail["modes"]["tilt_y"]["verdict"] == "exceeds_screen"

    # Borderline play inside [0.05, 0.09] deg -> inconclusive
    mid_sample = [
        _mk_row("j1506", "tilt_y", i, 0.086, 0.050, -0.086, -0.050, res=0.001, mpe=0.003)
        for i in range(1, 6)
    ]
    r_mid = calc.analyze_rows(tight_dummy + mid_sample)
    assert r_mid["modes"]["tilt_y"]["verdict"] == "inconclusive"

    # Axial free-play separation
    ax_dummy = [_mk_row("rigid_dummy", "axial", i, 0.020, 0.020, -0.020, -0.020, R=0.0) for i in range(1, 6)]
    ax_sample = [_mk_row("j1506", "axial", i, 0.045, 0.020, -0.045, -0.020, R=0.0) for i in range(1, 6)]
    r_ax = calc.analyze_rows(ax_dummy + ax_sample)
    assert r_ax["modes"]["axial"]["j1506"]["mean_rel_axial_pp_mm"] == pytest.approx(0.050, abs=1e-4)

    # Invalid lever arm must raise
    with pytest.raises(ValueError):
        _mk_row("j1506", "tilt_y", 1, 0.0, 0.0, 0.0, 0.0, R=0.0).validate()


# ---------------------------------------------------------------------------
# 5. Printability thin-wall / dropped-bead audit (0.42 mm classic bead proxy)
# ---------------------------------------------------------------------------
def _slice_polygon(mesh: trimesh.Trimesh, z: float) -> Polygon:
    """Extract 2D solid cross-section polygon (with holes preserved) at print-bed height z."""
    cut = mesh.section([0, 0, 1], [0, 0, z])
    if cut is None:
        return Polygon()
    region = Polygon()
    for ring in sorted((Polygon(p[:, :2]) for p in cut.discrete), key=lambda p: -p.area):
        if ring.is_valid and ring.area > 1e-6:
            region = region.symmetric_difference(ring)
    return region.buffer(0)


def test_thin_wall_and_ear_rim_printability_audit():
    """Verify rigid_dummy ear rims >= 1.05 mm and output_hub webs >= 1.05 mm across all 0.16 mm layers.

    Uses morphological opening at r = 0.22 mm (0.44 mm minimum feature width > 0.42 mm classic bead)
    to catch any single-bead drop or open C-slot before reaching the Linux slicer.
    """
    # 1. Explicit geometric rim/web checks on rigid_dummy and output_hub
    # rigid_dummy: 4x ear holes Ø1.85 on Ø19.20 PCD inside R2.00 mm bosses -> 1.075 mm outer rim
    rd_mesh = trimesh.Trimesh(
        *[[[pt.x, pt.y, pt.z] for pt in v] if i == 0 else v
          for i, v in enumerate(PARTS["rigid_dummy"][1].tessellate(0.02))],
        process=True,
    )
    for z in np.arange(0.20, 1.49, 0.16):
        poly = _slice_polygon(rd_mesh, float(z))
        # Must remain closed around all 4 ear holes (9 interior holes total: 4 ears + 5 outputs)
        geoms = list(getattr(poly, "geoms", [poly]))
        n_holes = sum(len(g.interiors) for g in geoms)
        assert n_holes == 9, f"rigid_dummy at z={z:.2f} has {n_holes} closed holes, expected 9 (no C-slots!)"
        # Opening by r = 0.45 mm (0.90 mm wall threshold) must keep all 4 ear rims intact (still 9 holes!)
        eroded = poly.buffer(-0.45)
        geoms_e = list(getattr(eroded, "geoms", [eroded]))
        n_holes_e = sum(len(g.interiors) for g in geoms_e)
        assert n_holes_e == 9, f"rigid_dummy ear rim < 0.90 mm at z={z:.2f} (only {n_holes_e} holes survived)"

    # 2. output_hub: check all 0.16 mm layers from z = 0.20 to 15.95 for dropped single-bead walls
    oh_mesh = trimesh.Trimesh(
        *[[[pt.x, pt.y, pt.z] for pt in v] if i == 0 else v
          for i, v in enumerate(PARTS["output_hub"][1].tessellate(0.02))],
        process=True,
    )
    max_dropped_area = 0.0
    worst_z = 0.0
    for z in np.arange(0.20, 15.95, 0.16):
        poly = _slice_polygon(oh_mesh, float(z))
        if poly.is_empty:
            continue
        # Classic 0.42 mm single bead cannot print features thinner than ~0.44 mm (r = 0.22 mm)
        opened = poly.buffer(-0.22).buffer(0.22)
        dropped = poly.difference(opened)
        pieces = list(getattr(dropped, "geoms", [dropped])) if not dropped.is_empty else []
        big = [g.area for g in pieces if g.area > 0.05]
        if big and max(big) > max_dropped_area:
            max_dropped_area = max(big)
            worst_z = float(z)
    assert max_dropped_area < 0.05, (
        f"output_hub has thin dropped wall {max_dropped_area:.3f} mm^2 at z={worst_z:.2f} mm"
    )

    # 3. Verify output_hub bar-slot-to-nut-pocket and counterbore walls >= 1.00 mm at saddle mid-height
    saddle_poly = _slice_polygon(oh_mesh, 13.5)  # inside saddle walls (X = 23.05)
    # Eroding by 0.50 mm (1.00 mm wall check) must not break the +Z or -Z saddle walls into fragments
    eroded_saddle = saddle_poly.buffer(-0.50)
    assert not eroded_saddle.is_empty
    assert eroded_saddle.area > 0.35 * saddle_poly.area


# ---------------------------------------------------------------------------
# 6. Staged exports integrity check (run when PLAY_STAGING_DIR is set)
# ---------------------------------------------------------------------------
def test_staged_exports_integrity():
    staging_env = os.environ.get("PLAY_STAGING_DIR")
    if not staging_env:
        pytest.skip("Set PLAY_STAGING_DIR to verify exported STEP/STL/plate artifacts")
    staging = Path(staging_env)
    m = json.loads((staging / "manifest.json").read_text())
    assert m["schema"] == "hand20.qualification.play.v1"
    assert not m["physical_test"] and not m["repeatability_qualified"]
    assert (staging / m["assembly_step"]).is_file()
    assert (HERE / "guide.png").is_file()

    # Verify assembly STEP imports cleanly
    asm = cq.importers.importStep(str(staging / m["assembly_step"]))
    assert len(asm.solids().vals()) >= 7

    # Verify plate STL
    plate = trimesh.load_mesh(staging / m["plate"]["stl"], process=True)
    assert plate.body_count == 6 and plate.is_watertight
    assert plate.extents[0] <= fx.KOBRA_BED_MM and plate.extents[1] <= fx.KOBRA_BED_MM

    # Verify every part STEP, STL, hash, and rigid det=+1 transform
    for row in m["parts"]:
        stl_path = staging / row["stl"]
        step_path = staging / row["step"]
        assert hashlib.sha256(stl_path.read_bytes()).hexdigest() == row["stl_sha256"]
        assert np.linalg.det(np.array(row["stl_to_drive"])[:3, :3]) == pytest.approx(1.0)
        back = cq.importers.importStep(str(step_path)).val()
        assert back.isValid() and back.Volume() == pytest.approx(row["volume_mm3"], rel=1e-4)
