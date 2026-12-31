"""Tests for the HAND20 Slim DF57H cold-fit threading & lever-unmating coupon kit.

Run from hands/hand20 (single-threaded):
    python -m pytest -q qualification/loom_fit/test_loom_fit.py
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import cadquery as cq
import pytest
import trimesh

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.loom_fit import coupon as cp, verify as vf  # noqa: E402


@pytest.fixture(scope="module")
def kit_and_audit(tmp_path_factory):
    out = tmp_path_factory.mktemp("loom_fit_out")
    dims = cp.export_kit(out)
    report = vf.run_audit(out)
    return out, dims, report


def test_genuine_boolean_subset_identity(kit_and_audit):
    _, _, report = kit_and_audit
    for name, check in report["subset_identity"].items():
        assert check["pass"], f"{name} has geometry outside canonical Slim solid: {check}"


def test_plug_dummies_exact_max_dimensions_and_wire_tray():
    for i in range(1, 6):
        s = cp.build_plug_dummy(i)
        b = s.BoundingBox()
        assert (b.xlen, b.ylen, b.zlen) == pytest.approx(cp.DF57H_MAX, abs=1e-4)
        # 4 x Ø0.63 mm wires laid flat in one layer fit inside the dorsal rear tray (Z <= 1.35 mm).
        # Four wires at 0.63 mm OD = 2.52 mm wide (and 4.23 mm at 1.2 mm pitch), height 0.63 mm.
        wire_bundle = cq.Solid.makeBox(4.20, 2.20, cp.WIRE_OD, (-2.10, -2.40, 1.35 - cp.WIRE_OD))
        assert s.intersect(wire_bundle).Volume() < 1e-4

    nogo = cp.build_plug_nogo()
    nb = nogo.BoundingBox()
    assert (nb.xlen, nb.ylen, nb.zlen) == pytest.approx(cp.NOGO_DIMS, abs=1e-4)


def test_full_real_interposer_pcb_fits_coupon(kit_and_audit):
    _, _, report = kit_and_audit
    fit = report["full_wrist_interposer_pcb_fit"]
    assert fit["pass"], f"Real wrist_interposer failed to seat on little_drop_coupon: {fit}"
    assert fit["overlap_mm3"] == 0.0
    assert fit["gap_to_towers_mm"] == pytest.approx(0.50, abs=0.005)


def test_d5_little_drop_passes_and_matches_full_palm(kit_and_audit):
    _, _, report = kit_and_audit
    d5 = report["d5_little_drop"]
    for row in d5["vertical_board_on_yaw115"]:
        assert row["coupon_overlap_mm3"] == 0.0
        assert row["board_overlap_mm3"] == 0.0
        # Coupon reproduces the full Slim palm clearance at the little drop (no enlargement).
        assert row["coupon_gap_mm"] == pytest.approx(row["full_palm_gap_mm"], abs=0.005)
        assert row["board_datum_gap_mm"] == pytest.approx(row["full_board_gap_mm"], abs=0.005)

    assert d5["staged_board_off_yaw90"]["pass"]
    assert d5["staged_board_off_yaw90"]["coupon_gap_mm"] == pytest.approx(
        d5["staged_board_off_yaw90"]["full_palm_gap_mm"], abs=0.005
    )
    assert d5["dorsal_turn_z7p5"]["pass_guard_off"]
    assert d5["dorsal_turn_z7p5"]["blocked_guard_on"]
    assert d5["palmar_turn_z_minus13p5"]["pass"]


def test_d5_negative_controls_must_fail(kit_and_audit):
    _, _, report = kit_and_audit
    neg = report["d5_little_drop"]["negative_controls"]
    for name, check in neg.items():
        assert check["rejected"], f"Negative control {name} failed to reject: {check}"


def test_d6_wrist_duct_passes_and_matches_full_palm(kit_and_audit):
    _, _, report = kit_and_audit
    d6 = report["d6_wrist_duct"]
    for row in d6["staged_high_ride_over_4_flat_bundles"]:
        assert row["coupon_overlap_mm3"] == 0.0
        assert row["bundles_overlap_mm3"] == 0.0
        assert row["coupon_gap_mm"] == pytest.approx(row["full_palm_gap_mm"], abs=0.005)
    assert d6["shifted_fallback_y_minus1"]["pass"]
    assert d6["shifted_fallback_y_minus1"]["coupon_gap_mm"] == pytest.approx(
        d6["shifted_fallback_y_minus1"]["full_palm_gap_mm"], abs=0.005
    )


def test_d6_negative_controls_must_fail(kit_and_audit):
    _, _, report = kit_and_audit
    neg = report["d6_wrist_duct"]["negative_controls"]
    for name, check in neg.items():
        assert check["rejected"], f"D6 negative control {name} failed to reject: {check}"


def test_worthwhile_vs_full_palm(kit_and_audit):
    _, dims, _ = kit_and_audit
    w = dims["worthwhile_comparison"]
    assert w["volume_ratio_vs_full_palm"] < 0.45
    assert w["brass_inserts_required_kit"] == 0
    assert w["brass_inserts_required_full_palm"] == 24


def test_exported_step_stl_and_kobra_plate_readback(kit_and_audit):
    out, dims, report = kit_and_audit
    assert report["overall_pass"]

    # Plate fits Kobra X 260 x 260 mm bed flat at Z = 0 with all 13 bodies watertight.
    pa = report["print_audit"]["plate_kobra_x_petg_0p4"]
    assert pa["fits_kobra_x_260"]
    assert pa["watertight"]
    assert pa["body_count"] == len(dims["parts"]) == 13
    assert pa["first_layer_body_count"] == len(dims["parts"]) == 13
    assert abs(pa["zmin_mm"]) < 1e-3

    # Every individual STEP is a single valid solid and every STL is watertight at Z = 0
    # with exactly 1 connected Layer-1 bed footprint (prevents 14 toolpath bodies for 13 STLs).
    for item in dims["parts"]:
        step_shape = cq.importers.importStep(str(out / item["step"])).val()
        assert step_shape.isValid() and len(step_shape.Solids()) == 1
        stl_mesh = trimesh.load(out / item["stl"])
        assert stl_mesh.is_watertight and stl_mesh.is_winding_consistent
        assert abs(stl_mesh.bounds[0, 2]) < 1e-3
        assert report["print_audit"][item["name"]]["bed_contact_mm2"] > 8.0
        assert report["print_audit"][item["name"]]["first_layer_body_count"] == 1

    # Ensure zero personal or absolute home paths leaked into dimensions.json, manifest.json, or evidence.json.
    home_str = Path.home().as_posix()
    for fname in ("dimensions.json", "manifest.json", "evidence.json"):
        text = (out / fname).read_text()
        assert home_str not in text and ":\\" not in text


def test_support_free_layer_cantilever_audit(kit_and_audit):
    _, _, report = kit_and_audit
    lc_audit = report["print_audit"]["little_drop_coupon"]
    # Previously slicer flagged 4.27 mm @ z=1.32, 3.42 mm @ z=2.92, 2.36 mm @ z=7.72,
    # and coplanar z=2.200 mm floor top on Layer 14 (z=2.28 mm, 12.243 + 1.797 mm^2).
    assert lc_audit["max_overhang_reach_mm"] <= 0.50
    assert lc_audit["coplanar_face_count"] == 0
    assert lc_audit["min_midlayer_dz_mm"] >= 0.015
    for pz in ("z_1.32", "z_2.92", "z_7.72"):
        assert lc_audit["probe_z_reaches_mm"][pz] <= 0.25
    # Guard, board datums, spacers, and all plug dummies/nogo have <= 0.25 mm reach.
    for name in (
        "guard_slice_j10", "board_datum_proxy", "board_datum_real_j10",
        "board_spacer_1", "board_spacer_2", "plug_nogo",
        *(f"plug_dummy_{i}" for i in range(1, 6)),
    ):
        assert report["print_audit"][name]["max_overhang_reach_mm"] <= 0.25


def test_plug_dummy_chamfer_marks_pin_1_on_both_rows():
    """The chamfer is at (-X, +Y) as printed, so a plug turned round for J6..J10 shows it at (+X, -Y)."""
    dummy = cp.build_plug_dummy(5)
    w, l, h = cp.DF57H_MAX
    probe = lambda x, y: cq.Solid.makeBox(.1, .1, .1, (x - .05, y - .05, h / 2))
    solid = lambda shape, sx, sy: shape.intersect(probe(sx * (w/2 - .1), sy * (l/2 - .1))).Volume() > 5e-4
    corners = [(-1, 1), (1, 1), (1, -1), (-1, -1)]
    assert [c for c in corners if not solid(dummy, *c)] == [(-1, 1)]
    turned = dummy.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180)
    assert [c for c in corners if not solid(turned, *c)] == [(1, -1)]
