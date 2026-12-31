"""Repeatable standalone verification & negative-control tests for contour.outboard.

Recomputes elastic load sharing / misalignment overconstraint directly from stiffness.py
AND runs exact 3D multi-ray bay clearance checks (audit_bay_clearances) directly against
the genuine clipped 399-part bay triangle fixture (bay_neighborhood_399.json, bound by
SHA-256 to the archived 399-part GLB and in-repo layout.json). Zero out-of-tree ../out
dependencies and zero skips.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
import trimesh

from contour.outboard.audit_palm import audit_bay_clearances
from contour.outboard.stiffness import run_stiffness_study, solve_elastic_support

PKG_DIR = Path(__file__).resolve().parent
LAYOUT_PATH = PKG_DIR.parent / "cable" / "inputs" / "layout.json"
BAY_FIXTURE_PATH = PKG_DIR / "bay_neighborhood_399.json"


def _load_bay_meshes() -> tuple[dict[str, trimesh.Trimesh], dict, dict]:
    fix = json.loads(BAY_FIXTURE_PATH.read_text())
    layout = json.loads(LAYOUT_PATH.read_text())
    # Verify fixture layout SHA-256 matches current in-repo layout.json
    lay_sha = hashlib.sha256(LAYOUT_PATH.read_bytes()).hexdigest()
    assert fix["source_layout_sha256"] == lay_sha, "bay_neighborhood_399.json stale vs layout.json"
    parts = {
        name: trimesh.Trimesh(
            vertices=np.array(md["vertices"], dtype=float),
            faces=np.array(md["faces"], dtype=int),
            process=False,
        )
        for name, md in fix["meshes"].items()
    }
    return parts, layout, fix


def test_real_399_clearances_and_negative_clash_control():
    parts, layout, _ = _load_bay_meshes()
    bays = audit_bay_clearances(parts, layout)

    # Middle DIP is blocked at +1.40 mm by lead_ring_dip (no pretending adjacent parts are absent)
    assert bays["middle"]["first_blocking_part"] == "lead_ring_dip"
    assert bays["middle"]["axial_clear_to_first_part_mm"] == pytest.approx(1.40, abs=0.02)
    assert bays["middle"]["external_unrecessed_bearing_fits"] is False
    assert bays["middle"]["recessed_MR63ZZ_on_existing_wall_feasible"] is False

    # Other 3 bays match full 399-part GLB raycast clearances
    assert bays["index"]["first_blocking_part"] == "thumb_seat"
    assert bays["index"]["axial_clear_to_first_part_mm"] == pytest.approx(1.04, abs=0.02)
    assert bays["ring"]["first_blocking_part"] == "palm_frame"
    assert bays["ring"]["axial_clear_to_first_part_mm"] == pytest.approx(3.00, abs=0.02)
    assert bays["little"]["first_blocking_part"] == "palm_frame"
    assert bays["little"]["axial_clear_to_first_part_mm"] == pytest.approx(0.80, abs=0.02)

    # All 4 bays reject un-recessed external 2.5+1.5 mm bearing and trigger 5.5 mm negative clash control
    for d in ("middle", "index", "ring", "little"):
        assert bays[d]["external_unrecessed_bearing_fits"] is False
        assert bays[d]["neg_ctrl_oversized_5p5mm_clashes"] is True


def test_perturbed_bay_geometry_shifts_detected_clearance():
    """Negative perturbation test: shifting lead_ring_dip in 3D must change raycast clearance."""
    parts, layout, _ = _load_bay_meshes()
    base = audit_bay_clearances(parts, layout)["middle"]["axial_clear_to_first_part_mm"]

    # Shift lead_ring_dip 0.50 mm closer (-X) toward middle_dip open face (+0.20)
    parts_closer = {k: v.copy() for k, v in parts.items()}
    parts_closer["lead_ring_dip"].apply_translation([-0.50, 0.0, 0.0])
    closer = audit_bay_clearances(parts_closer, layout)["middle"]["axial_clear_to_first_part_mm"]
    assert closer == pytest.approx(base - 0.50, abs=0.02)

    # Negative perturbation: remove lead & harness + shift motor_ring_dip back -> clearance increases
    parts_relieved = {k: v.copy() for k, v in parts.items() if k not in ("lead_ring_dip", "wire_harness_ring_dip")}
    relieved = audit_bay_clearances(parts_relieved, layout)["middle"]
    assert relieved["first_blocking_part"] == "motor_ring_dip"
    assert relieved["axial_clear_to_first_part_mm"] == pytest.approx(3.10, abs=0.02)


def test_elastic_stiffness_overconstraint_and_controls():
    st = run_stiffness_study()

    # Hub ligament check: MR63ZZ (OD 6.0) fits w/ 0.60 mm wall to M1.6 head; MR74ZZ/683ZZ (OD 7.0) fail
    lig = st["drum_hub_ligament_check"]
    assert lig["MR63ZZ"]["fits_inside_5xM16_BC"] is True
    assert lig["MR74ZZ"]["fits_inside_5xM16_BC"] is False
    assert lig["683ZZ"]["fits_inside_5xM16_BC"] is False

    # Equilibrium < 1e-10 on all nominal cases; never implies 100% moment relief on rigid-bolted drum
    for k, v in st["nominal_cases"].items():
        assert v["eq_F_err_N"] < 1e-10, f"{k} eq_F"
        assert v["eq_M_err_Nmm"] < 1e-10, f"{k} eq_M"
    assert st["nominal_cases"]["outboard_rigid_wall_25N_aligned"]["moment_pivot_relief_pct"] < 50.0
    assert st["nominal_cases"]["outboard_thin_strap_middle_25N"]["radial_relief_pct"] < 5.0

    # Negative controls: zero k_out -> zero relief; stiff misaligned -> severe overconstraint spike
    nc = st["negative_controls"]
    assert nc["ctrl_zero_kout_gives_zero_relief"] is True
    assert nc["ctrl_misaligned_stiff_increases_bearing_load"] is True

    # Perturbed misalignment test: doubling -delta_mis strictly increases bearing overload
    r20 = solve_elastic_support(25.0, 25.0, 15e3, 20e6, 4e3, delta_mis=-0.020)
    r60 = solve_elastic_support(25.0, 25.0, 15e3, 20e6, 4e3, delta_mis=-0.060)
    assert abs(r60["R_outboard_N"]) > 2.0 * abs(r20["R_outboard_N"])


def test_no_private_paths_in_source():
    forbidden = ("/home/", "/mnt/", "/Users/", "molinpc", "mac-mini")
    for path in sorted(PKG_DIR.rglob("*")):
        if path.is_file() and path.suffix in (".py", ".md", ".txt", ".json"):
            if path.name == "test_outboard.py":
                continue
            txt = path.read_text(errors="ignore")
            for tok in forbidden:
                assert tok not in txt, f"Forbidden private path token {tok!r} in {path.name}"
