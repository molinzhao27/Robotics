"""Portable verification & negative-control tests for contour.opposition (fork revision 399)."""
import json
import os
from pathlib import Path
import pytest


def _report_path() -> Path:
    if "CONTOUR_OPPOSITION_REPORT" in os.environ:
        return Path(os.environ["CONTOUR_OPPOSITION_REPORT"])
    here = Path(__file__).resolve()
    for parent in here.parents:
        cand = parent / "out" / "opposition_report.json"
        if cand.is_file():
            return cand
    pytest.skip("Set CONTOUR_OPPOSITION_REPORT to verify solved poses")


@pytest.fixture(scope="module")
def report():
    return json.loads(_report_path().read_text())


def test_fork_revision_registration_support_and_outward_winding(report):
    assert report["candidate"] == "fork_revision_399"
    assert report["powered_grip_claimed"] is False
    reg = report["geometry_registration"]
    assert reg["total_glb_geometries"] == 399
    assert reg["rigid_meshes_registered"] >= 270
    assert reg["max_centroid_err_mm"] < 0.15
    assert report["inverted_winding_repaired"] == []
    for solid in (
        "metal_index_distal_tip", "metal_middle_distal_tip", "metal_ring_distal_tip", "metal_little_distal_tip",
        "metal_index_distal_fork", "metal_middle_distal_fork", "metal_ring_distal_fork", "metal_little_distal_fork",
    ):
        assert reg["key_part_err_mm"][solid] < 0.15
        assert reg["key_part_surface_rms_mm"][solid] < 0.15
        assert reg["tip_winding_audit"][solid]["is_volume"]
        assert reg["tip_winding_audit"][solid]["volume_mm3"] > 0.0
    assert reg["key_part_err_mm"]["thumb_ip_pad"] < 0.15
    assert reg["key_part_surface_rms_mm"]["thumb_ip_pad"] < 0.15
    assert reg["tip_winding_audit"]["thumb_ip_pad"]["volume_mm3"] > 0.0
    bom = report["bom_and_name_map_audit"]
    assert bom["verified_hand_part_count"] == 399
    assert bom["same_name_everywhere"] == 383
    assert bom["renamed_in_step"] == 16


def test_old_pinch_index_is_confirmed_negative_control(report):
    ev = report["old_control_pinch_index"]["evaluation"]
    assert ev["target_pair"]["gap_mm"] > 3.0
    assert ev["target_pair"]["load_angle_err_index_deg"] > 15.0 or ev["target_pair"]["pad_axial_opposition_deg"] < 120.0


def test_tip_pair_bare_honest_clearances_and_goal_audit(report):
    ev = report["tip_pair_bare"]["evaluation"]
    ga = report["goal_audit"]
    # Hard safety & registration invariants must always hold
    assert ev["target_pair"]["gap_mm"] > 0.02
    assert ev["rule_breaks"] == []
    assert ev["non_target_clashes"] == []
    assert ev["guard_clearances_mm"]["index_fork_vs_thumb_pad"] > 0.5
    assert ev["guard_clearances_mm"]["index_screw_vs_thumb_pad"] > 1.0
    for wp in report["tip_pair_bare"]["approach_from_rest"]:
        assert wp["rule_breaks"] == [] and wp["non_target_clashes"] == 0
    # Goal audit must honestly report any unmet bare gap/opposition goals (never mask)
    bare_gap_ok = 0.02 <= ev["target_pair"]["gap_mm"] <= 0.12
    bare_opp_ok = ev["target_pair"]["normal_opposition_deg"] >= 170.0
    assert ga["checks"]["bare_gap_in_0p02_0p12mm"] is bare_gap_ok
    assert ga["checks"]["bare_opp_ge_170deg"] is bare_opp_ok
    assert ("bare_gap_in_0p02_0p12mm" in ga["unmet_goals"]) is (not bare_gap_ok)
    assert ("bare_opp_ge_170deg" in ga["unmet_goals"]) is (not bare_opp_ok)


def test_tip_pair_cover_meets_cover_allowance_and_clearances(report):
    ev = report["tip_pair_cover"]["evaluation"]
    assert 1.2 <= ev["target_pair"]["gap_mm"] <= 2.0
    assert ev["target_pair"]["normal_opposition_deg"] >= 170.0
    assert ev["rule_breaks"] == []
    assert ev["non_target_clashes"] == []
    for wp in report["tip_pair_cover"]["approach_from_rest"]:
        assert wp["rule_breaks"] == [] and wp["non_target_clashes"] == 0
