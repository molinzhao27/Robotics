"""Compact unit & negative-control tests for slim.simulation.search."""
from slim.simulation import grasp, rig as rigs
from slim.simulation.comparative import clean_grasp_verdict
from slim.simulation.search.geometry import classify_part
from slim.simulation.search.pipeline import clean_pad_verdict, generate_candidates


def test_part_classification_separates_soft_pads_rigid_tips_and_hard_parts():
    assert classify_part("plate_index_dip_cup", "mechanical", "Cast elastomer, nominal Shore A 40 soft warm white") == "soft_elastomer_pad"
    assert classify_part("plate_index_dip_cup", "mechanical", "TPU 95A") == "soft_elastomer_pad"
    assert classify_part("thumb_ip_pad", "mechanical", "Polyurethane elastomer, nominal Shore A 40") == "soft_elastomer_pad"
    assert classify_part("plate_palm_grip", "mechanical", "TPU 95A") == "soft_elastomer_pad"
    assert classify_part("plate_thumb_ip_shell", "mechanical", "PA12") == "shell"
    assert classify_part("plate_index_dip_nail", "mechanical", "PA12") == "forbidden"
    assert classify_part("plate_thumb_mcp_back", "mechanical", "PA12") == "forbidden"
    assert classify_part("drive_index_dip_stator", "mechanical", "SUS304 / motor assembly") == "forbidden"
    assert classify_part("index_mcp_screw_1", "mechanical", "SUSXM7 stainless steel") == "forbidden"
    # Underlying bare tip on Plate must remain forbidden
    assert classify_part("index_dip_tip", "mechanical", "PETG") == "forbidden"
    # On bare mechanism, rigid PETG tip is explicitly intended_rigid_tip (NOT soft_elastomer_pad)
    assert classify_part("index_dip_tip", "mechanism", "PETG") == "intended_rigid_tip"
    assert classify_part("thumb_ip_pad", "mechanism", "Polyurethane elastomer, nominal Shore A 40") == "soft_elastomer_pad"
    # Bare metal link and unknown material fail closed to forbidden
    assert classify_part("thumb_ip_blade", "mechanism", "7075-T6 aluminium") == "forbidden"
    assert classify_part("index_dip_tip", "mechanism", "unrecognized_material") == "forbidden"


def test_clean_pad_verdict_negative_controls():
    base_ta = {
        "contact_hygiene": {
            "screw_head_contact": False,
            "fixture_contact": False,
            "nail_contact": False,
            "backing_or_hardware_contact": False,
            "backing_or_hardware_parts": {},
            "flank_or_shell_parts": {},
            "other_hard_part_contact": False,
            "other_hard_parts": {},
            "unknown_material_contact": False,
            "unknown_material_parts": {},
            "pure_soft_elastomer": True,
            "soft_elastomer_share": 1.0,
            "intended_rigid_tip_share": 0.0,
            "other_hard_part_share": 0.0,
            "unknown_material_share": 0.0,
        },
        "path": {"new_part_contacts": []},
    }
    ok, reasons = clean_pad_verdict({"retained": True, "self_overlap_mm": 0.0}, base_ta)
    assert ok and reasons == []
    gv = clean_grasp_verdict({"retained": True, "self_overlap_mm": 0.0}, base_ta)
    assert gv["clean_soft_pad_grasp"] is True

    # Reject wedged stator even if MuJoCo retained
    ta_stator = {**base_ta, "contact_hygiene": {
        **base_ta["contact_hygiene"],
        "backing_or_hardware_contact": True,
        "backing_or_hardware_parts": {"drive_index_dip_stator": 0.47},
        "pure_soft_elastomer": False,
    }}
    ok, reasons = clean_pad_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_stator)
    assert not ok and any("backing_or_stator" in r for r in reasons)

    # Reject shell hijack > 25%
    ta_shell = {**base_ta, "contact_hygiene": {
        **base_ta["contact_hygiene"],
        "flank_or_shell_parts": {"plate_thumb_ip_shell": 0.48},
        "pure_soft_elastomer": False,
    }}
    ok, reasons = clean_pad_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_shell)
    assert not ok and any("shell_hijack" in r for r in reasons)

    # Reject hard self-interference
    ta_clash = {**base_ta, "path": {"new_part_contacts": [{"parts": ["a", "b"], "first_s": 1.0}]}}
    ok, reasons = clean_pad_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_clash)
    assert not ok and any("hard_interference" in r for r in reasons)

    # Reject unknown material (fail-closed)
    ta_unk = {**base_ta, "contact_hygiene": {
        **base_ta["contact_hygiene"],
        "unknown_material_contact": True,
        "unknown_material_parts": {"index_dip_tip": 0.5},
        "unknown_material_share": 0.5,
        "pure_soft_elastomer": False,
    }}
    ok, reasons = clean_pad_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_unk)
    assert not ok and any("unknown_material" in r for r in reasons)


def test_deterministic_candidate_generator_obeys_rules():
    rig = rigs.load("slim")
    trial = grasp.load(rig)[0]
    a = generate_candidates(rig, trial, n_extra=4, seed=82)
    b = generate_candidates(rig, trial, n_extra=4, seed=82)
    assert [x[0] for x in a] == [x[0] for x in b]
    for _, cand in a:
        grasp.check(rig, cand)
