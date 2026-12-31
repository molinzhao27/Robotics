"""Unit and negative-control tests for slim.simulation.search.robustness."""
from .robustness import true_material_bucket


def test_rigid_petg_tip_is_never_labeled_soft_elastomer():
    """Bare PETG finger tips must be classified as intended_rigid_tip, NEVER soft_elastomer_pad."""
    assert true_material_bucket("index_dip_tip", "PETG") == "intended_rigid_tip"
    assert true_material_bucket("middle_dip_tip", "PETG") == "intended_rigid_tip"
    assert true_material_bucket("thumb_ip_tip", "PETG") == "intended_rigid_tip"
    assert true_material_bucket("thumb_ip_pad", "Polyurethane elastomer, nominal Shore A 40") == "soft_elastomer_pad"
    assert true_material_bucket("plate_index_dip_cup", "Cast elastomer, nominal Shore A 40 soft warm white") == "soft_elastomer_pad"
    assert true_material_bucket("index_dip_cup", "TPU 95A") == "soft_elastomer_pad"


def test_metal_hardware_looms_and_unknown_fail_closed():
    assert true_material_bucket("thumb_ip_blade", "7075-T6 aluminium") == "other_hard_part"
    assert true_material_bucket("index_dip_tip_screw_1", "SUSXM7 stainless steel") == "screw"
    assert true_material_bucket("drive_index_dip_stator", "SUS304 / motor assembly") == "backing_or_hardware"
    assert true_material_bucket("loom_index_dip", "four loose insulated wires") == "backing_or_hardware"
    assert true_material_bucket("plate_thumb_ip_shell", "PA12") == "clearance_hood"
    assert true_material_bucket("plate_thumb_ip_shell", "TPU 95A") == "clearance_hood"
    assert true_material_bucket("plate_index_mcp_clamp", "PETG") == "shell"
    assert true_material_bucket("index_dip_tip", "mystery_material") == "unknown_material"
    assert true_material_bucket("index_dip_tip", "") == "unknown_material"
    assert true_material_bucket("index_dip_tip", None) == "unknown_material"
