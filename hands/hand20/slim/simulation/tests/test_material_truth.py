"""Unit & negative-control tests for explicit material-truth contact classification, soft_mu, and verdicts."""
import numpy as np
import trimesh

from slim.simulation import grasp, inertia, replay, rig as rigs
from slim.simulation.audit import classify_contact_part, contact_hygiene, is_approved_soft_pad
from slim.simulation.comparative import clean_grasp_verdict, clean_pad_verdict


def _make_ta(parts_shares: dict[str, float], materials: dict[str, str] | None, *, clashes=()):
    report = {"parts": {k: {"share": v, "max_gap_mm": 0.05} for k, v in parts_shares.items()}}
    ch = contact_hygiene(report, {"touches": [], "brushed": {}}, materials=materials)
    return {"contact": report, "contact_hygiene": ch, "path": {"new_part_contacts": list(clashes)}}


def test_mixed_soft_and_petg_is_functional_never_clean_soft_pad():
    """Hybrid Shore A 40 thumb pad + rigid PETG fingertips must NOT be labeled clean_soft_pad_grasp."""
    mats = {
        "thumb_ip_pad": "Polyurethane elastomer, nominal Shore A 40",
        "middle_dip_tip": "PETG",
        "index_dip_tip": "PETG",
    }
    ta = _make_ta({"thumb_ip_pad": 0.4773, "middle_dip_tip": 0.3977, "index_dip_tip": 0.1250}, mats)
    ch = ta["contact_hygiene"]
    assert ch["soft_elastomer_share"] == 0.4773
    assert ch["intended_rigid_tip_share"] == 0.5227
    assert ch["other_hard_part_share"] == 0.0
    assert ch["unknown_material_share"] == 0.0
    assert not ch["pure_soft_elastomer"]
    assert ch["contact_material_class"] == "hybrid_soft_and_rigid_tip"

    gv = clean_grasp_verdict({"retained": True, "self_overlap_mm": 0.0}, ta)
    assert gv["clean_functional_grasp"] is True
    assert gv["clean_soft_pad_grasp"] is False
    assert gv["contact_surface_class"] == "clean_hybrid_soft_and_rigid_tip"
    assert gv["reject_reasons"] == []


def test_pure_soft_elastomer_passes_clean_soft_pad():
    mats = {
        "thumb_ip_pad": "Polyurethane elastomer, nominal Shore A 40",
        "plate_index_dip_cup": "Polyurethane elastomer, Shore 50A",
    }
    ta = _make_ta({"thumb_ip_pad": 0.55, "plate_index_dip_cup": 0.45}, mats)
    gv = clean_grasp_verdict({"retained": True, "self_overlap_mm": 0.0}, ta)
    assert gv["clean_functional_grasp"] is True
    assert gv["clean_soft_pad_grasp"] is True
    assert gv["contact_surface_class"] == "clean_soft_pad"
    assert gv["soft_elastomer_share"] == 1.0
    assert gv["intended_rigid_tip_share"] == 0.0


def test_tpu95a_clearance_hood_gets_zero_contact_credit_and_zero_soft_mu(tmp_path):
    """plate_thumb_ip_shell in TPU 95A must NEVER count as soft pad, NEVER get _soft_ / soft_mu, and fail at >0%."""
    assert classify_contact_part("plate_thumb_ip_shell", "TPU 95A") == "clearance_hood"
    assert is_approved_soft_pad("plate_thumb_ip_shell", "TPU 95A") is False
    assert is_approved_soft_pad("plate_index_dip_nail", "TPU 95A") is False
    assert is_approved_soft_pad("wrist_loom_band", "elastomer") is False
    assert is_approved_soft_pad("plate_index_dip_cup", "Polyurethane elastomer, Shore 40A-60A") is True
    assert is_approved_soft_pad("thumb_ip_pad", "Polyurethane elastomer, nominal Shore A 40") is True
    assert is_approved_soft_pad("plate_palm_grip", "TPU 95A") is True

    # Even 1% contact on TPU 95A plate_thumb_ip_shell must be rejected (0% tolerance, never <=25% shell)
    ta_hood = _make_ta(
        {"plate_index_dip_cup": 0.99, "plate_thumb_ip_shell": 0.01},
        {"plate_index_dip_cup": "Polyurethane elastomer, Shore 50A", "plate_thumb_ip_shell": "TPU 95A"},
    )
    ch = ta_hood["contact_hygiene"]
    assert ch["clearance_hood_contact"] is True
    assert ch["clearance_hood_share"] == 0.01
    assert ch["soft_elastomer_share"] == 0.99
    assert ch["pure_soft_elastomer"] is False
    gv = clean_grasp_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_hood)
    assert gv["clean_functional_grasp"] is False
    assert gv["clean_soft_pad_grasp"] is False
    assert any("clearance_hood" in r for r in gv["reject_reasons"])

    # Synthetic replay.pieces + grasp.scene(soft_mu=0.55) check: ONLY approved cups/pads get _soft_ & 0.55 friction
    box = trimesh.creation.box((6.0, 6.0, 6.0))
    (tmp_path / "stl").mkdir()
    parts = []
    for name, body, mat in (
        ("plate_index_dip_cup", "index_dip", "Polyurethane elastomer, Shore 50A"),
        ("thumb_ip_pad", "thumb_ip", "Polyurethane elastomer, nominal Shore A 40"),
        ("plate_thumb_ip_shell", "thumb_ip", "TPU 95A"),
        ("plate_index_dip_nail", "index_dip", "PETG, satin warm white"),
        ("wrist_loom_band", "palm", "elastomer"),
    ):
        rel = f"stl/{name}.stl"
        box.export(tmp_path / rel)
        parts.append(dict(
            name=name, body=body, process="print", group="mechanical", material=mat,
            stl=rel, stl_sha256=f"sha_{name}", body_from_stl=np.eye(4).tolist(),
        ))
    data = dict(path=tmp_path / "manifest.json", parts=parts)
    items = replay.pieces(data, mode="slab")
    soft_by_part = {name: soft for name, _link, soft, _v in items}
    assert soft_by_part["plate_index_dip_cup"] is True
    assert soft_by_part["thumb_ip_pad"] is True
    assert soft_by_part["plate_thumb_ip_shell"] is False
    assert soft_by_part["plate_index_dip_nail"] is False
    assert soft_by_part["wrist_loom_band"] is False

    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    trial = grasp.load(rig)[0]
    tree = grasp.scene(rig, inert, trial, mu=0.25, soft_mu=0.55, cad=replay.contacts(rig, items))
    world = tree.find("worldbody")
    geoms = {g.get("name"): g.get("friction") for g in world.iter("geom") if g.get("name", "").startswith("cad_")}
    assert any("_soft_plate_index_dip_cup" in k and v == "0.55 0 0" for k, v in geoms.items())
    assert any("_soft_thumb_ip_pad" in k and v == "0.55 0 0" for k, v in geoms.items())
    assert all("_soft_plate_thumb_ip_shell" not in k for k in geoms)
    assert any("plate_thumb_ip_shell" in k and v is None for k, v in geoms.items())


def test_fail_closed_on_unrecognized_or_missing_material():
    """Unrecognized, empty, omitted, or non-pad elastomer material MUST fail closed."""
    for bad_mats in (
        {"index_dip_tip": "mystery_composite_v9"},
        {"index_dip_tip": ""},
        {"index_dip_tip": "   "},
        {"unapproved_bumper": "TPU 95A"},
        None,
    ):
        part = "unapproved_bumper" if (bad_mats and "unapproved_bumper" in bad_mats) else "index_dip_tip"
        ta = _make_ta({part: 1.0}, bad_mats)
        ch = ta["contact_hygiene"]
        assert ch["unknown_material_contact"] is True
        assert ch["unknown_material_share"] == 1.0
        assert not ch["pure_soft_elastomer"]
        gv = clean_grasp_verdict({"retained": True, "self_overlap_mm": 0.0}, ta)
        assert gv["clean_functional_grasp"] is False
        assert gv["clean_soft_pad_grasp"] is False
        assert gv["contact_surface_class"] == "rejected_unknown_material"
        assert any("unknown_material" in r for r in gv["reject_reasons"])
        ok, reasons = clean_pad_verdict({"retained": True, "self_overlap_mm": 0.0}, ta)
        assert not ok and any("unknown_material" in r for r in reasons)


def test_bare_metal_and_forbidden_hardware_never_reclassified():
    assert classify_contact_part("thumb_ip_blade", "7075-T6 aluminium") == "other_hard_part"
    assert classify_contact_part("plate_thumb_ip_shell", "PA12") == "clearance_hood"
    assert classify_contact_part("plate_index_mcp_clamp", "PETG") == "shell"
    assert classify_contact_part("drive_index_dip_stator", "SUS304 / motor assembly") == "backing_or_hardware"
    assert classify_contact_part("index_dip_tip_screw_1", "SUSXM7 stainless steel") == "screw"
    assert classify_contact_part("plate_index_dip_nail", "PA12") == "nail"

    ta_metal = _make_ta(
        {"thumb_ip_pad": 0.80, "thumb_ip_blade": 0.20},
        {"thumb_ip_pad": "Polyurethane elastomer, nominal Shore A 40", "thumb_ip_blade": "7075-T6 aluminium"},
    )
    gv = clean_grasp_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_metal)
    assert gv["clean_functional_grasp"] is False
    assert gv["clean_soft_pad_grasp"] is False
    assert gv["other_hard_part_share"] == 0.2
    assert any("other_hard_part" in r for r in gv["reject_reasons"])
