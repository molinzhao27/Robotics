"""Adversarial & fail-closed unit tests for slim.simulation.tips_only."""
from __future__ import annotations

import json
from pathlib import Path
import numpy as np
import pytest
import trimesh

from slim.simulation.audit import contact_hygiene
from slim.simulation.tips_only.compare import classify_tips_only_verdict
from slim.simulation.tips_only.derive import derive_tips422_manifest, diagnose_tip_materials
from tools.tip_study.core import GRAPHITE_TIP_PARTS, GUARD_SCREW_IDS, SATIN_NAIL_PARTS


def _make_ta(parts_shares: dict[str, float], materials: dict[str, str], *, clashes=(), brushed=None):
    report = {"parts": {k: {"share": v, "max_gap_mm": 0.05} for k, v in parts_shares.items()}}
    ch = contact_hygiene(report, {"touches": [], "brushed": brushed or {}}, materials=materials)
    return {"contact": report, "contact_hygiene": ch, "path": {"new_part_contacts": list(clashes)}}


def test_clean_full_soft_vs_hybrid_vs_snag_on_hood_and_nail():
    # 1. Clean full soft (revised 40-60A cast finger cup + retained Shore A 40 thumb_ip_pad)
    ta_soft = _make_ta(
        {"plate_index_dip_cup": 0.50, "thumb_ip_pad": 0.50},
        {"plate_index_dip_cup": "Polyurethane elastomer, Shore 40A-60A", "thumb_ip_pad": "Polyurethane elastomer, nominal Shore A 40"},
    )
    v_soft = classify_tips_only_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_soft)
    assert v_soft["verdict"] == "clean_full_soft"
    assert v_soft["clean_full_soft"] is True and v_soft["is_snag"] is False

    # 2. Clean hybrid (bare PETG tip + Shore A 40 thumb pad) — NEVER clean_full_soft
    ta_hyb = _make_ta(
        {"index_dip_tip": 0.52, "thumb_ip_pad": 0.48},
        {"index_dip_tip": "PETG", "thumb_ip_pad": "Polyurethane elastomer, nominal Shore A 40"},
    )
    v_hyb = classify_tips_only_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_hyb)
    assert v_hyb["verdict"] == "clean_hybrid"
    assert v_hyb["clean_full_soft"] is False and v_hyb["clean_hybrid"] is True

    # 3. Clearance hood (plate_thumb_ip_shell) even with 95A TPU material -> MUST be SNAG (0% tolerance!)
    ta_hood = _make_ta(
        {"plate_index_dip_cup": 0.90, "plate_thumb_ip_shell": 0.10},
        {"plate_index_dip_cup": "Polyurethane elastomer, Shore 50A", "plate_thumb_ip_shell": "TPU 95A dorsal clearance body"},
    )
    v_hood = classify_tips_only_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_hood)
    assert v_hood["verdict"] == "snag"
    assert any("clearance_hood" in r for r in v_hood["reasons"])

    # 4. Satin nail contact -> MUST be SNAG
    ta_nail = _make_ta(
        {"plate_index_dip_cup": 0.95, "plate_index_dip_nail": 0.05},
        {"plate_index_dip_cup": "Polyurethane elastomer, Shore 50A", "plate_index_dip_nail": "PETG, satin warm white"},
    )
    v_nail = classify_tips_only_verdict({"retained": True, "self_overlap_mm": 0.0}, ta_nail)
    assert v_nail["verdict"] == "snag"
    assert any("nail_contact" in r for r in v_nail["reasons"])


def test_diagnose_flags_replay_soft_hazard_on_95a_thumb_hood():
    fake_parts = [
        {"name": "plate_index_dip_cup", "body": "index_dip", "process": "cast", "material": "Polyurethane elastomer, Shore 50A"},
        {"name": "plate_thumb_ip_shell", "body": "thumb_ip", "process": "print", "material": "TPU 95A"},
        {"name": "thumb_ip_pad", "body": "thumb_ip", "process": "cast", "material": "Polyurethane elastomer, nominal Shore A 40"},
    ]
    diag = diagnose_tip_materials(fake_parts)
    assert diag["parts"]["plate_thumb_ip_shell"]["tips_only_role"] == "clearance_hood_forbidden"
    assert diag["parts"]["plate_thumb_ip_shell"]["replay_soft_flag"] is True
    assert any("plate_thumb_ip_shell" in h for h in diag["hazards"])


def test_derive_422_preserves_bare_s8_and_rejects_stale_hash(tmp_path):
    def _make_manifest(root: Path, variant: str, extra_parts: list[str], *, skel="abc123", screw_sku="ISO 14581 M2x6"):
        root.mkdir(parents=True, exist_ok=True)
        (root / "stl").mkdir(exist_ok=True)
        box = trimesh.creation.box((5.0, 5.0, 5.0))
        parts = []
        base_names = ["palm_frame", *GUARD_SCREW_IDS]
        for n in [*base_names, *extra_parts]:
            rel = f"stl/{n}.stl"
            box.export(root / rel)
            parts.append(dict(
                name=n, body="palm", process="print", material="PETG",
                sku=screw_sku if n in GUARD_SCREW_IDS else None,
                stl=rel, stl_sha256=f"sha_{n}_{screw_sku if n in GUARD_SCREW_IDS else 'base'}",
                volume_mm3=125.0, body_from_stl=np.eye(4).tolist(),
            ))
        doc = dict(
            schema="hand20.export.v1", variant=variant, pose="neutral", diagnostic=False,
            errors=[], skeleton_sha256=skel, joint_degrees={"index_mcp": 0.0},
            joint_limits_degrees={"index_mcp": [0, 90]}, parts=parts,
        )
        mp = root / "manifest.json"
        mp.write_text(json.dumps(doc))
        return mp

    bare_mp = _make_manifest(tmp_path / "bare", "mechanism", [], screw_sku="ISO 14581 M2x6")
    plate_mp = _make_manifest(
        tmp_path / "plate", "mechanical",
        [*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS, "plate_shield", "plate_palm"],
        screw_sku="ISO 14581 M2x8",
    )
    out_mp, rep = derive_tips422_manifest(bare_mp, plate_mp, tmp_path / "tips422")
    derived = json.loads(out_mp.read_text())
    assert rep["tips422_parts"] == 15
    assert rep["excluded_plate_panels"] == ["plate_palm", "plate_shield"]
    # Verify S8 M2x6 preserved from bare, NOT S8p M2x8 from Plate
    by_n = {p["name"]: p for p in derived["parts"]}
    for g in GUARD_SCREW_IDS:
        assert by_n[g]["sku"] == "ISO 14581 M2x6"

    # Reject stale skeleton hash
    stale_plate = _make_manifest(
        tmp_path / "plate_stale", "mechanical",
        [*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS], skel="deadbeef",
    )
    with pytest.raises(ValueError, match="skeleton_sha256"):
        derive_tips422_manifest(bare_mp, stale_plate, tmp_path / "tips422_bad")


def test_derive_422_option_c_31_plate_parts_stale_mix_and_archived_pre_c(tmp_path):
    from slim.simulation import rig as rigs
    from slim.simulation.inertia import (
        OPTION_C_REMOVED_PIP_CLAMPS,
        PLATE_PARTS_C,
        PLATE_PARTS_PRE_C,
        active_skeleton_sha256,
    )

    rig = rigs.load("slim")
    live_skel = active_skeleton_sha256(rig)
    assert live_skel is not None and len(live_skel) == 64 and not live_skel.startswith("7961ee5f")

    def _make_manifest(root: Path, variant: str, extra_parts: list[str], *, skel=live_skel, screw_sku="ISO 14581 M2x6"):
        root.mkdir(parents=True, exist_ok=True)
        (root / "stl").mkdir(exist_ok=True)
        box = trimesh.creation.box((5.0, 5.0, 5.0))
        parts = []
        base_names = ["palm_frame", *GUARD_SCREW_IDS]
        for n in [*base_names, *extra_parts]:
            rel = f"stl/{n}.stl"
            box.export(root / rel)
            parts.append(dict(
                name=n, body="palm", process="print", material="PETG",
                sku=screw_sku if n in GUARD_SCREW_IDS else None,
                stl=rel, stl_sha256=f"sha_{n}_{screw_sku if n in GUARD_SCREW_IDS else 'base'}",
                volume_mm3=125.0, body_from_stl=np.eye(4).tolist(),
            ))
        doc = dict(
            schema="hand20.export.v1", variant=variant, pose="neutral", diagnostic=False,
            errors=[], skeleton_sha256=skel, joint_degrees={"index_mcp": 0.0},
            joint_limits_degrees={"index_mcp": [0, 90]}, parts=parts,
        )
        mp = root / "manifest.json"
        mp.write_text(json.dumps(doc))
        return mp

    bare_mp = _make_manifest(tmp_path / "bare_c", "mechanism", [])
    # 1. Exact Option C 31 Plate parts -> 21 excluded non-tip panels
    plate_c = _make_manifest(tmp_path / "plate_c", "mechanical", sorted(PLATE_PARTS_C), screw_sku="ISO 14581 M2x8")
    _, rep_c = derive_tips422_manifest(bare_mp, plate_c, tmp_path / "out_c", rig=rig)
    assert rep_c["excluded_plate_panel_count"] == 21
    assert set(rep_c["excluded_plate_panels"]).isdisjoint(OPTION_C_REMOVED_PIP_CLAMPS)

    # 2. Pre-C 34 Plate parts (carrying removed PIP clamps) MUST fail on active Option C
    plate_pre_c = _make_manifest(tmp_path / "plate_pre_c", "mechanical", sorted(PLATE_PARTS_PRE_C), screw_sku="ISO 14581 M2x8")
    with pytest.raises(ValueError, match="Stale pre-C PIP clamp"):
        derive_tips422_manifest(bare_mp, plate_pre_c, tmp_path / "out_pre_c_fail", rig=rig)

    # 3. Stale-mix 31 Plate parts (1 removed PIP clamp swapped in for 1 kept MCP clamp) MUST fail
    stale_mix = (PLATE_PARTS_C - {"plate_little_mcp_clamp"}) | {"plate_index_pip_clamp"}
    assert len(stale_mix) == 31
    plate_mix = _make_manifest(tmp_path / "plate_mix", "mechanical", sorted(stale_mix), screw_sku="ISO 14581 M2x8")
    with pytest.raises(ValueError, match="Stale pre-C PIP clamp"):
        derive_tips422_manifest(bare_mp, plate_mix, tmp_path / "out_mix_fail", rig=rig)

    # 4. Archived pre-C reproduction succeeds ONLY with explicit allow_archived_pre_c=True
    bare_arch = _make_manifest(tmp_path / "bare_arch", "mechanism", [], skel="7961ee5f" + "0" * 56)
    plate_arch = _make_manifest(tmp_path / "plate_arch", "mechanical", sorted(PLATE_PARTS_PRE_C), skel="7961ee5f" + "0" * 56, screw_sku="ISO 14581 M2x8")
    out_arch, rep_arch = derive_tips422_manifest(
        bare_arch, plate_arch, tmp_path / "out_arch", rig=rig, allow_archived_pre_c=True,
    )
    assert rep_arch["excluded_plate_panel_count"] == 24
    assert json.loads(out_arch.read_text())["tips_only_study"]["archived_pre_c"] is True
