"""Option C (443 = 412 + 31) Plate manifest identity, stale-mix rejection, archived pre-C opt-in,
and collision-coverage verification tests (independent of actual CAD exports).
"""
from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest
import trimesh

from slim.simulation import inertia, replay, rig as rigs


def _build_plate_manifest(
    tmp_path: Path,
    plate_names: set[str],
    *,
    skeleton_sha256: str | None = None,
    add_reference_part: bool = True,
) -> tuple[rigs.Rig, Path]:
    rig = rigs.load("slim")
    neutral = rig.sk.frames()
    tmp_path.mkdir(parents=True, exist_ok=True)
    box = trimesh.creation.box((10.0, 10.0, 10.0))
    blob = box.export(file_type="stl")
    (tmp_path / "part.stl").write_bytes(blob)
    stl_sha = sha256(blob).hexdigest()

    parts = []

    def add(name, link, group, process, material="PETG", **meta):
        parts.append(dict(
            name=name, link=link, body=link, group=group, process=process, material=material, meta=meta,
            pose_mode="rigid", volume_mm3=1000.0, stl="part.stl", stl_sha256=stl_sha,
            body_from_stl=np.eye(4).tolist(), world_from_stl=neutral[link].tolist(),
        ))

    for j in rig.joints:
        for role, grams in (("stator", 23.6), ("rotor", 2.4)):
            add(f"drive_{j.name}_{role}", j.child if role == "rotor" else j.parent, "drive",
                "buy" if role == "stator" else "reference", joint=j.name, role=role, mass_g=grams)
        add(j.name + "_link", j.child, "thumb" if j.digit == "thumb" else "finger", "machine", "17-4PH H900")
    add("palm_part", "palm", "palm", "print")
    add("board", "palm", "electronics", "buy", mass_g=9.0)
    if add_reference_part:
        add("loom_ref_keepout", "palm", "electronics", "reference", material="reference")
    for pname in sorted(plate_names):
        add(pname, "palm", "mechanical", "print", "PETG")

    doc = dict(
        schema=inertia.SCHEMA,
        profile="slim",
        units="mm",
        pose="neutral",
        variant="mechanical",
        diagnostic=False,
        errors=[],
        skeleton_sha256=skeleton_sha256 if skeleton_sha256 is not None else inertia.active_skeleton_sha256(rig),
        world_from_body={k: t.tolist() for k, t in neutral.items()},
        joint_limits_degrees={j.name: list(j.limits) for j in rig.joints},
        parts=parts,
    )
    mp = tmp_path / "manifest.json"
    mp.write_text(json.dumps(doc))
    return rig, mp


def test_option_c_plate_part_counts_and_identities():
    assert len(inertia.PLATE_PALM_PARTS) == 3
    assert len(inertia.PLATE_DIGIT_PARTS_C) == 28
    assert len(inertia.PLATE_PARTS_C) == 31
    assert len(inertia.OPTION_C_REMOVED_PIP_CLAMPS) == 3
    assert len(inertia.PLATE_PARTS_PRE_C) == 34
    assert inertia.OPTION_C_CORE_PART_COUNT + len(inertia.PLATE_PARTS_C) == inertia.OPTION_C_PLATE_PART_COUNT == 443
    assert inertia.OPTION_C_CORE_PART_COUNT + len(inertia.PLATE_PARTS_PRE_C) == inertia.PRE_C_PLATE_PART_COUNT == 446
    # All 5 MCP palmar clamps (including little_mcp_clamp) are retained in Option C
    for d in ("index", "middle", "ring", "little", "thumb"):
        assert f"plate_{d}_mcp_clamp" in inertia.PLATE_PARTS_C
    assert inertia.PLATE_PARTS_C.isdisjoint(inertia.OPTION_C_REMOVED_PIP_CLAMPS)


def test_read_manifest_accepts_option_c_31_and_rejects_pre_c_34_and_stale_mix(tmp_path):
    # 1. Exact Option C 31-part Plate passes
    rig, mp_c = _build_plate_manifest(tmp_path / "c31", set(inertia.PLATE_PARTS_C))
    data = inertia.read_manifest(rig, mp_c)
    assert data["archived_pre_c"] is False

    # 2. Pre-C 34-part Plate MUST be rejected on active Option C
    _, mp_pre = _build_plate_manifest(tmp_path / "pre34", set(inertia.PLATE_PARTS_PRE_C))
    with pytest.raises(ValueError, match="Stale pre-C PIP clamp"):
        inertia.read_manifest(rig, mp_pre)

    # 3. Stale-mix 31-part Plate (exact count 31, but carries removed PIP clamp instead of little_mcp_clamp) MUST be rejected
    stale_mix = (set(inertia.PLATE_PARTS_C) - {"plate_little_mcp_clamp"}) | {"plate_ring_pip_clamp"}
    assert len(stale_mix) == 31
    _, mp_mix = _build_plate_manifest(tmp_path / "mix31", stale_mix)
    with pytest.raises(ValueError, match="Stale pre-C PIP clamp"):
        inertia.read_manifest(rig, mp_mix)

    # 4. Stale skeleton_sha256 MUST be rejected on active Option C even if parts match
    _, mp_stale_skel = _build_plate_manifest(
        tmp_path / "stale_skel", set(inertia.PLATE_PARTS_C), skeleton_sha256="7961ee5f" + "0" * 56,
    )
    with pytest.raises(ValueError, match="skeleton_sha256"):
        inertia.read_manifest(rig, mp_stale_skel)

    # 5. Archived pre-C 34-part Plate succeeds ONLY with explicit allow_archived_pre_c=True
    _, mp_arch = _build_plate_manifest(
        tmp_path / "arch34", set(inertia.PLATE_PARTS_PRE_C), skeleton_sha256="7961ee5f" + "0" * 56,
    )
    data_arch = inertia.read_manifest(rig, mp_arch, allow_archived_pre_c=True)
    assert data_arch["archived_pre_c"] is True


def test_collision_coverage_audit_and_no_silent_slab_omission(tmp_path):
    rig, mp_c = _build_plate_manifest(tmp_path / "cov", set(inertia.PLATE_PARTS_C), add_reference_part=True)
    data = inertia.read_manifest(rig, mp_c)
    items = replay.pieces(data, mode="slab")
    cov = replay.audit_collision_coverage(data, items)
    assert cov["missing_solid_parts"] == []
    assert cov["covered_solid_part_count"] == cov["solid_part_count"]
    assert cov["omitted_reference_parts"] == ["loom_ref_keepout"]
    assert cov["self_contact_uses_proxies"] is True

    # Even a very thin concave-like part must never silently produce 0 slab pieces
    thin = trimesh.creation.box((0.2, 20.0, 2.0))
    verts_list = replay.slabs(thin, size=2.5)
    assert len(verts_list) >= 1
