"""Fail-closed derivation of the exact 422-part tips-only simulation manifest from strict 412 + 443 (Option C) exports.

Matches tools/tip_study/core.py specification:
  - 412 bare mechanism parts from strict mechanism/manifest.json (preserving 4 bare S8 M2x6 guard screws)
  - + 10 fingertip-only parts from strict mechanical/manifest.json (5 GRAPHITE_TIP_PARTS + 5 SATIN_NAIL_PARTS)
  - On active Option C Plate (443 = 412 + 31): excludes the 21 non-tip Plate panels (3 palm + 18 non-tip
    digit parts including all 5 MCP palmar clamps; the 3 cosmetic plate_{index,middle,ring}_pip_clamp are
    removed and strictly rejected on active Option C).
  - Archived pre-C Plate (446 = 412 + 34, 24 excluded non-tip panels) is supported ONLY via explicit
    `allow_archived_pre_c=True`.
  - NEVER imports Plate S8p (M2x8) guard screws.
  - Fails closed on diagnostic exports, manifest errors, pose != neutral, mismatched/stale skeleton_sha256,
    mismatched joint_degrees, stale-mix Plate parts, missing tip parts, or hardware drift.
"""
from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path
import shutil

from tools.tip_study.core import (
    ALLOWED_TIP_PARTS,
    GRAPHITE_TIP_PARTS,
    GUARD_SCREW_IDS,
    SATIN_NAIL_PARTS,
)
from ..inertia import (
    OPTION_C_REMOVED_PIP_CLAMPS,
    PLATE_PARTS_C,
    PLATE_PARTS_PRE_C,
    active_skeleton_sha256,
)

CLEARANCE_HOOD_PARTS = frozenset(("plate_thumb_ip_shell",))
APPROVED_SOFT_TIP_PARTS = frozenset((
    "plate_index_dip_cup",
    "plate_middle_dip_cup",
    "plate_ring_dip_cup",
    "plate_little_dip_cup",
    "thumb_ip_pad",
    "plate_palm_grip",
))


def diagnose_tip_materials(plate_parts: list[dict]) -> dict:
    """Diagnose material classification & replay.py _soft_ tagging hazards on Plate tip/hood/nail parts."""
    from .. import audit as audits
    from ..replay import SOFT

    by_name = {p["name"]: p for p in plate_parts}
    rows = {}
    hazards = []
    for name in (*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS, "thumb_ip_pad"):
        p = by_name.get(name)
        if p is None:
            continue
        mat = str(p.get("material") or "")
        audit_bucket = audits.classify_contact_part(name, mat)
        replay_soft_flag = any(s in mat.lower() for s in SOFT)
        is_hood = name in CLEARANCE_HOOD_PARTS
        is_nail = name in SATIN_NAIL_PARTS
        if is_hood and replay_soft_flag:
            hazards.append(
                f"{name} has elastomer material ({mat!r}): replay.py tags it _soft_ (elevated soft_mu), "
                "even though it is a dorsal clearance hood ONLY; tips_only rejects ANY contact on it as snag."
            )
        if (name in APPROVED_SOFT_TIP_PARTS) and audit_bucket != "soft_elastomer_pad":
            hazards.append(
                f"{name} material ({mat!r}) classified as {audit_bucket!r}, not soft_elastomer_pad."
            )
        rows[name] = dict(
            body=p.get("body"),
            process=p.get("process"),
            material=mat,
            audit_bucket=audit_bucket,
            replay_soft_flag=replay_soft_flag,
            tips_only_role=(
                "clearance_hood_forbidden" if is_hood else (
                    "nail_forbidden" if is_nail else "approved_soft_pad"
                )
            ),
        )
    return dict(parts=rows, hazards=hazards)


def derive_tips422_manifest(
    bare_manifest_path: Path,
    plate_manifest_path: Path,
    dest_dir: Path,
    *,
    rig=None,
    strict_stl_hash: bool = True,
    allow_archived_pre_c: bool = False,
) -> tuple[Path, dict]:
    """Derive a self-contained 422-part tips-only manifest + STL symlinks for unmodified MuJoCo slab sim."""
    bare_manifest_path = Path(bare_manifest_path).resolve()
    plate_manifest_path = Path(plate_manifest_path).resolve()
    bare = json.loads(bare_manifest_path.read_text())
    plate = json.loads(plate_manifest_path.read_text())

    # 1. Fail-closed header & provenance validation
    if bare.get("variant") != "mechanism":
        raise ValueError(f"Expected bare variant 'mechanism', got {bare.get('variant')!r}")
    if plate.get("variant") != "mechanical":
        raise ValueError(f"Expected plate variant 'mechanical', got {plate.get('variant')!r}")
    for tag, doc in (("bare", bare), ("plate", plate)):
        if doc.get("diagnostic"):
            raise ValueError(f"{tag} manifest is a diagnostic export (refused)")
        if doc.get("errors"):
            raise ValueError(f"{tag} manifest has errors: {doc['errors']}")
        if doc.get("pose") != "neutral":
            raise ValueError(f"{tag} manifest pose must be 'neutral', got {doc.get('pose')!r}")
    if bare.get("skeleton_sha256") != plate.get("skeleton_sha256"):
        raise ValueError("bare and plate manifests disagree on skeleton_sha256 (stale/mismatched)")
    if rig is not None and not allow_archived_pre_c:
        live_skel = active_skeleton_sha256(rig)
        if live_skel and bare.get("skeleton_sha256") != live_skel:
            raise ValueError(
                f"Manifest skeleton_sha256 {str(bare.get('skeleton_sha256', ''))[:16]} disagrees with active "
                f"profile {live_skel[:16]} (pass allow_archived_pre_c=True only for archived pre-C reproduction)"
            )
    if bare.get("joint_degrees") != plate.get("joint_degrees"):
        raise ValueError("bare and plate manifests disagree on joint_degrees")
    if bare.get("joint_limits_degrees") != plate.get("joint_limits_degrees"):
        raise ValueError("bare and plate manifests disagree on joint_limits_degrees")

    bare_by_name = {p["name"]: p for p in bare["parts"]}
    plate_by_name = {p["name"]: p for p in plate["parts"]}

    # 2. Verify Option C vs archived pre-C Plate part identity (reject removed PIP clamps on active C)
    plate_only_names = set(plate_by_name) - set(bare_by_name)
    removed_present = sorted(plate_only_names & OPTION_C_REMOVED_PIP_CLAMPS)
    if not allow_archived_pre_c and removed_present:
        raise ValueError(
            f"Stale pre-C PIP clamp(s) found in Plate manifest on active Option C profile: {removed_present}. "
            "Pass allow_archived_pre_c=True only for intentional archived pre-C 446 reproduction."
        )
    expected_plate_set = PLATE_PARTS_PRE_C if allow_archived_pre_c else PLATE_PARTS_C
    # For full Plate exports (or any manifest carrying >= 20 Plate parts), enforce exact part-name set
    if len(plate_only_names) >= 20:
        missing_plate = sorted(expected_plate_set - plate_only_names)
        extra_plate = sorted(plate_only_names - expected_plate_set)
        if missing_plate or extra_plate:
            raise ValueError(
                f"Plate part identity mismatch ({len(plate_only_names)} vs expected {len(expected_plate_set)}): "
                f"missing={missing_plate}, unexpected={extra_plate}"
            )

    # 3. Verify all 10 tip parts exist in Plate and none exist in bare
    missing_tips = sorted(ALLOWED_TIP_PARTS - set(plate_by_name))
    if missing_tips:
        raise ValueError(f"Plate manifest missing required tip parts: {missing_tips}")
    overlap_tips = sorted(ALLOWED_TIP_PARTS & set(bare_by_name))
    if overlap_tips:
        raise ValueError(f"Bare manifest unexpectedly already contains tip parts: {overlap_tips}")

    # 3. Verify base hardware identity (excluding the 4 guard screws that may swap S8 -> S8p in Plate)
    guard_set = set(GUARD_SCREW_IDS)
    guard_audit = {}
    for name, bp in bare_by_name.items():
        if name not in plate_by_name:
            raise ValueError(f"Bare part {name!r} missing from Plate manifest")
        pp = plate_by_name[name]
        if name in guard_set:
            guard_audit[name] = dict(
                bare_sku=bp.get("sku"), plate_sku=pp.get("sku"),
                bare_stl_sha256_16=str(bp.get("stl_sha256", ""))[:16],
                plate_stl_sha256_16=str(pp.get("stl_sha256", ""))[:16],
                preserved_from="bare_mechanism_S8",
            )
            continue
        if bp.get("body") != pp.get("body"):
            raise ValueError(f"{name}: owning body differs ({bp.get('body')} vs {pp.get('body')})")
        if abs(float(bp.get("volume_mm3", 0.0)) - float(pp.get("volume_mm3", 0.0))) > 0.05:
            raise ValueError(f"{name}: volume differs ({bp.get('volume_mm3')} vs {pp.get('volume_mm3')})")
        if strict_stl_hash and bp.get("stl_sha256") != pp.get("stl_sha256"):
            raise ValueError(f"{name}: STL digest differs between bare and Plate")

    excluded_plate_parts = sorted(set(plate_by_name) - set(bare_by_name) - set(ALLOWED_TIP_PARTS))

    # 4. Stage derived 422-part manifest + STL links in dest_dir (outside out/)
    dest_dir = Path(dest_dir)
    if dest_dir.exists():
        shutil.rmtree(dest_dir)
    (dest_dir / "stl").mkdir(parents=True, exist_ok=True)
    (dest_dir / "reference").mkdir(parents=True, exist_ok=True)

    def _link_stl(src_root: Path, rel_stl: str):
        src = src_root / rel_stl
        dst = dest_dir / rel_stl
        dst.parent.mkdir(parents=True, exist_ok=True)
        if not dst.exists():
            dst.symlink_to(src)

    merged_parts = []
    for p in bare["parts"]:
        _link_stl(bare_manifest_path.parent, p["stl"])
        merged_parts.append(json.loads(json.dumps(p)))
    for name in (*GRAPHITE_TIP_PARTS, *SATIN_NAIL_PARTS):
        p = plate_by_name[name]
        _link_stl(plate_manifest_path.parent, p["stl"])
        merged_parts.append(json.loads(json.dumps(p)))

    derived = json.loads(json.dumps(bare))
    # Keep variant='mechanism' or 'mechanical'? Using 'mechanical' with explicit study metadata
    # ensures inertia.read_manifest treats it as a valid non-provisional cover-bearing manifest.
    derived["variant"] = "mechanical"
    derived["parts"] = merged_parts
    derived["tips_only_study"] = dict(
        schema="hand20.slim.tips_only.v0.2",
        qualification="simulation_study_only",
        archived_pre_c=bool(allow_archived_pre_c),
        mechanism_parts=len(bare["parts"]),
        tip_parts=len(ALLOWED_TIP_PARTS),
        total_parts=len(merged_parts),
        plate_parts=len(plate["parts"]),
        excluded_plate_panel_count=len(excluded_plate_parts),
        excluded_plate_panels=excluded_plate_parts,
        bare_manifest_sha256_16=sha256(bare_manifest_path.read_bytes()).hexdigest()[:16],
        plate_manifest_sha256_16=sha256(plate_manifest_path.read_bytes()).hexdigest()[:16],
    )
    out_manifest = dest_dir / "manifest.json"
    out_manifest.write_text(json.dumps(derived, indent=2) + "\n")

    diag = diagnose_tip_materials(plate["parts"])
    report = dict(
        bare_parts=len(bare["parts"]),
        tips422_parts=len(merged_parts),
        plate_parts=len(plate["parts"]),
        excluded_plate_panel_count=len(excluded_plate_parts),
        excluded_plate_panels=excluded_plate_parts,
        guard_screw_audit=guard_audit,
        material_diagnosis=diag,
        bare_manifest_sha256_16=sha256(bare_manifest_path.read_bytes()).hexdigest()[:16],
        plate_manifest_sha256_16=sha256(plate_manifest_path.read_bytes()).hexdigest()[:16],
        tips422_manifest_sha256_16=sha256(out_manifest.read_bytes()).hexdigest()[:16],
        skeleton_sha256_16=str(bare["skeleton_sha256"])[:16],
    )
    return out_manifest, report
