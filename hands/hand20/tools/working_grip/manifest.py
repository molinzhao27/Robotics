"""Strict verified loader for the 416-part Option C working-hand export (`tools.working_hand`).

Requires:
  - A single unified `variant == "working"` 416-part neutral export (`manifest.json`),
  - Full 64-hex `--expected-manifest-sha256` match,
  - Current `tools.working_hand` proof (`working_hand.json` + `SHA256SUMS`, `schema == hand20.working_hand.v2`),
  - Exact 361/361 solid + 55 reference collision coverage (`0` missing solids),
  - All 5 cast elastomer contact meshes (`plate_{index,middle,ring,little}_dip_cup` + `thumb_ip_pad`)
    verified present, matching declared cast material, and classified as `soft_elastomer_pad`.
Refuses any silent fallback to `412+4` stitching, bare `mechanism`, Plate `mechanical`, or stale exports.
"""
from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path
import re

import numpy as np

from handcad.export import SCHEMA as EXPORT_SCHEMA
from slim import mechanical_digits
from slim.architecture import motion_guard
from slim.simulation import audit as audits, replay
from tools.working_hand import core as wh_core

EXPECTED_TOTAL_PARTS = 416
EXPECTED_SOLID_PARTS = 361
EXPECTED_REFERENCE_PARTS = 55
REQUIRED_GROUPS = frozenset({"finger", "thumb", "palm", "drive", "electronics", "mechanical"})
REQUIRED_CONTACTS = (*wh_core.CUPS.keys(), wh_core.THUMB_PAD)


class Working416ManifestError(ValueError):
    """Raised when a working-hand 416 manifest or its `tools.working_hand` proof is invalid or stale."""


def _sha256_file(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()


def _check_hex64(value: str, label: str) -> str:
    if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{64}", value):
        raise Working416ManifestError(f"{label} must be a full 64-character lowercase hex SHA-256, got {value!r}")
    return value


def _verify_sha256sums(root: Path) -> None:
    sums_path = root / "SHA256SUMS"
    if not sums_path.is_file():
        raise Working416ManifestError(f"Missing required tools.working_hand checksum file: {sums_path.name}")
    actual = wh_core._sums(root)
    if sums_path.read_text(encoding="utf-8") != actual:
        raise Working416ManifestError("Export files differ from SHA256SUMS (tampered or incomplete export)")


def _verify_working_hand_proof(
    root: Path,
    manifest: dict,
    manifest_sha: str,
    *,
    expected_skeleton_sha256: str | None = None,
    expected_wire_stamp: str | None = None,
    bare_parent: Path | None = None,
    bare_sha256: str | None = None,
    plate_parent: Path | None = None,
    plate_sha256: str | None = None,
) -> dict:
    proof_path = root / "working_hand.json"
    if not proof_path.is_file():
        raise Working416ManifestError(
            "Missing working_hand.json proof; generate and verify the 416 export with tools.working_hand first"
        )
    proof = json.loads(proof_path.read_text(encoding="utf-8"))
    if proof.get("schema") != wh_core.PROOF_SCHEMA:
        raise Working416ManifestError(
            f"Unsupported working_hand.json schema {proof.get('schema')!r}; expected {wh_core.PROOF_SCHEMA!r}"
        )
    if proof.get("variant") != wh_core.VARIANT or proof.get("pose") != "neutral":
        raise Working416ManifestError(
            f"working_hand.json must be variant={wh_core.VARIANT!r} pose='neutral', got {proof.get('variant')!r}/{proof.get('pose')!r}"
        )
    if proof.get("parts") != EXPECTED_TOTAL_PARTS:
        raise Working416ManifestError(f"working_hand.json reports {proof.get('parts')} parts, expected {EXPECTED_TOTAL_PARTS}")
    if proof.get("manifest_sha256") != manifest_sha:
        raise Working416ManifestError(
            f"working_hand.json manifest_sha256 ({proof.get('manifest_sha256')}) != manifest.json ({manifest_sha})"
        )
    pblock = proof.get("proof") or {}
    if pblock.get("altered") != 0 or pblock.get("removed") != 0 or pblock.get("identical_to_plate") != len(wh_core.CUPS):
        raise Working416ManifestError(f"working_hand.json proof block is not clean: {pblock}")

    live_skel = expected_skeleton_sha256 or motion_guard.profile_sha()
    if proof.get("parents", {}).get("skeleton_sha256") != live_skel:
        raise Working416ManifestError(
            f"Stale working_hand.json skeleton_sha256: got {proof.get('parents', {}).get('skeleton_sha256')}, expected {live_skel}"
        )
    if manifest.get("skeleton_sha256") != live_skel:
        raise Working416ManifestError(
            f"Stale manifest.json skeleton_sha256: got {manifest.get('skeleton_sha256')}, expected {live_skel}"
        )

    if expected_wire_stamp is not None:
        got_stamp = proof.get("parents", {}).get("wire_stamp")
        if got_stamp != expected_wire_stamp:
            raise Working416ManifestError(
                f"Stale wire_stamp in working_hand.json: got {got_stamp!r}, expected {expected_wire_stamp!r}"
            )

    if manifest.get("motion") != wh_core.MOTION or proof.get("motion") != wh_core.MOTION:
        raise Working416ManifestError("working_hand motion policy metadata differs from tools.working_hand.core.MOTION")

    contacts = proof.get("contacts") or {}
    if set(contacts) != set(REQUIRED_CONTACTS):
        raise Working416ManifestError(f"working_hand.json contacts mismatch: {sorted(contacts)}")

    _verify_sha256sums(root)

    # Optional full parent-export cryptographic re-verification via tools.working_hand.core.verify
    if any(x is not None for x in (bare_parent, bare_sha256, plate_parent, plate_sha256)):
        if not all(x is not None for x in (bare_parent, bare_sha256, plate_parent, plate_sha256)):
            raise Working416ManifestError(
                "To re-verify against parent exports, pass all four: bare_parent, bare_sha256, plate_parent, plate_sha256"
            )
        parents = wh_core.load_parents(bare_parent, bare_sha256, plate_parent, plate_sha256, pose="neutral")
        proof = wh_core.verify(root, parents)

    return proof


def load_verified_working_416(
    rig,
    manifest_path: Path,
    *,
    expected_manifest_sha256: str,
    expected_skeleton_sha256: str | None = None,
    expected_wire_stamp: str | None = None,
    bare_parent: Path | None = None,
    bare_sha256: str | None = None,
    plate_parent: Path | None = None,
    plate_sha256: str | None = None,
) -> tuple[dict, list, dict, dict]:
    """Load and cryptographically verify a unified 416-part `working` manifest.

    Returns `(data, pieces, collision_coverage, proof)`.
    Never falls back to `412+4` stitching or provisional/stale manifests.
    """
    want_sha = _check_hex64(expected_manifest_sha256, "expected_manifest_sha256")
    mp = Path(manifest_path).resolve()
    if not mp.is_file():
        raise Working416ManifestError(f"Manifest not found: {mp}")

    actual_sha = _sha256_file(mp)
    if actual_sha != want_sha:
        raise Working416ManifestError(f"Manifest SHA-256 mismatch: got {actual_sha}, expected {want_sha}")

    data = json.loads(mp.read_text(encoding="utf-8"))
    if data.get("schema") != EXPORT_SCHEMA or data.get("units") != "mm" or data.get("pose") != "neutral":
        raise Working416ManifestError("Expected a neutral, millimetre HAND20 export manifest")
    if data.get("profile", "baseline") != rig.name:
        raise Working416ManifestError(f"Profile {data.get('profile')!r} does not match rig {rig.name!r}")
    if data.get("variant") != wh_core.VARIANT:
        raise Working416ManifestError(
            f"Refusing non-working variant {data.get('variant')!r}; require unified 416 'working' export (no 412+4 fallback)"
        )
    if data.get("diagnostic") or data.get("errors") or data.get("standin"):
        raise Working416ManifestError("Diagnostic, errored, or stand-in manifest refused")
    if "sources_sha256" in data:
        raise Working416ManifestError("Working manifest must not carry Plate sources_sha256 table")

    root = mp.parent
    proof = _verify_working_hand_proof(
        root,
        data,
        actual_sha,
        expected_skeleton_sha256=expected_skeleton_sha256,
        expected_wire_stamp=expected_wire_stamp,
        bare_parent=bare_parent,
        bare_sha256=bare_sha256,
        plate_parent=plate_parent,
        plate_sha256=plate_sha256,
    )

    parts = data.get("parts") or []
    if len(parts) != EXPECTED_TOTAL_PARTS:
        raise Working416ManifestError(f"Expected exactly {EXPECTED_TOTAL_PARTS} parts, got {len(parts)}")

    present_groups = {p.get("group") for p in parts}
    missing_groups = sorted(REQUIRED_GROUPS - present_groups)
    if missing_groups:
        raise Working416ManifestError(f"Working manifest missing required part groups: {missing_groups}")

    # Verify neutral link frames, joint limits, transforms, and every single STL SHA-256
    neutral = rig.sk.frames()
    for link, t in (data.get("world_from_body") or {}).items():
        if link not in neutral or not np.allclose(neutral[link], t, atol=1e-5, rtol=0):
            raise Working416ManifestError(f"{link}: export frame disagrees with active {rig.name} profile")
    joint_lims = {j.name: j.limits for j in rig.joints}
    for name, limits in (data.get("joint_limits_degrees") or {}).items():
        if name not in joint_lims or not np.allclose(limits, joint_lims[name]):
            raise Working416ManifestError(f"{name}: export joint limits disagree with active {rig.name} profile")

    seen: set[str] = set()
    by_name: dict[str, dict] = {}
    for p in parts:
        nm = p["name"]
        if nm in seen or p.get("body") not in neutral or p.get("body") != p.get("link"):
            raise Working416ManifestError(f"{nm}: duplicate part or invalid body/link")
        seen.add(nm)
        by_name[nm] = p
        if p.get("pose_mode", "rigid") != "rigid":
            ok_elec = p["group"] == "electronics" and (
                p["process"] == "reference" or (p["body"] == "palm" and not p.get("meta", {}).get("deformable"))
            )
            if not ok_elec:
                raise Working416ManifestError(f"{nm}: non-rigid deformed cover snapshot refused")
        if not np.allclose(neutral[p["body"]] @ np.asarray(p["body_from_stl"]), p["world_from_stl"], atol=1e-5, rtol=0):
            raise Working416ManifestError(f"{nm}: inconsistent world_from_stl / body_from_stl transform")
        stl_abs = (root / p["stl"]).resolve() if not Path(p["stl"]).is_absolute() else Path(p["stl"])
        if not stl_abs.is_file():
            raise Working416ManifestError(f"{nm}: missing STL file {p['stl']}")
        if _sha256_file(stl_abs) != p["stl_sha256"]:
            raise Working416ManifestError(f"{nm}: STL checksum mismatch")
        p["stl"] = str(stl_abs)

    # Verify all 5 cast elastomer contact parts are present, match cast designation, and classify as soft_elastomer_pad
    for cup_name, joint in wh_core.CUPS.items():
        row = by_name.get(cup_name)
        if row is None or row["link"] != joint:
            raise Working416ManifestError(f"Missing or misplaced fingertip cup: {cup_name}")
        if (row.get("process"), row.get("material")) != (mechanical_digits.CUP_PROCESS, mechanical_digits.CUP_MATERIAL):
            raise Working416ManifestError(
                f"{cup_name}: expected ({mechanical_digits.CUP_PROCESS!r}, {mechanical_digits.CUP_MATERIAL!r}), "
                f"got ({row.get('process')!r}, {row.get('material')!r})"
            )
        if audits.classify_contact_part(cup_name, row.get("material")) != "soft_elastomer_pad":
            raise Working416ManifestError(f"{cup_name}: failed soft_elastomer_pad contact classification")

    tpad = by_name.get(wh_core.THUMB_PAD)
    if tpad is None or tpad["link"] != "thumb_ip":
        raise Working416ManifestError(f"Missing or misplaced {wh_core.THUMB_PAD}")
    if tpad.get("process") != "cast" or "elastomer" not in str(tpad.get("material", "")).lower():
        raise Working416ManifestError(f"{wh_core.THUMB_PAD}: not declared cast elastomer ({tpad.get('process')!r}, {tpad.get('material')!r})")
    if audits.classify_contact_part(wh_core.THUMB_PAD, tpad.get("material")) != "soft_elastomer_pad":
        raise Working416ManifestError(f"{wh_core.THUMB_PAD}: failed soft_elastomer_pad contact classification")

    data["provisional"] = False
    data["missing_groups"] = []
    data["path"] = mp
    data["archived_pre_c"] = False

    # Verify exact 361/361 solid + 55 reference collision coverage (zero omitted contact or solid meshes)
    pieces = replay.pieces(data, "slab")
    cov = replay.audit_collision_coverage(data, pieces)
    if (
        cov["total_manifest_parts"] != EXPECTED_TOTAL_PARTS
        or cov["solid_part_count"] != EXPECTED_SOLID_PARTS
        or cov["covered_solid_part_count"] != EXPECTED_SOLID_PARTS
        or cov["omitted_reference_count"] != EXPECTED_REFERENCE_PARTS
        or cov["missing_solid_parts"]
    ):
        raise Working416ManifestError(f"Collision coverage gate failed: {cov}")

    piece_names = {name for name, _link, _soft, _verts in pieces}
    missing_contacts = sorted(set(REQUIRED_CONTACTS) - piece_names)
    if missing_contacts:
        raise Working416ManifestError(f"Contact meshes missing from collision pieces: {missing_contacts}")
    non_soft_contacts = sorted(
        {name for name, _link, soft, _verts in pieces if name in REQUIRED_CONTACTS and not soft}
    )
    if non_soft_contacts:
        raise Working416ManifestError(f"Cast contact meshes not marked soft in collision pieces: {non_soft_contacts}")

    return data, pieces, cov, proof
