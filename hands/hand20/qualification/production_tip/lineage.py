"""Check R120 L8 tooling inputs against the neutral hand, without rebuilding any CAD."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from .envelope import (
    BBox3D, OPTION_C_L3_MM,
    check_identity, current_profile_and_skeleton_hashes, derive_envelope_from_geometry,
    sha256_file, validate_option_c_inputs,
)

ROOT = Path(__file__).resolve().parents[2]
# Source table recorded in the working proof. It covers the Plate builders, wiring,
# solved shapes, profile and kernel pins. The motion reader and its inputs are separate.
PLATE_TABLE_SHA256 = "91e875ec94aee1024a30e0ce7b9d16ce7c6377da5a61e9a2f185c7c9fb9d2ab3"
WIRE_STAMP = "0ba8aacb2a20a409"
EXTRA_INPUTS = {
    "slim/architecture/motion_guard.py": "0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9",
    "slim/reach/results/waypoints.json": "336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8",
    "slim/reach/results/contacts.json": "74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f",
}
# The bare export has no checksum index. The other two indices are pinned in
# addition to the individual authoritative files, so a local reseal cannot help.
EXPORTS = {
    "bare": {
        "manifest.json": "39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816",
        "assembly.step": "3cd65e14718ad695230af568ea33a27ba798a1bec36ed782e13af9b7aef331bd",
        "assembly.glb": "5a2f7ce9ebc538a369350e347ff69f2cbffe00768e8cb186f7e1784d5466f9ad",
    },
    "plate": {
        "manifest.json": "a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f",
        "assembly.step": "5785cd47a8dd40da276a7cfeaf92ddce51aa45968c176ebd1a34ffed2c3461f9",
        "assembly.glb": "d33e9e51814a63a7a546360d17e4b6ea003cad6a18f2e4341b748805c2977c08",
        "SHA256SUMS": "32fa27918400b153cbad4612233be5661d4fd48a7f95ff9729649bff10af900c",
    },
    "working": {
        "manifest.json": "270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d",
        "working_hand.json": "0f2dccdf0235c0aad7e6f32da9d79d78d365fe7e12c9536486e8187547361afb",
        "assembly.step": "3c2bfec94d0f5ef0c38ff77b9272bb9f3b7638311201cb10ef64a5b23147d881",
        "assembly.glb": "441019c7d311b8a782b2dba4f17dd87bbaf0e0c53a344a59d22b83eb3edfdf91",
        "SHA256SUMS": "34101544474c8d0ae317a99c167f819a1c8df6c6ce7ac629504d3a0a63312c45",
    },
}


def _check_file(root: Path, name: str, digest: str) -> None:
    path = root / name
    if not path.is_file() or path.resolve() != root.resolve() / name or sha256_file(path) != digest:
        raise ValueError(f"R120 L8: missing, redirected or changed {name}")


def source_identity(root: Path = ROOT) -> dict:
    """Validate the installed source and solved wire identities, before deriving tooling."""
    from slim import profile
    from slim.architecture import motion_sources

    profile_sha, skeleton_sha = current_profile_and_skeleton_hashes(root)
    check_identity(profile_sha, skeleton_sha)
    thumb = profile.CONFIG["digits"]["thumb"]
    if (profile.CONFIG["handedness"], thumb["roll"], thumb["seat_cant_deg"]) != ("right", -120, 8):
        raise ValueError("Expected right R120 L8")
    for name, digest in EXTRA_INPUTS.items():
        _check_file(root, name, digest)
    table = motion_sources.table(root)
    table_sha = hashlib.sha256(json.dumps(table, sort_keys=True).encode()).hexdigest()
    if table_sha != PLATE_TABLE_SHA256:
        raise ValueError(f"R120 L8: changed Plate sources ({table_sha})")
    # Use the same reader-first import order as tools.working_hand.core.
    from slim.wiring import shapes, simulate

    shapes.world()
    stamp = simulate.stamp()
    if stamp != WIRE_STAMP:
        raise ValueError("R120 L8: changed wiring stamp")
    return {
        "profile_sha256": profile_sha, "skeleton_sha256": skeleton_sha,
        "sources_table_sha256": table_sha, "wire_stamp": stamp,
        "extra_inputs_sha256": dict(EXTRA_INPUTS),
    }


def checked_export(root: Path, role: str) -> dict:
    """Check the exact neutral export before trusting a path or reading a mesh."""
    pins = EXPORTS[role]
    for name, digest in pins.items():
        _check_file(root, name, digest)
    manifest = json.loads((root / "manifest.json").read_bytes())
    if role == "bare":
        for row in manifest["parts"]:
            _check_file(root, row["stl"], row["stl_sha256"])
    else:
        for line in (root / "SHA256SUMS").read_text().splitlines():
            digest, name = line.split("  ", 1)
            if name not in pins:
                _check_file(root, name, digest)
    return manifest


def checked_working_cup(manifest: Path) -> dict:
    """Identify the unmodified little cup. This never establishes A2 equivalence."""
    if manifest.name != "manifest.json":
        raise ValueError("Expected the neutral working manifest.json")
    data = checked_export(manifest.parent, "working")
    return next(row for row in data["parts"] if row["name"] == "plate_little_dip_cup")


def _local_bounds(root: Path, row: dict) -> BBox3D:
    import numpy as np
    import trimesh
    from slim import profile

    mesh = trimesh.load_mesh(root / row["stl"], process=False)
    mesh.apply_transform(np.linalg.inv(profile.drive_frame(row["link"])) @ row["world_from_stl"])
    return BBox3D(*map(float, mesh.bounds.T.ravel()))


def diagnose(bare: Path, plate: Path, working: Path) -> dict:
    """Re-run the assembler's own parent and working proof, then check the cup envelopes."""
    source = source_identity()
    for role, root in (("bare", bare), ("plate", plate), ("working", working)):
        checked_export(root, role)
    from slim import mechanical_digits as md
    from tools.working_hand import core

    parents = core.load_parents(bare, EXPORTS["bare"]["manifest.json"], plate, EXPORTS["plate"]["manifest.json"])
    proof = core.verify(working, parents)
    cups = {}
    for digit in OPTION_C_L3_MM:
        link = f"{digit}_dip"
        cup = parents.plate[f"plate_{link}_cup"]
        tip = parents.bare[f"{link}_tip"]
        cup_box = _local_bounds(plate, cup)
        tip_box = _local_bounds(bare, tip)
        length = float(md.lengths(digit)[2])
        validate_option_c_inputs(digit, length, cup_box, tip_box,
                                 source["profile_sha256"], source["skeleton_sha256"])
        envelope = derive_envelope_from_geometry(digit, cup_box, apex_z_mm=4.0 * md._NAIL_SPEC[digit][-1])
        if not envelope.wall_audit_passed:
            raise ValueError(f"{digit}: failed analytical mold wall check ({envelope.worst_void_pair})")
        cups[digit] = {
            "stl_sha256": cup["stl_sha256"], "core_stl_sha256": tip["stl_sha256"],
            "length_mm": length, "cup_y_mm": [cup_box.ymin, cup_box.ymax],
            "core_ymax_mm": tip_box.ymax, "analytical_wall_min_mm": envelope.worst_void_wall_mm,
            "limiting_pair": envelope.worst_void_pair,
        }
    return {
        "schema": "hand20.production_tip.neutral_lineage.v1",
        "source": source, "exports_sha256": EXPORTS, "working_proof": proof,
        "cups": cups, "nominal_geometry_only": True, "working_little_is_a2": False,
        "mold_readback_performed": False, "physical_test": False, "powered_authorization": False,
    }


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in EXPORTS:
        parser.add_argument(f"--{name}", required=True, type=Path, help=f"neutral {name} export directory")
    args = parser.parse_args(argv)
    result = diagnose(args.bare, args.plate, args.working)
    print(json.dumps(result, indent=2, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    main()
