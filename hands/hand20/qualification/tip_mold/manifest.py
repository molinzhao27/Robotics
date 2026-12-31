"""Generate fabrication handoff manifest.json with SHA-256 hashes for staged tip_mold artifacts."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.tip_mold.build import SPEC, sha256_file  # noqa: E402

PART_HANDOFF: dict[str, dict[str, Any]] = {
    "tip44_mandrel": {
        "role": "Unpowered solid middle tip44 casting mandrel (no screw holes or tongue pocket) with keyed 6-DOF registration shank",
        "orientation": "Standing upright on flat y=0 base (z_bed=0), distal apex UP (+z_bed)",
        "supports": "none",
        "notes": "Keyed +Z dorsal 2.0 mm chamfers prevent upside-down assembly; 0.35 mm bottom elephant-foot chamfer.",
    },
    "mold_half_pos": {
        "role": "+X split mold half with 4 tapered registration cones, bottom-up pour channel, apex riser vent, and dorsal bleeder",
        "orientation": "Flat on outer back (x=+16 on z_bed=0), x=0 parting face & cavity UP (+z_bed)",
        "supports": "none",
        "notes": "Lightly lap flat x=0 parting face on 400-grit paper on a flat glass/granite block before first trial.",
    },
    "mold_half_neg": {
        "role": "-X split mold half with 4 matching +0.20 mm clearance alignment sockets (0.35 mm mouth chamfer) and mirrored channels",
        "orientation": "Flat on outer back (x=-16 on z_bed=0), x=0 parting face & cavity UP (+z_bed)",
        "supports": "none",
        "notes": "Matches mold_half_pos via 4 tapered cones (+0.20 mm radial, +0.40 mm depth, 0.35 mm mouth lead-in) and 4 x Ø3.4 mm M3 clamp holes (>=1.40 mm solid PETG wall everywhere).",
    },
    "plate": {
        "role": "Grouped compact 3-part Kobra X trial plate (8.0 mm XY spacing, bed clear at z_bed=0)",
        "orientation": "As exported (z_bed=0), ready for isolated PC slicing; do not rotate or rescale",
        "supports": "none",
        "notes": "Fits easily on Kobra X 260x260 mm bed (~112 x 34 x 24.2 mm, ~38 cm3 PETG).",
    },
}


def write_manifest(out_dir: Path) -> dict[str, Any]:
    build_sum = json.loads((out_dir / "build_summary.json").read_text(encoding="utf-8"))
    ver_rep = json.loads((out_dir / "verification_report.json").read_text(encoding="utf-8"))

    files: dict[str, dict[str, Any]] = {}
    for p in sorted(out_dir.iterdir()):
        if p.is_file() and p.name != "manifest.json":
            files[p.name] = {"bytes": p.stat().st_size, "sha256": sha256_file(p)}

    manifest = {
        "schema": "hand20.tip_mold_manifest.v1",
        "kit_id": SPEC["kit_id"],
        "status": SPEC["status"],
        "slicing_handoff": {
            "printer": SPEC["printer"],
            "nozzle_mm": SPEC["nozzle_mm"],
            "material": SPEC["material"],
            "layer_height_recommended_mm": SPEC["layer_height_recommended_mm"],
            "layer_height_range_mm": SPEC["layer_height_range_mm"],
            "first_layer_mm": SPEC["first_layer_mm"],
            "walls": 4,
            "infill": "25% gyroid",
            "supports": "none",
            "brim": "none",
            "offline_slicing_note": "Isolated PC slicing by separate team; do not rotate or rescale.",
        },
        "reference_schema": build_sum["reference_schema"],
        "reference_sha256": build_sum["reference_sha256"],
        "verification_all_passed": bool(ver_rep["all_passed"]),
        "formation_gap_3d": ver_rep["formation_gap_3d"],
        "elastomer_volume_estimate": ver_rep.get("elastomer_volume_estimate", {}),
        "void_wall_audit": ver_rep["checks"].get("void_to_void_wall_clearance", {}),
        "parts": {
            name: {
                **PART_HANDOFF[name],
                "bbox_mm": ver_rep["parts"][name]["step_bbox_mm"],
                "volume_mm3": ver_rep["parts"][name]["step_volume_mm3"],
                "step_sha256": files[f"{name}.step"]["sha256"],
                "stl_sha256": files[f"{name}.stl"]["sha256"],
            }
            for name in PART_HANDOFF
        },
        "files": files,
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dir",
        default=str(Path(__file__).resolve().parent / "exports"),
        help="Directory containing staged tip_mold artifacts",
    )
    args = parser.parse_args()
    m = write_manifest(Path(args.dir))
    print(f"Wrote manifest.json ({len(m['files'])} files, all_passed={m['verification_all_passed']})")


if __name__ == "__main__":
    main()
