"""Generate fabrication handoff manifest.json with SHA-256 hashes for staged artifacts."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.profile_sample.build import SPEC, sha256_file  # noqa: E402


PART_HANDOFF: dict[str, dict[str, Any]] = {
    "tip_positive": {
        "role": "1:1 solid detailed middle fingertip positive (passive appearance check)",
        "orientation": "DIP flat face (y=0) on build plate (z_bed=0), distal apex UP (+z_bed), dorsal facing +y_bed",
        "supports": "none",
        "tolerances_mm": {
            "length_L3_dip_to_apex": {"nominal": 26.187, "print_target": "+/-0.20"},
            "apex_height_z": {"nominal": 4.000, "cad_limit": "+/-0.05"},
            "nail_end_y": {"nominal": 25.500, "distal_reveal": 0.687},
            "nail_sulcus_groove": {"radius": 0.22, "depth": 0.20},
            "elephant_foot_chamfer_dip": 0.35,
            "cad_section_vs_frozen": "+/-0.15",
        },
    },
    "medial_silhouette_gauge": {
        "role": "Stand-up 1:1 medial (Y-Z) negative silhouette template with calibration notches",
        "orientation": "Flat on build plate (4.0 mm thick); stands upright on desk on flat bottom edge",
        "supports": "none",
        "tolerances_mm": {
            "radial_negative_clearance": {"nominal": 0.20, "cad_limit": "+/-0.06"},
            "elephant_foot_bottom_relief": 0.30,
            "notches_top_y": [9.80, 17.50, 25.50, 26.187],
            "notches_distal_z": [0.00, 4.00],
        },
    },
    "plan_silhouette_gauge": {
        "role": "Flat 1:1 dorsal plan (X-Y) negative silhouette gauge with 20x10 mm shrinkage calibration tab",
        "orientation": "Flat on build plate (3.2 mm thick)",
        "supports": "none",
        "tolerances_mm": {
            "radial_negative_clearance": {"nominal": 0.20, "cad_limit": "+/-0.06"},
            "elephant_foot_bottom_relief": 0.30,
            "calibration_tab": {"width_x": 20.00, "length_y": 10.00, "cad_limit": "+/-0.03"},
            "notches_side_y": [9.80, 17.50, 25.50, 26.187],
        },
    },
    "plate": {
        "role": "Combined 3-part compact Kobra X build plate (8.0 mm XY part spacing)",
        "orientation": "As exported (z_bed=0), ready for offline slicing on PC",
        "supports": "none",
        "tolerances_mm": {"min_part_gap_xy": 8.0},
    },
}


def write_manifest(out_dir: Path) -> dict[str, Any]:
    """Collect build summary, verification report, and SHA-256 hashes of all staged files."""
    build_sum = json.loads((out_dir / "build_summary.json").read_text(encoding="utf-8"))
    ver_rep = json.loads((out_dir / "verification_report.json").read_text(encoding="utf-8"))

    files: dict[str, dict[str, Any]] = {}
    for p in sorted(out_dir.iterdir()):
        if p.is_file() and p.name != "manifest.json":
            files[p.name] = {
                "bytes": p.stat().st_size,
                "sha256": sha256_file(p),
            }

    manifest = {
        "schema": "hand20.profile_sample_manifest.v1",
        "kit_id": SPEC["kit_id"],
        "slicing_handoff": {
            "printer": SPEC["printer"],
            "nozzle_mm": SPEC["nozzle_mm"],
            "material": SPEC["material"],
            "layer_height_recommended_mm": SPEC["layer_height_mm"],
            "layer_height_range_mm": SPEC["layer_height_range_mm"],
            "first_layer_mm": SPEC["first_layer_mm"],
            "walls": 4,
            "infill": "20-25% gyroid",
            "supports": "none",
            "brim": "none",
            "offline_slicing_note": "Slicing performed offline on PC by separate team; do not rotate or rescale.",
        },
        "reference_schema": build_sum["reference_schema"],
        "reference_sha256": build_sum["reference_sha256"],
        "verification_all_passed": bool(ver_rep["all_passed"]),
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
        help="Directory containing staged artifacts",
    )
    args = parser.parse_args()
    m = write_manifest(Path(args.dir))
    print(f"Wrote manifest.json ({len(m['files'])} files, all_passed={m['verification_all_passed']})")


if __name__ == "__main__":
    main()
