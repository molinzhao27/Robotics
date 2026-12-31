"""Package host-path-free Linux slicing transfer bundle for Option C middle passive look sample."""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path
from typing import Any

HAND20_ROOT = Path(__file__).resolve().parents[2]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

from qualification.profile_sample.option_c_build import SPEC, sha256_file  # noqa: E402


def package_option_c_transfer(out_dir: Path) -> dict[str, Any]:
    vrep = json.loads((out_dir / "verification_report.json").read_text(encoding="utf-8"))
    if not vrep["all_passed"]:
        raise RuntimeError("Refusing to stage transfer/: verification_report all_passed is False")
    bsum = json.loads((out_dir / "build_summary.json").read_text(encoding="utf-8"))

    xfer = out_dir / "transfer"
    xfer.mkdir(parents=True, exist_ok=True)

    part_names = ("option_c_tip_positive", "option_c_medial_gauge", "option_c_plan_gauge", "option_c_plate")
    parts_meta: dict[str, Any] = {}
    for nm in part_names:
        for ext in ("step", "stl"):
            shutil.copy2(out_dir / f"{nm}.{ext}", xfer / f"{nm}.{ext}")
        parts_meta[nm] = {
            "bbox_mm": vrep["parts"][nm]["step_bbox_mm"],
            "volume_mm3": vrep["parts"][nm]["step_volume_mm3"],
            "step_sha256": sha256_file(xfer / f"{nm}.step"),
            "stl_sha256": sha256_file(xfer / f"{nm}.stl"),
        }

    pf = vrep["profile_fidelity_mm"]
    oh = vrep["checks"]["support_free_overhangs"]
    lines = [
        "# HAND20 Slim Option C Middle Fingertip — 1:1 Passive Look Sample (`profile214`)",
        "",
        "**Label:** PASSIVE LOOK SAMPLE ONLY — visual & in-hand 1:1 appearance check. No motors, no hardware, no functional pockets, no kerf/safety/product claims.",
        "**Reference authority:** `verification/fingertips/option_c.py` (`option_c_reference.json` SHA-256 `a52f9bbc48f555a496c9ab199486f3c04675c7ee81d16acb1466140be5de5868`, `L3 = 29.687 mm`, `apex_z = +4.000 mm`, `max_width = 19.082 mm`).",
        "",
        "## Kobra X Slicing Settings (Isolated Linux Slicing)",
        "- **Printer / Material:** Anycubic Kobra X, `0.40 mm` nozzle, PETG (white)",
        "- **Layers:** `0.12 mm` recommended (`0.12–0.16 mm`), `0.20 mm` first layer | 4 walls | 25% gyroid",
        "- **Supports / Brim:** **NONE** (all parts pre-oriented flat on `z_bed = 0`, `8.0 mm` plate gaps; do not rotate or rescale)",
        "- **Orientations:**",
        "  - `option_c_tip_positive`: upright on flat `y=0` DIP base (`z_bed=0`), distal apex UP",
        "  - `option_c_medial_gauge` / `option_c_plan_gauge`: flat on bed (`z_bed=0`), cutout UP",
        "  - `option_c_plate`: grouped 3-part plate ready for single-plate slicing",
        "",
        "## Profile Fidelity & Printability Proof",
        f"- **L3 reach:** `{pf['L3_actual_mm']:.3f}` mm (ref `{pf['L3_ref_mm']:.3f}`, err `{pf['L3_err_mm']:.4f}` mm)",
        f"- **Max width:** `{pf['max_width_actual_mm']:.3f}` mm (ref `{pf['max_width_ref_mm']:.3f}`, err `{pf['max_width_err_mm']:.4f}` mm)",
        f"- **Silhouette max errors:** dorsal `{pf['dorsal_max_err_mm']:.4f}` mm, palmar `{pf['palmar_max_err_mm']:.4f}` mm, plan half-width `{pf['plan_hw_max_err_mm']:.4f}` mm (all `<= 0.10 mm`)",
        f"- **Support-free overhangs (`>45°`):** tip `{oh['tip_positive_gt45_mm2']:.2f}` mm², medial gauge `{oh['medial_gauge_gt45_mm2']:.2f}` mm², plan gauge `{oh['plan_gauge_gt45_mm2']:.2f}` mm²",
        "- **Gauge clearance & tabs:** `+0.20 mm` radial silhouette clearance + `20 x 10 mm` shrinkage calibration tabs + witness notches at collar (`y=9.22`), nail root (`12.31`), nail tip (`29.03`), and apex (`29.687`).",
        "",
        "## File SHA-256 Hashes",
    ]
    for nm in part_names:
        lines.append(f"- `{nm}.stl`: `{parts_meta[nm]['stl_sha256']}`")
        lines.append(f"- `{nm}.step`: `{parts_meta[nm]['step_sha256']}`")

    rd_p = xfer / "README_SLICING.md"
    rd_p.write_text("\n".join(lines) + "\n", encoding="utf-8")

    files = {
        p.name: {"bytes": p.stat().st_size, "sha256": sha256_file(p)}
        for p in sorted(xfer.iterdir())
        if p.is_file() and p.name != "manifest.json"
    }
    manifest = {
        "schema": "hand20.profile_sample_option_c_transfer.v1",
        "kit_id": SPEC["kit_id"],
        "sample_label": SPEC["sample_label"],
        "status": SPEC["status"],
        "reference_digests": vrep["reference_digests"],
        "reference_L3_mm": bsum["reference_summary"]["L3_apex_y_mm"],
        "all_checks_passed": True,
        "profile_fidelity_mm": pf,
        "slicing_profile": {
            "printer": SPEC["printer"],
            "nozzle_mm": SPEC["nozzle_mm"],
            "material": SPEC["material"],
            "layer_height_mm": SPEC["layer_height_mm"],
            "layer_height_range_mm": SPEC["layer_height_range_mm"],
            "first_layer_mm": SPEC["first_layer_mm"],
            "walls": 4,
            "infill": "25% gyroid",
            "supports": "none",
            "brim": "none",
        },
        "parts": parts_meta,
        "files": files,
    }
    (xfer / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dir", required=True)
    args = parser.parse_args()
    m = package_option_c_transfer(Path(args.dir))
    print(f"Wrote transfer/ ({len(m['files'])} files + manifest.json)")


if __name__ == "__main__":
    main()
