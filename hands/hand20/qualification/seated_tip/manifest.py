"""Generate fabrication handoff manifest.json with SHA-256 hashes for single-digit & 4-finger p58 kits."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from build import FINGER_DIGITS, SPEC, part_names_for_digit, sha256_file


def _part_handoff_for_digit(digit: str) -> dict[str, dict[str, Any]]:
    names = part_names_for_digit(digit)
    return {
        names["mandrel"]: {
            "role": f"Unpowered solid {digit} hard tip + crescent-mouth neck mandrel (no screw holes) + common keyed 6-DOF shank",
            "orientation": "Upright on flat y=0 base (z_bed=0), distal apex UP",
            "supports": "none",
            "brim": "none",
        },
        names["mold_pos"]: {
            "role": f"+X split mold half ({digit}) on common 34x37x16 mm block with live p58 crescent cup & nail seat",
            "orientation": "Flat on outer back (x=+16 on z_bed=0), x=0 parting face & cavity UP",
            "supports": "none",
            "brim": "none",
        },
        names["mold_neg"]: {
            "role": f"-X split mold half ({digit}) on common 34x37x16 mm block with +0.20 mm/0.35 mm chamfered sockets",
            "orientation": "Flat on outer back (x=-16 on z_bed=0), x=0 parting face & cavity UP",
            "supports": "none",
            "brim": "none",
        },
        names["nail"]: {
            "role": f"Live p58 Plate {digit} nail for dry-fit/insertion trial",
            "orientation": "+90 deg on-edge with cuticle land on z_bed=0",
            "supports": "none",
            "brim": "3 mm outer brim recommended on nail only",
        },
        names["plate"]: {
            "role": f"Grouped compact 4-part Kobra X trial plate for {digit} (8.0 mm XY gaps, bed clear at z_bed=0)",
            "orientation": "As exported (z_bed=0), ready for isolated PC Linux slicing; do not rotate or rescale",
            "supports": "none",
            "brim": f"3 mm on {names['nail']} (or slice nail separately with brim)",
        },
    }


def write_manifest(
    out_dir: Path,
    cast_dir: Path | None = None,
    digit: str = "middle",
    stage_status: str | None = None,
) -> dict[str, Any]:
    build_sum = json.loads((out_dir / "build_summary.json").read_text(encoding="utf-8"))
    ver_rep = json.loads((out_dir / "verification_report.json").read_text(encoding="utf-8"))
    handoff = _part_handoff_for_digit(digit)

    def _build_for(target_dir: Path) -> dict[str, Any]:
        files = {
            p.name: {"bytes": p.stat().st_size, "sha256": sha256_file(p)}
            for p in sorted(target_dir.iterdir())
            if p.is_file() and p.name != "manifest.json"
        }
        m = {
            "schema": "hand20.seated_mold_manifest.v3",
            "kit_id": SPEC["kit_id"] if digit == "middle" else f"{SPEC['collection_kit_id']}_{digit}",
            "digit": digit,
            "status": stage_status or SPEC["status"],
            "seat_authority": SPEC["seat_authority"],
            "digit_params": build_sum.get("digit_params", {}),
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
                "brim_note": SPEC["nail_print_note"],
                "offline_slicing_note": "Isolated PC Linux slicing by separate team; do not rotate or rescale.",
            },
            "reference_sha256": build_sum["reference_sha256"],
            "verification_all_passed": bool(ver_rep["all_passed"]),
            "wall_risk_flags": ver_rep.get("wall_risk_flags", []),
            "cast_wall_3d": ver_rep["cast_wall_3d"],
            "elastomer_volume_estimate": ver_rep["elastomer_volume_estimate"],
            "void_wall_audit": ver_rep["checks"].get("void_to_void_wall_clearance", {}),
            "all_5_sweep": ver_rep.get("all_5_sweep", {}),
            "diff_vs_cast65": ver_rep.get("diff_vs_cast65", {}),
            "parts": {
                name: {
                    **handoff[name],
                    "bbox_mm": ver_rep["parts"][name]["step_bbox_mm"],
                    "volume_mm3": ver_rep["parts"][name]["step_volume_mm3"],
                    "step_sha256": files[f"{name}.step"]["sha256"],
                    "stl_sha256": files[f"{name}.stl"]["sha256"],
                }
                for name in handoff
                if f"{name}.stl" in files
            },
            "files": files,
        }
        (target_dir / "manifest.json").write_text(json.dumps(m, indent=2) + "\n", encoding="utf-8")
        return m

    m_full = _build_for(out_dir)
    if cast_dir is not None and cast_dir.is_dir():
        _build_for(cast_dir)
    return m_full


def write_collection_manifest(
    root_dir: Path,
    digits: tuple[str, ...] = FINGER_DIGITS,
    stage_status: str = "preflight_current_widths_before_wider_nails",
) -> dict[str, Any]:
    """Write master collection manifest.json binding all staged digit manifests & proof files."""
    per_digit: dict[str, Any] = {}
    all_passed = True
    all_flags: dict[str, list[str]] = {}
    ref_sha = None

    for d in digits:
        d_dir = root_dir / d
        dm = json.loads((d_dir / "manifest.json").read_text(encoding="utf-8"))
        ref_sha = ref_sha or dm["reference_sha256"]
        ok = bool(dm["verification_all_passed"])
        if not ok:
            all_passed = False
        flags = dm.get("wall_risk_flags", [])
        if flags:
            all_flags[d] = flags
        cw = dm["cast_wall_3d"]
        sp = cw["side_pull_sign_review"]
        per_digit[d] = {
            "passed": ok,
            "manifest_sha256": sha256_file(d_dir / "manifest.json"),
            "plate_stl_sha256": dm["parts"]["plate"]["stl_sha256"],
            "plate_step_sha256": dm["parts"]["plate"]["step_sha256"],
            "plate_bbox_mm": dm["parts"]["plate"]["bbox_mm"],
            "plate_volume_mm3": dm["parts"]["plate"]["volume_mm3"],
            "under_nail_min_mm": cw["under_nail_cast_in_place_min_mm"],
            "under_nail_median_mm": cw["under_nail_median_mm"],
            "cuticle_bridge_mm": cw["proximal_cuticle_bridge_mm"],
            "peel_depth_pos_neg_mm": [sp["est_plus_x_peel_depth_mm"], sp["est_minus_x_peel_depth_mm"]],
            "net_sleeve_ml": dm["elastomer_volume_estimate"]["seated_sleeve_net_ml"],
            "total_fill_ml": dm["elastomer_volume_estimate"]["total_mold_fill_est_ml"],
            "wall_risk_flags": flags,
        }

    top_files = {
        p.name: {"bytes": p.stat().st_size, "sha256": sha256_file(p)}
        for p in sorted(root_dir.iterdir())
        if p.is_file() and p.name != "manifest.json"
    }

    master = {
        "schema": "hand20.seated_mold_collection_manifest.v1",
        "kit_id": SPEC["collection_kit_id"],
        "status": stage_status,
        "publish_allowed": False,
        "seat_authority": SPEC["seat_authority"],
        "common_hardware_note": "All 4 finger molds share the exact 34x37x16 mm outer block, 4x M3 clamp bolt pattern, 4x registration cones, and keyed 6-DOF mandrel base/shank.",
        "thumb_exclusion_note": "Thumb (plate_thumb_ip_shell, soft TPU95A dorsal cap) is excluded from this 4-finger split-mold collection.",
        "reference_sha256": ref_sha,
        "required_min_floor_mm": SPEC["required_min_floor_mm"],
        "all_digits_passed": all_passed,
        "wall_risk_notifications": all_flags,
        "digits": per_digit,
        "top_level_files": top_files,
    }
    (root_dir / "manifest.json").write_text(json.dumps(master, indent=2) + "\n", encoding="utf-8")
    return master


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--digit", default="middle", choices=FINGER_DIGITS)
    parser.add_argument("--dir", default=str(Path(__file__).resolve().parent / "exports"))
    parser.add_argument("--cast-out", default=None)
    parser.add_argument("--stage-status", default=None)
    args = parser.parse_args()
    m = write_manifest(
        Path(args.dir),
        Path(args.cast_out) if args.cast_out else None,
        digit=args.digit,
        stage_status=args.stage_status,
    )
    print(f"[{args.digit}] Wrote manifest.json ({len(m['files'])} files, all_passed={m['verification_all_passed']})")


if __name__ == "__main__":
    main()
