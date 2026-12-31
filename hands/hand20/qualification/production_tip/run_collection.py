"""One-command generator & host-path-free Linux transfer packager for Option-C cup tooling."""
from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path
from typing import Any

from build import FINGER_DIGITS, SPEC, build_digit, checked_nominal, part_names_for_digit
from qualification.production_tip.envelope import OPTION_C_PROFILE_SHA256, OPTION_C_SKELETON_SHA256, sha256_file
from verify import verify_digit


# The 416 geometry includes an unrelieved little cup. The nominal little mold
# is superseded in 10c. A2 has its own bench checks and never enters this pack.
TRANSFER_DIGITS = tuple(d for d in FINGER_DIGITS if d != "little")


def _validate_digits(digits: tuple[str, ...], transfer: bool) -> None:
    if not digits or len(set(digits)) != len(digits) or set(digits) - set(FINGER_DIGITS):
        raise ValueError("Expected distinct Option C fingers")
    if transfer and "little" in digits:
        raise ValueError("Nominal little tooling is held. Use --no-transfer for geometry checks.")


def package_transfer(root_dir: Path, digits: tuple[str, ...]) -> dict[str, Any]:
    """Create host-path-free transfer/ pack with separate per-digit 3-STL tooling sets."""
    _validate_digits(digits, transfer=True)
    records = {d: checked_nominal(root_dir / d, d) for d in digits}
    xfer = root_dir / "transfer"
    xfer.mkdir(parents=True, exist_ok=False)
    per_digit: dict[str, Any] = {}
    for d in digits:
        d_dir = root_dir / d
        names = part_names_for_digit(d)
        bsum, vrep = records[d]
        set_dir = xfer / d
        set_dir.mkdir(parents=True, exist_ok=True)
        stl_map = {
            f"prod_c_{d}_mandrel.stl": names["mandrel"],
            f"prod_c_{d}_mold_pos.stl": names["mold_pos"],
            f"prod_c_{d}_mold_neg.stl": names["mold_neg"],
        }
        parts_out = {}
        for dst_name, src_stem in stl_map.items():
            dst_p = set_dir / dst_name
            shutil.copy2(d_dir / f"{src_stem}.stl", dst_p)
            if sha256_file(dst_p) != bsum["parts"][src_stem]["stl"]["sha256"]:
                raise ValueError(f"{d}: STL changed during transfer")
            parts_out[dst_name] = {
                "bytes": dst_p.stat().st_size,
                "sha256": sha256_file(dst_p),
                "bbox_mm": vrep["parts"][src_stem]["step_bbox_mm"],
                "volume_mm3": vrep["parts"][src_stem]["step_volume_mm3"],
                "overhangs": vrep["parts"][src_stem]["overhangs"],
            }

        per_digit[d] = {
            "digit_params": bsum["digit_params"],
            "envelope": bsum["envelope"],
            "parts": parts_out,
            "brep_parity": vrep["brep_parity"],
            "extraction_and_walls": vrep["extraction_and_walls"],
            "elastomer_volume_estimate": vrep["elastomer_volume_estimate"],
            "fcl_registration": vrep["checks"]["fcl_registration_zero_interference"],
            "nozzle_thin_wall_free": vrep["checks"]["nozzle_thin_wall_free"],
            "void_wall_worst_mm": vrep["checks"]["void_to_void_wall_clearance"]["worst_wall_mm"],
        }

    lines = [
        "# HAND20 R120 L8 cold bench mold trial",
        "",
        f"Bench sets for {', '.join(digits)}. The nominal little mold is retired from transfer. A2 is a separate trial.",
        f"**Pinned Inputs:** `profile.json` `{OPTION_C_PROFILE_SHA256[:12]}`, canonical skeleton `{OPTION_C_SKELETON_SHA256[:12]}`, Option-C `LONG_L3` (`index=28.110`, `middle=29.687`, `ring=27.607`, `little=25.455 mm`).",
        "**Fix vs `cast218`:** Moved palmar pour runner from `z=-10.0` to `z=-12.2 mm` (palmar block `z0=-21.5 mm`, palmar cones/clamps `z=-17.5 mm`) and made pour gate enter perpendicularly along `+Z` at `y=12.8 mm`, eliminating the `0.23–0.25 mm` runner-to-cavity knife-edge sliver at `z_bed=14.84–15.20 mm` with `>= 1.39 mm` solid PETG wall and zero cup geometry changes.",
        "**Excluded:** Nails (printed separately), elastomer cup reference STLs, duplicate assemblies, and thumb (soft TPU95A cap).",
        "**Status:** Unvalidated unpowered cold bench casting trial only. No motor contact, curing, bonding, retention, or hardware claims.",
        "",
        "## Kobra X Slicing Settings (Isolated Linux Slicing)",
        "- **Printer / Material:** Anycubic Kobra X, `0.40 mm` nozzle, PETG",
        "- **Layers:** `0.12 mm` recommended (`0.12–0.16 mm`), `0.20 mm` first | 4 walls | 25% gyroid",
        "- **Supports / Brim:** **NONE** (all STLs pre-oriented flat on `z_bed = 0`; do not rotate or rescale)",
        "- **Orientations:** `prod_c_<d>_mandrel.stl` upright on `y=0` base (apex UP); `prod_c_<d>_mold_pos.stl` & `prod_c_<d>_mold_neg.stl` flat on outer back (`x=±16`, cavity & parting face UP).",
        "- **Shared hardware:** Common `38 × 40 × 16 mm` outer half block (`y=[0,38]`, `z=[-21.5,+18.5]`), 4× M3×35 clamp bolts (`(3.0,+14.5), (3.0,-17.5), (34.5,+14.5), (34.5,-17.5)`), 4× chamfered registration cones (`(8.5,+14.0), (8.5,-17.5), (28.5,+14.0), (28.5,-17.5)`, `worst_wall >= 1.25 mm`), keyed 6-DOF mandrel base/shank.",
        "",
        "## Per-Digit Parity, Walls & Release Summary",
        "| Digit | `L3` (mm) | BRep Parity (`dVol%` / `p99`) | Powered Floor | Exact Mandrel Floor | Cuticle Bridge | Peel `+X/-X` (mm) | Mandrel `>45°` (non-bead / bead) | Net / Fill (mL) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for d in digits:
        di = per_digit[d]
        bp, ew, ev = di["brep_parity"], di["extraction_and_walls"], di["elastomer_volume_estimate"]
        oh_m = di["parts"][f"prod_c_{d}_mandrel.stl"]["overhangs"]
        lines.append(
            f"| `{d}` | `{di['digit_params']['length_mm']:.3f}` | `{bp['vol_diff_pct']:.3f}%` / `{bp['mesh_sym_p99_mm']:.4f}` mm | "
            f"`{ew['projected_powered_seat_floor_min_mm']:.3f}` mm | `{ew['nail_to_exact_mandrel_min_mm']:.3f}` mm | "
            f"`{ew['proximal_cuticle_bridge_mm']:.3f}` mm | `{ew['lateral_peel_pos_neg_mm'][0]:.2f}/{ew['lateral_peel_pos_neg_mm'][1]:.2f}` | "
            f"`{oh_m['non_bead_gt_45_area_mm2']:.2f}` / `{oh_m['bead_band_gt_45_area_mm2']:.2f}` mm² | "
            f"`{ev['exact_cup_net_ml']:.2f}` / `{ev['total_mold_fill_est_ml']:.2f}` |"
        )

    lines += [
        "",
        "## Assembly, Venting, Demold & Post-Cast Mouth Trim",
        "1. **Dry-fit & parting lap:** Lightly lap `x=0` faces on 400-grit paper; confirm 4 cones seat flush and mandrel clears both halves (`0.10 mm` radial / `0.15 mm` axial) with 4× M3×35 bolts finger-tight.",
        "2. **Dry vent & seal check:** Confirm unobstructed airflow from bottom palmar funnel (`z=-12.2 mm`, `r=1.5 mm` runner -> perpendicular `Ø2.6 mm` gate at `y=12.8 mm`) out both distal apex riser (`Ø1.7 mm`) and dorsal proximal cuticle bleeder (`1.3 mm` sq).",
        "3. **Release & elastomer compliance:** Apply mold release to mandrel (especially `0.25 mm` bead groove at `y=12.95..13.55`). Bound trial to compliant **Shore 40A–60A** elastomer (~3.5% hoop strain over bead); do not pull high-durometer (`>80A`) materials dry.",
        "4. **Demold & post-cast trim:** Open halves gently along `±X`, then slip cured cup `+Y` off mandrel. Snip the single perpendicular `Ø2.6 mm` palmar gate stub at `y=12.8 mm` and any `<=0.10 mm` flash along the `_mouth(slope)` rear skirt flush with curved micro-scissors against a protective spacer.",
        "",
        "## SHA-256 Hashes (Per-Digit Tooling STLs)",
    ]
    for d in digits:
        for fn, info in sorted(per_digit[d]["parts"].items()):
            lines.append(f"- `{d}/{fn}`: `{info['sha256']}`")

    rd_p = xfer / "README_SLICING.md"
    rd_p.write_text("\n".join(lines) + "\n", encoding="utf-8")

    manifest = {
        "schema": "hand20.production_tip_option_c_transfer_pack.v2",
        "pack_id": "r120_l8_option_c_bench_tooling",
        "source": records[digits[0]][0]["source"],
        "physical_casting_on_hold": True,
        "no_certification": True,
        "status": SPEC["status"],
        "profile_sha256": OPTION_C_PROFILE_SHA256,
        "skeleton_sha256": OPTION_C_SKELETON_SHA256,
        "includes_nails": False,
        "includes_sleeve_stl": False,
        "printer_profile": {
            "printer": "Anycubic Kobra X",
            "nozzle_mm": 0.40,
            "material": "PETG",
            "layer_height_mm": 0.12,
            "layer_height_range_mm": [0.12, 0.16],
            "first_layer_mm": 0.20,
            "walls": 4,
            "infill": "25% gyroid",
            "supports": "none",
            "brim": "none",
        },
        "digits": per_digit,
        "readme_sha256": sha256_file(rd_p),
    }
    (xfer / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True)
    parser.add_argument("--digits", help="Comma-separated fingers. Nominal little requires --no-transfer.")
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--no-transfer", action="store_true")
    args = parser.parse_args()
    default = FINGER_DIGITS if args.no_transfer else TRANSFER_DIGITS
    digits = default if args.digits is None else tuple(d.strip() for d in args.digits.split(","))
    _validate_digits(digits, transfer=not args.no_transfer)
    root = Path(args.out)
    root.mkdir(parents=True, exist_ok=True)

    all_ok = True
    for d in digits:
        d_dir = root / d
        build_digit(d, d_dir)
        rep = verify_digit(d, d_dir)
        if not rep["all_passed"]:
            all_ok = False
        bp, ew = rep["brep_parity"], rep["extraction_and_walls"]
        oh_m = rep["parts"][part_names_for_digit(d)["mandrel"]]["overhangs"]
        fcl = rep["checks"]["fcl_registration_zero_interference"]
        tw = rep["checks"]["nozzle_thin_wall_free"]
        print(
            f"[prod-c:{d:6s}] passed={rep['all_passed']} dVol={bp['vol_diff_pct']:.3f}% p99={bp['mesh_sym_p99_mm']:.4f} "
            f"fcl={fcl['mandrel_vs_pos_min_mm']:.3f}/{fcl['mandrel_vs_neg_min_mm']:.3f} "
            f"thin_hits={tw['mold_pos_hits']}/{tw['mold_neg_hits']} "
            f"floor_exact={ew['nail_to_exact_mandrel_min_mm']:.3f} non_bead_oh={oh_m['non_bead_gt_45_area_mm2']:.2f} "
            f"bead_oh={oh_m['bead_band_gt_45_area_mm2']:.2f}"
        )

    if not args.no_render and all_ok:
        from render_proof import render_collection_card

        card = render_collection_card(root, digits=digits)
        print(f"Wrote {card.name} ({card.stat().st_size} bytes)")
    if not args.no_transfer and all_ok:
        package_transfer(root, digits=digits)
        print(f"Wrote transfer/ pack for {len(digits)} digits")
    if not all_ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
