"""CLI for HAND20 Slim Plate fingertip & nail assembly/removal path sweeps."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

for _name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VTK_SMP_MAX_THREADS"):
    os.environ.setdefault(_name, "1")

from .sweep import assess_all  # noqa: E402


def _fmt_path(rec: dict) -> str:
    if rec["rigid_clear"]:
        return f"CLEAR (max {rec['max_overlap_mm3']:.3f} mm³)"
    return (
        f"BLOCKED ({rec['max_overlap_mm3']:.2f} mm³ @ {rec.get('worst_s_mm', rec.get('worst_fraction'))}, "
        f"min_open={rec['min_opening_bound_mm']:.2f} mm, vs {rec.get('worst_obstacle', 'cup')})"
    )


def format_markdown(data: dict) -> str:
    lines = [
        f"# HAND20 Slim Plate Tip Assembly & Removal Path Report ({data['mode']})",
        "",
        f"- **Schema:** `{data['schema']}`",
        f"- **Candidate overlay SHA-256:** `{data['candidate_sha256'] or 'none (integrated source)'}`",
        f"- **Rigid flag threshold:** `> {data['overlap_flag_mm3']} mm³`",
        f"- **Scope:** {data['note']}",
        "",
        "## Summary Table (Rigid-Body Sweeps)",
        "",
        "| Digit | Source | Nail → Cup (`+Z`) | Nail → Cup (cuticle tilt) | Cup → Core (`+Y` axial) | Cup → Core (`+Z` dorsal) | Preassembled Nail vs Core (`+Y` / `+Z`) |",
        "|---|---|---|---|---|---|---|",
    ]
    for digit, d in data["digits"].items():
        n_z = _fmt_path(d["nail_onto_cup"]["dorsal_plus_Z"])
        n_t = _fmt_path(d["nail_onto_cup"]["cuticle_first_tilt_30deg"])
        c_y = _fmt_path(d["cup_onto_hardware"]["axial_plus_Y"])
        c_z = _fmt_path(d["cup_onto_hardware"]["dorsal_plus_Z"])
        nh_y = "CLEAR" if d["nail_vs_hardware_preassembled"]["axial_plus_Y"]["rigid_clear"] else "BLOCKED"
        nh_z = "CLEAR" if d["nail_vs_hardware_preassembled"]["dorsal_plus_Z"]["rigid_clear"] else "BLOCKED"
        lines.append(f"| **{digit}** | `{d['source']}` | {n_z} | {n_t} | {c_y} | {c_z} | `{nh_y}` / `{nh_z}` |")
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m verification.tip_assembly", description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="output directory for JSON and Markdown report")
    parser.add_argument("--candidate-file", type=Path, help="optional read-only WIP mechanical_digits.py overlay")
    parser.add_argument("--stem", default="tip_assembly", help="output file stem")
    args = parser.parse_args(argv)

    data = assess_all(candidate_path=args.candidate_file)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / f"{args.stem}.json").write_text(json.dumps(data, indent=2, sort_keys=True) + "\n")
    (args.out / f"{args.stem}.md").write_text(format_markdown(data))
    print(f"tip_assembly ({data['mode']}) -> {args.out / f'{args.stem}.md'}")
    for digit, d in data["digits"].items():
        print(
            f"  {digit:6s}: nail+Z={d['nail_onto_cup']['dorsal_plus_Z']['rigid_clear']} "
            f"cup+Y={d['cup_onto_hardware']['axial_plus_Y']['rigid_clear']} "
            f"(min_open={d['cup_onto_hardware']['axial_plus_Y']['min_opening_bound_mm']}mm) "
            f"cup+Z={d['cup_onto_hardware']['dorsal_plus_Z']['rigid_clear']} "
            f"nail_vs_hw+Y={d['nail_vs_hardware_preassembled']['axial_plus_Y']['rigid_clear']}"
        )


if __name__ == "__main__":
    main()
