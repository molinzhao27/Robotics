"""Generate compact summary figure for Contour MCP differential gear deflection audit."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def make_figure(transforms_path: Path, audit_path: Path, out_png: Path) -> None:
    fea = json.loads(transforms_path.read_text())
    aud = json.loads(audit_path.read_text())

    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), dpi=160)
    fig.suptitle(
        "HAND20 Contour MCP Differential Gear-Mesh Deflection Audit (middle_mcp_cap -> index_mcp pair, q = 45 deg)",
        fontsize=11,
        fontweight="bold",
        y=0.98,
    )

    # Panel A: Differential translations vs Mac first-flank thresholds
    ax = axes[0]
    cases = [
        ("gear_pos035Nm", "+0.35 Nm"),
        ("gear_neg035Nm", "-0.35 Nm"),
        ("tip_side_pos5N", "+5N side"),
        ("tip_side_neg5N", "-5N side"),
        ("tip_press_5N_with_gear", "5N tip+gear"),
        ("gear_pos090Nm_stall", "0.90 Nm stall"),
    ]
    runs_by_key = {f"h{rv['h_mm']:.2f}_{rv['fixture']}_{rv['material'].split()[0]}": rv for rv in fea["runs"]}
    run_st = runs_by_key["h0.13_bonded_legs_17-4PH"]["cases"]
    x = np.arange(len(cases))
    w = 0.25

    dy_st = [run_st[c]["relative_at_apex"]["pinion_dy_toward_apex_mm"] * 1e3 for c, _ in cases]
    dx_st = [run_st[c]["relative_at_apex"]["gear_equiv_dx_toward_apex_mm"] * 1e3 for c, _ in cases]
    dz_st = [abs(run_st[c]["relative_at_apex"]["hypoid_dz_mm"]) * 1e3 for c, _ in cases]

    ax.bar(x - w, dy_st, width=w, label="Pinion dy (+toward apex)", color="#1f77b4")
    ax.bar(x, dx_st, width=w, label="Gear equiv -dx (+toward apex)", color="#ff7f0e")
    ax.bar(x + w, dz_st, width=w, label="|Hypoid dz|", color="#2ca02c")
    ax.axhline(11.5, color="#2ca02c", ls="--", lw=1.0, label="Mac |dz| 1st-flank (11.5 um)")
    ax.axhline(31.9, color="#1f77b4", ls=":", lw=1.0, label="Mac dy 1st-flank (31.9 um)")
    ax.axhline(0.0, color="k", lw=0.6)
    ax.set_xticks(x)
    ax.set_xticklabels([lbl for _, lbl in cases], rotation=28, ha="right", fontsize=8)
    ax.set_ylabel("Relative displacement at cone apex (um)")
    ax.set_title("A. 17-4PH H900 (h=0.13, bonded) vs Mac thresholds", fontsize=9.5)
    ax.legend(fontsize=7, loc="upper left", framealpha=0.9)
    ax.grid(axis="y", alpha=0.3)

    # Panel B: Remaining normal heel backlash across materials & BCs
    ax = axes[1]
    nom_bl = aud["controls_q45"]["nominal_unloaded"]["normal_heel_backlash_mm"] * 1e3
    run_keys = [
        ("h0.13_bonded_legs_17-4PH", "17-4PH bonded (h=0.13)", "#1f77b4"),
        ("h0.18_screws_only_17-4PH", "17-4PH screws_only", "#9467bd"),
        ("h0.18_bonded_legs_7075-T651", "7075-T651 bonded", "#d62728"),
    ]
    for i, (rk, rlbl, col) in enumerate(run_keys):
        vals = [aud["fea_eval"][rk]["cases_q45"][c]["normal_heel_backlash_mm"] * 1e3 for c, _ in cases]
        ax.bar(x + (i - 1) * w, vals, width=w, label=rlbl, color=col)
    ax.axhline(nom_bl, color="k", ls="--", lw=1.0, label=f"Nominal ({nom_bl:.1f} um)")
    ax.set_xticks(x)
    ax.set_xticklabels([lbl for _, lbl in cases], rotation=28, ha="right", fontsize=8)
    ax.set_ylabel("Remaining normal heel backlash (um)")
    ax.set_title("B. CAD Pair Remaining Backlash (q = 45 deg)", fontsize=9.5)
    ax.set_ylim(0, max(36.0, nom_bl * 1.25))
    ax.legend(fontsize=7, loc="lower left", framealpha=0.9)
    ax.grid(axis="y", alpha=0.3)

    # Panel C: Compliance multiplier to first-flank contact & bilateral jam
    ax = axes[2]
    m_st = aud["compliance_multipliers_q45"]["h0.13_bonded_legs_17-4PH"]
    m_sc = aud["compliance_multipliers_q45"]["h0.18_screws_only_17-4PH"]
    m_al = aud["compliance_multipliers_q45"]["h0.18_bonded_legs_7075-T651"]

    def _cap(v):
        return 100.0 if v is None else float(v)

    ff_st = [_cap(m_st[c]["first_flank_multiplier"]) for c, _ in cases]
    ff_sc = [_cap(m_sc[c]["first_flank_multiplier"]) for c, _ in cases]
    ff_al = [_cap(m_al[c]["first_flank_multiplier"]) for c, _ in cases]

    ax.bar(x - w, ff_st, width=w, label="17-4PH bonded (1st-flank x)", color="#1f77b4")
    ax.bar(x, ff_sc, width=w, label="17-4PH screws_only (1st-flank x)", color="#9467bd")
    ax.bar(x + w, ff_al, width=w, label="7075-T651 bonded (1st-flank x)", color="#d62728")
    ax.axhline(1.0, color="k", ls="--", lw=1.0, label="1x (nominal load)")
    ax.set_yscale("log")
    ax.set_ylim(0.5, 150)
    ax.set_xticks(x)
    ax.set_xticklabels([lbl for _, lbl in cases], rotation=28, ha="right", fontsize=8)
    ax.set_ylabel("Deflection multiplier to 1st-flank contact (log)")
    ax.set_title("C. Margin Multiplier (cap FEA only; cap at 100x)", fontsize=9.5)
    ax.legend(fontsize=7, loc="upper right", framealpha=0.9)
    ax.grid(axis="y", which="both", alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--transforms", type=Path, required=True)
    ap.add_argument("--audit", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    make_figure(args.transforms, args.audit, args.out)
    print(f"Wrote {args.out}")


if __name__ == "__main__":
    main()
