"""Generate compact 3-panel summary figure for Contour 399 DIP motor bearing load audit."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def make_figure(report_path: Path, out_png: Path) -> None:
    d = json.loads(report_path.read_text())
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), dpi=160)
    fig.suptitle(
        "HAND20 Contour 399 — 3D Free-Body DIP Motor Bearing Load, Preload/Friction Sensitivity & Relief",
        fontsize=11,
        fontweight="bold",
        y=0.98,
    )

    # Panel A: Permanent static vs task radial load & overturning moment (selected scenarios)
    ax = axes[0]
    pick = [
        ("permanent_static_25N", "index", "Static 25N\n(all 4 DIP)"),
        ("pinch_3N_tip_pair_bare_mu015", "index", "3N pinch\n(25N pre)"),
        ("pinch_3N_tip_pair_bare_12N_pre_mu015", "index", "3N pinch\n(12N pre)"),
        ("rated_0.21Nm_flex_pos_sign", "middle", "0.21Nm flex\n(far P)"),
        ("rated_0.21Nm_ext_neg_sign", "middle", "0.21Nm ext\n(near D)"),
        ("stall_0.90Nm_unlimited_flex", "middle", "0.90Nm stall\n(unlimited)"),
    ]
    rows = []
    for sc, dig, lbl in pick:
        r = next(x for x in d["task_matrix"] if x["scenario"] == sc and x["digit"] == dig)
        rows.append((lbl, r["drum"]["F_rad_N"], r["drum"]["M_tilt_face_Nmm"]))

    x = np.arange(len(rows))
    w = 0.36
    fr = [r[1] for r in rows]
    mt = [r[2] for r in rows]
    ax.bar(x - w / 2, fr, width=w, label="Radial load F_rad (N)", color="#1f77b4")
    ax.bar(x + w / 2, mt, width=w, label="Face tilt moment M_tilt (N·mm)", color="#ff7f0e")
    ax.axhline(50.0, color="#d62728", ls="--", lw=1.0, label="Reviewer 50 N concern")
    ax.set_xticks(x)
    ax.set_xticklabels([r[0] for r in rows], fontsize=7.5)
    ax.set_ylabel("Force (N) / Moment (N·mm)")
    ax.set_title("A. DIP Motor Output Loads (Cantilevered)", fontsize=9.5)
    ax.legend(fontsize=7, loc="upper left", framealpha=0.9)
    ax.grid(axis="y", alpha=0.3)

    # Panel B: Preload sensitivity (permanent F_rad vs slack threshold)
    ax = axes[1]
    sw = d["preload_sweep_index"]
    tp = [r["T_pre_N"] for r in sw]
    ax.plot(tp, [r["static_Frad_N"] for r in sw], "o-", label="Static permanent F_rad (N)", color="#1f77b4")
    ax.plot(tp, [r["pinch_3N_Frad_N"] for r in sw], "s--", label="3 N pinch F_rad (mu=0.15)", color="#2ca02c")
    ax.plot(tp, [r["rated_021Nm_Frad_N"] for r in sw], "^:", label="0.21 N·m rated F_rad (mu=0.15)", color="#d62728")
    ax.axvspan(10.0, 12.0, color="#2ca02c", alpha=0.12, label="10-12 N relief band (3N pinch taut)")
    ax.axvline(25.0, color="#666666", ls=":", lw=1.0, label="Nominal 25 N preload")
    ax.set_xlabel("Static preload per strand T_pre (N)")
    ax.set_ylabel("DIP motor radial load F_rad (N)")
    ax.set_title("B. Preload Sweep & Slack Onset (index tip_pair)", fontsize=9.5)
    ax.legend(fontsize=7, loc="upper left", framealpha=0.9)
    ax.grid(True, alpha=0.3)

    # Panel C: Load-relief comparison on permanent 24/7 J1506 radial load
    ax = axes[2]
    rel = d["load_relief_and_packaging"]
    bars = [
        ("Current\n25 N cantil.", 50.0, "#d62728"),
        ("Path 1:\n12 N cantil.", rel["relief_path_1_lower_preload"]["permanent_Frad_N_at_10_to_12N"][1], "#ff7f0e"),
        ("Path 1:\n10 N cantil.", rel["relief_path_1_lower_preload"]["permanent_Frad_N_at_10_to_12N"][0], "#f2c94c"),
        ("Path 2:\n25N+outboard", rel["relief_path_2_outboard_bearing"]["motor_Frad_at_25N_preload_N"][1], "#1f77b4"),
        ("Path 1+2:\n12N+outboard", rel["relief_path_2_outboard_bearing"]["motor_Frad_combined_12N_preload_N"][1], "#2ca02c"),
    ]
    xb = np.arange(len(bars))
    ax.bar(xb, [b[1] for b in bars], color=[b[2] for b in bars], width=0.55)
    for i, (_, val, _) in enumerate(bars):
        ax.text(i, val + 1.2, f"{val:.1f} N", ha="center", va="bottom", fontsize=8, fontweight="bold")
    ax.set_xticks(xb)
    ax.set_xticklabels([b[0] for b in bars], fontsize=7.5)
    ax.set_ylim(0, 58)
    ax.set_ylabel("Permanent 24/7 J1506 radial load (N)")
    ax.set_title("C. Bounded Load-Relief Paths (Upper Bound)", fontsize=9.5)
    ax.grid(axis="y", alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.93])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--report", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    make_figure(args.report, args.out)
    print(f"Wrote {args.out}")


if __name__ == "__main__":
    main()
