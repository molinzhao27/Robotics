"""Generate compact 3-panel summary figure for Contour 399 DIP pretension window audit."""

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
        "HAND20 Contour 399 — Real Winding Feasible Pretension Window, T1 Coupon Travel & Bedding Cliff",
        fontsize=11,
        fontweight="bold",
        y=0.98,
    )

    # Panel A: Minimum required ss045 pretension vs task torque & residual bedding
    ax = axes[0]
    w = d["feasible_windows_ss045"]
    tkeys = ["free_motion_0Nm", "pinch_3N_0.068Nm", "reduced_0.12Nm", "rated_0.21Nm"]
    tlbls = ["Free\n0 N·m", "3N pinch\n0.068 N·m", "Reduced\n0.12 N·m", "Rated\n0.21 N·m"]
    x = np.arange(len(tkeys))
    bw = 0.25
    ax.bar(x - bw, [w[k]["T_min_0pct_bed_N"] for k in tkeys], width=bw, label="0% residual bed", color="#2ca02c")
    ax.bar(x, [w[k]["T_min_0p05pct_bed_N"] for k in tkeys], width=bw, label="0.05% bed (-4.6 N)", color="#ff7f0e")
    ax.bar(x + bw, [w[k]["T_min_0p10pct_bed_N"] for k in tkeys], width=bw, label="0.10% bed (-9.2 N)", color="#d62728")
    ax.axhline(12.0, color="#1f77b4", ls="--", lw=1.2, label="12 N reduced candidate")
    ax.axhline(25.0, color="#333333", ls=":", lw=1.2, label="25 N baseline convention")
    ax.set_xticks(x)
    ax.set_xticklabels(tlbls, fontsize=8)
    ax.set_ylabel("Minimum anti-slack preload T_min (N)")
    ax.set_title("A. ss045 Feasible T_min (+2 N guard)", fontsize=9.5)
    ax.legend(fontsize=7, loc="upper left", framealpha=0.9)
    ax.grid(axis="y", alpha=0.3)

    # Panel B: Single physical T1 coupon slider travel budget (12 N .. 25 N on 3.20 mm)
    ax = axes[1]
    t1 = d["single_T1_coupon_span"]["ss045"]
    digs = ["index", "middle", "ring", "little"]
    xd = np.arange(len(digs))
    s_lo = [t1[k]["single_coupon_worst_short_at_12N_mm"] for k in digs]
    s_hi = [t1[k]["single_coupon_worst_long_at_25N_plus_bed_mm"] for k in digs]
    s_bad = [t1[k]["neg_ctrl_unprestretched_0p5pct_plus_loose_mm"] for k in digs]
    ax.bar(xd - 0.15, [h - l for l, h in zip(s_lo, s_hi)], bottom=s_lo, width=0.30, label="Single coupon [12N short .. 25N+0.1% long]", color="#1f77b4")
    ax.bar(xd + 0.20, s_bad, width=0.25, label="Neg ctrl: un-prestretched 0.5%+loose", color="#d62728", alpha=0.7)
    ax.axhline(3.20, color="k", ls="--", lw=1.2, label="3.20 mm adjuster hard stop")
    ax.axhline(0.05, color="#666666", ls=":", lw=1.0, label="0.05 mm min bottom margin")
    ax.set_xticks(xd)
    ax.set_xticklabels(digs, fontsize=8.5)
    ax.set_ylabel("Slider position on +X adjuster (mm)")
    ax.set_title("B. Single T1 Coupon Span (ss045, ±0.25 mm)", fontsize=9.5)
    ax.set_ylim(0, 6.2)
    ax.legend(fontsize=7, loc="upper right", framealpha=0.9)
    ax.grid(axis="y", alpha=0.3)

    # Panel C: Post-setup residual bedding tension retention (ss045 vs w035)
    ax = axes[2]
    eps = np.linspace(0.0, 0.15, 61)
    ax.plot(eps, np.maximum(0.0, 25.0 - 91.9 * eps), "-", lw=1.8, label="ss045 @ 25 N (EA=9.19 kN)", color="#1f77b4")
    ax.plot(eps, np.maximum(0.0, 16.5 - 91.9 * eps), "--", lw=1.6, label="ss045 @ 16.5 N", color="#2ca02c")
    ax.plot(eps, np.maximum(0.0, 12.0 - 91.9 * eps), "-.", lw=1.8, label="ss045 @ 12 N", color="#ff7f0e")
    ax.plot(eps, np.maximum(0.0, 12.0 - 162.1 * eps), ":", lw=1.8, label="w035 @ 12 N (EA=16.2 kN, collapses!)", color="#d62728")
    ax.axhline(4.72, color="#666666", ls="--", lw=1.0, label="3 N pinch slack floor (4.72 N)")
    ax.set_xlabel("Un-retensioned post-setup residual bedding/creep (%)")
    ax.set_ylabel("Retained static tension T_eff (N)")
    ax.set_title("C. Bedding/Creep Tension Loss Cliff", fontsize=9.5)
    ax.set_ylim(0, 27)
    ax.legend(fontsize=7, loc="upper right", framealpha=0.9)
    ax.grid(True, alpha=0.3)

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
