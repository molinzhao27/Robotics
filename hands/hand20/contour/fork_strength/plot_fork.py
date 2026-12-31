"""Generate single legible 3-panel summary graphic for Opus revised fork & cap strength audit."""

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
    an = d["analytic_brackets"]
    fea = d["fea_metal_forks"]

    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), dpi=160)
    fig.suptitle(
        "HAND20 Contour Opus Fork Revision — Screw Reaction Reconciliation, Cap Seat Bearing & 7075 Fork 3D FEA",
        fontsize=11,
        fontweight="bold",
        y=0.98,
    )

    # Panel A: Screw tension at 10 N load (Opus 25.7 N vs real little/middle + sign reversal)
    ax = axes[0]
    rec = an["opus_25p7N_reconciliation"]
    m_d = an["digits"]["middle"]
    l_d = an["digits"]["little"]
    bars = [
        ("Opus ref\n(y=19.3)", rec["at_10N_opus_y19p3"]["F_screw_N"], "#7f7f7f"),
        ("Little +Z\nend(20.3)", l_d["palmar_press_10N_end"]["F_screw_N"], "#1f77b4"),
        ("Middle +Z\npad(22.5)", m_d["palmar_press_10N_pad"]["F_screw_N"], "#ff7f0e"),
        ("Middle +Z\nend(24.2)", m_d["palmar_press_10N_end"]["F_screw_N"], "#d62728"),
        ("Middle -Z\nnose(17.3)", m_d["dorsal_pull_10N_end"]["nose_end_17p30_post_contact"]["F_screw_N"], "#9467bd"),
        ("Middle -Z\nsplit(16.2)", m_d["dorsal_pull_10N_end"]["split_face_16p20_pre_contact"]["F_screw_N"], "#8c564b"),
    ]
    x = np.arange(len(bars))
    ax.bar(x, [b[1] for b in bars], color=[b[2] for b in bars], width=0.58)
    for i, (_, val, _) in enumerate(bars):
        ax.text(i, val + 2.5, f"{val:.1f} N", ha="center", va="bottom", fontsize=7.5, fontweight="bold")
    ax.axhline(25.7, color="#333333", ls="--", lw=1.0, label="Opus 25.7 N hand calc")
    ax.set_xticks(x)
    ax.set_xticklabels([b[0] for b in bars], fontsize=7.5)
    ax.set_ylabel("External M1.6 screw tension at 10 N tip (N)")
    ax.set_title("A. Fulcrum & Load-Sign Screw Reaction", fontsize=9.5)
    ax.set_ylim(0, max(b[1] for b in bars) * 1.18)
    ax.legend(fontsize=7.5, loc="upper left")
    ax.grid(axis="y", alpha=0.3)

    # Panel B: 2.009 mm^2 polymer cap seat bearing pressure (external vs +clamp preload)
    ax = axes[1]
    preloads = [0.0, 40.0, 80.0]
    p_keys = ["preload_0N", "preload_40N_assumed", "preload_80N_opus_40MPa_ref"]
    p_lbls = ["0 N preload\n(ext only)", "+40 N clamp\n(assumed)", "+80 N clamp\n(Opus 40MPa ref)"]
    xb = np.arange(len(p_keys))
    w = 0.35
    lit_s = [l_d["seat_and_thread_palmar_10N_end"][k]["seat_bearing_2p009mm2_MPa"] for k in p_keys]
    mid_s = [m_d["seat_and_thread_palmar_10N_end"][k]["seat_bearing_2p009mm2_MPa"] for k in p_keys]
    ax.bar(xb - w / 2, lit_s, width=w, label="Little 10 N end (30.0 N ext)", color="#1f77b4")
    ax.bar(xb + w / 2, mid_s, width=w, label="Middle 10 N end (46.5 N ext)", color="#d62728")
    ax.axhline(35.0, color="#ff7f0e", ls="--", lw=1.0, label="PETG comp. yield (~35 MPa)")
    ax.axhline(40.0, color="#2ca02c", ls=":", lw=1.1, label="PA12 SLS comp. yield (~40 MPa)")
    ax.set_xticks(xb)
    ax.set_xticklabels(p_lbls, fontsize=8)
    ax.set_ylabel("2.009 mm² seat bearing pressure (MPa)")
    ax.set_title("B. Cap Seat Bearing (Separate from Preload)", fontsize=9.5)
    ax.legend(fontsize=7, loc="upper left")
    ax.grid(axis="y", alpha=0.3)

    # Panel C: Bounded 3D C3D10 FEA on 7075-T651 metal forks (coarse vs fine, 10 N middle couple & 80 N clamp)
    ax = axes[2]
    r_lc = fea["little_coarse_h0.80_loc0.22"]["scaled_10N_middle_worst_MPa"]
    r_lf = fea["little_fine_h0.55_loc0.16"]["scaled_10N_middle_worst_MPa"]
    r_mc = fea["middle_coarse_h0.80_loc0.22"]["scaled_10N_middle_worst_MPa"]
    r_mf = fea["middle_fine_h0.55_loc0.16"]["scaled_10N_middle_worst_MPa"]
    cats = ["Tap wall\n(10N palm.)", "0.443mm web\n(10N palm.)", "Arm\n(10N palm.)", "10N lat.\nshear", "Tap wall\n(80N clamp)"]
    keys = ["palmar_10N_tap_wall", "palmar_10N_pilot_web", "palmar_10N_arm", "lateral_10N_phys_peak", "screw_80N_preload_tap_wall"]
    xc = np.arange(len(cats))
    w3 = 0.20
    ax.bar(xc - 1.5 * w3, [r_lc[k] for k in keys], width=w3, label="Little coarse", color="#aec7e8")
    ax.bar(xc - 0.5 * w3, [r_lf[k] for k in keys], width=w3, label="Little fine", color="#1f77b4")
    ax.bar(xc + 0.5 * w3, [r_mc[k] for k in keys], width=w3, label="Middle coarse", color="#ffbb78")
    ax.bar(xc + 1.5 * w3, [r_mf[k] for k in keys], width=w3, label="Middle fine", color="#ff7f0e")
    ax.axhline(372.0, color="#d62728", ls="--", lw=1.0, label="7075-T651 min yield (372 MPa)")
    ax.set_xticks(xc)
    ax.set_xticklabels(cats, fontsize=7.5)
    ax.set_ylabel("3D FEA von Mises peak (MPa, excl. fixture)")
    ax.set_title("C. Metal Fork 3D FEA (Mesh Convergence)", fontsize=9.5)
    ax.legend(fontsize=6.8, loc="upper right")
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
