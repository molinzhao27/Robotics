#!/usr/bin/env python3
"""Render reconciled seat-review92 comparison chart (palmar + 133 N reverse pull, assumed inputs only).

Zero hardcoded host paths.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def render_comparison(report_path: Path, out_png: Path) -> Path:
    rep = json.loads(report_path.read_text())
    opts = rep['seat_options_reconciled']['options']

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.0, 5.8), gridspec_kw={'width_ratios': [1.35, 1.0]})
    fig.suptitle(
        'Contour Fork Seat Review (seat-review92): Palmar vs 133 N Reverse Pull — ASSUMED DESIGN INPUTS ONLY (NO 10 N RATING)',
        fontsize=11.5, fontweight='bold', y=0.98,
    )

    labels = [o['id'].replace('opt', '').replace('_', ' ') for o in opts]
    y = np.arange(len(opts))
    u_pal = [o['utilization_pct_of_assumed_yield']['palmar_86p5N'] for o in opts]
    u_rev0 = [o['utilization_pct_of_assumed_yield']['reverse_132p8N_0N_clamp'] for o in opts]
    u_rev40 = [o['utilization_pct_of_assumed_yield']['reverse_172p8N_40N_clamp'] for o in opts]

    h = 0.25
    ax1.barh(y - h, u_pal, height=h, color='#1565C0', label='Palmar 10 N end + 40 N clamp (86.5 N)')
    ax1.barh(y, u_rev0, height=h, color='#EF6C00', label='Reverse dorsal pull 10 N end, 0 N clamp (132.8 N)')
    ax1.barh(y + h, u_rev40, height=h, color='#C62828', label='Reverse dorsal pull 10 N end + 40 N clamp (172.8 N)')
    ax1.axvline(80.0, color='#2E7D32', ls='--', lw=1.2, label='80% assumed yield screen')
    ax1.axvline(100.0, color='#B71C1C', ls=':', lw=1.2, label='100% assumed yield')
    ax1.set_yticks(y)
    ax1.set_yticklabels(labels, fontsize=8.0)
    ax1.invert_yaxis()
    ax1.set_xlim(0, 260)
    ax1.set_xlabel('Seat Bearing Utilization (% of ASSUMED unverified yield)')
    ax1.set_title('Middle Tip (Worst Lever Arm y=24.17 mm) — Including 133 N Reverse Pull')
    ax1.grid(axis='x', alpha=0.3)
    ax1.legend(loc='lower right', fontsize=7.4)

    # Right panel: 4-digit lever reconciliation (palmar pad, palmar end, reverse pull pre/post)
    digs = ('little', 'ring', 'index', 'middle')
    x = np.arange(len(digs))
    bd = rep['analytic_brackets_4digits']['digits']
    f_pp_pad = [bd[d]['palmar_press_sensitivity_pad']['F_screw_N'] for d in digs]
    f_pp_end = [bd[d]['palmar_press_sensitivity_end']['F_screw_N'] for d in digs]
    f_dp_pre = [bd[d]['dorsal_pull_sensitivity_end']['split_face_16p20_pre_contact']['F_screw_N'] for d in digs]
    f_dp_post = [bd[d]['dorsal_pull_sensitivity_end']['nose_end_17p30_post_contact']['F_screw_N'] for d in digs]

    w = 0.20
    ax2.bar(x - 1.5 * w, f_pp_pad, width=w, color='#42A5F5', label='Palmar pad (mid=39.4 N, NOT 41.5 N)')
    ax2.bar(x - 0.5 * w, f_pp_end, width=w, color='#1565C0', label='Palmar tip end (mid=46.5 N)')
    ax2.bar(x + 0.5 * w, f_dp_post, width=w, color='#FB8C00', label='Reverse pull post-nose (y=17.3)')
    ax2.bar(x + 1.5 * w, f_dp_pre, width=w, color='#C62828', label='Reverse pull pre-contact (mid=132.8 N!)')
    ax2.set_xticks(x)
    ax2.set_xticklabels(digs, fontsize=9.0)
    ax2.set_ylabel('External Screw Tension F_screw at 10 N Sensitivity Load (N)')
    ax2.set_ylim(0, 155)
    ax2.set_title('Reconciled 4-Digit Lever Reactions (Uncertified 10 N Sensitivity)')
    ax2.grid(axis='y', alpha=0.3)
    for i, (vp, ve, vr) in enumerate(zip(f_pp_pad, f_pp_end, f_dp_pre)):
        ax2.text(i - 1.5 * w, vp + 2.0, f'{vp:.1f}', ha='center', fontsize=7.0)
        ax2.text(i - 0.5 * w, ve + 2.0, f'{ve:.1f}', ha='center', fontsize=7.0)
        ax2.text(i + 1.5 * w, vr + 2.0, f'{vr:.1f}', ha='center', fontsize=7.2, fontweight='bold', color='#B71C1C')
    ax2.legend(loc='upper left', fontsize=7.4)

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=160)
    plt.close(fig)
    return out_png


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--report', required=True, type=Path)
    ap.add_argument('--out-png', required=True, type=Path)
    o = ap.parse_args()
    p = render_comparison(o.report, o.out_png)
    print('Wrote', p.name)


if __name__ == '__main__':
    main()
