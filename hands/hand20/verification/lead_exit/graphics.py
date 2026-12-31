#!/usr/bin/env python3
"""Generate technical engineering graphics for HAND20 Slim lead-exit & A4 cheek assembly/service study.

Reads lead_exit_report.json and produces two concise diagnostic figures in out/:
  1. lead_exit_20drives_and_service_lock.png: All 20 drives pad-edge vs pad-center clearance to PETG
     (highlighting the exact 7 drives at 3.10/3.60 mm + little_dip at 5.00/5.50 mm) AND reverse wired
     cheek-removal finite-slack lock (Delta-L needed vs available route slack).
  2. lead_exit_a4_geometry_schematic.png: Scaled XY/XZ engineering cross-section of A4 cheek insertion
     showing the R=8.40 mm barrel cutout, R=7.95 mm tap, 3.10/3.60 mm contact-to-PETG gap, dressed
     (-X/+Y) vs un-dressed (snag) 4x0.63 mm pigtail corridors, and unknown placeholder P1/P2 envelopes.

Zero hardcoded host paths.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np


def make_graphics(report_path: Path, out_dir: Path) -> list[Path]:
    rep = json.loads(report_path.read_text())
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []

    # -------------------------------------------------------------------------
    # Figure 1: 20-Drive Contact-to-PETG Clearances + Reverse Wired Slack Lock
    # -------------------------------------------------------------------------
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6), gridspec_kw={'width_ratios': [1.25, 1.0]})
    fig.suptitle('HAND20 Slim (412-Part): Exact 7 Drives Near PETG & Wired Cheek-Removal Slack Lock',
                 fontsize=12.5, fontweight='bold', y=0.98)

    # Left panel: 20 drives sorted
    drives_data = rep['all_20_drives_petg_clearances']
    labels = [f"{r['drive']} ({r['nearest_petg'].replace('_cheek','_chk')})" for r in drives_data]
    y_pos = np.arange(len(labels))
    edges = [r['pad_edge_clearance_mm'] for r in drives_data]
    centers = [r['pad_center_clearance_mm'] for r in drives_data]
    colors = ['#C62828' if r['in_seven_3p60_set'] else ('#EF6C00' if r['pad_center_clearance_mm'] < 6.0 else '#455A64')
              for r in drives_data]

    ax1.barh(y_pos, centers, height=0.72, color=colors, alpha=0.35, label='Pad center to PETG (wiring_schedule ref)')
    ax1.barh(y_pos, edges, height=0.45, color=colors, alpha=0.92, label='Pad edge to PETG (actual copper FCL)')
    ax1.axvline(3.60, color='#C62828', ls='--', lw=1.1, label='3.60 mm center / 3.10 mm edge (7 drives)')
    ax1.set_yticks(y_pos)
    ax1.set_yticklabels(labels, fontsize=7.8)
    ax1.invert_yaxis()
    ax1.set_xlim(0, 14.5)
    ax1.set_xlabel('Minimum 3D Distance to Nearest PETG Part (mm)')
    ax1.set_title('All 20 J1506 Drives (clipped at 14.5 mm; thumb cmc/mcp > 24 mm)')
    ax1.grid(axis='x', alpha=0.3)
    for i, (e, c) in enumerate(zip(edges, centers)):
        if c < 13.5:
            ax1.text(c + 0.15, i, f'{e:.2f}/{c:.2f}', va='center', fontsize=7.0)
        else:
            ax1.text(13.8, i, f'{e:.1f}+', va='center', ha='right', fontsize=7.0, color='#263238')
    ax1.legend(loc='lower right', fontsize=7.6)

    # Right panel: Reverse wired cheek removal Delta-L needed vs available route slack
    ch_names = list(rep['eight_cheeks_a4_and_service'].keys())
    x_pos = np.arange(len(ch_names))
    dL_need = [rep['eight_cheeks_a4_and_service'][k]['reverse_wired_cheek_removal']['delta_L_needed_for_cheek_withdrawal_mm'] for k in ch_names]
    slack = [rep['eight_cheeks_a4_and_service'][k]['reverse_wired_cheek_removal']['available_route_slack_mm'] for k in ch_names]
    dL_drv = [rep['eight_cheeks_a4_and_service'][k]['reverse_wired_cheek_removal']['delta_L_for_2mm_driver_nudge_mm'] for k in ch_names]

    w = 0.28
    ax2.bar(x_pos - w, dL_need, width=w, color='#C62828', label='ΔL needed: -X cheek withdrawal (8.55 mm lift)')
    ax2.bar(x_pos, slack, width=w, color='#2E7D32', label='Available route slack (slim/wiring)')
    ax2.bar(x_pos + w, dL_drv, width=w, color='#1565C0', label='ΔL for 2 mm driver nudge (S1 screw access)')
    ax2.set_xticks(x_pos)
    ax2.set_xticklabels([k.replace('_cheek', '') for k in ch_names], rotation=35, ha='right', fontsize=8.0)
    ax2.set_ylabel('Extra Wire Path Length ΔL (mm)')
    ax2.set_ylim(0, 6.3)
    ax2.set_title('Wired Cheek Removal: Finite-Length Slack Lock (8/8 Cheeks)')
    ax2.grid(axis='y', alpha=0.3)
    ax2.legend(loc='upper left', fontsize=7.6, framealpha=0.92)
    for i, (need, sl) in enumerate(zip(dL_need, slack)):
        tag = 'LOCK' if need > sl else 'OK'
        ax2.text(i - w, need + 0.12, f'{need:.2f}', ha='center', fontsize=6.8, color='#B71C1C')
        ax2.text(i, sl + 0.12, f'{sl:.2f}', ha='center', fontsize=6.8, color='#1B5E20')

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    p1 = out_dir / 'lead_exit_20drives_and_service_lock.png'
    fig.savefig(p1, dpi=160)
    plt.close(fig)
    paths.append(p1)

    # -------------------------------------------------------------------------
    # Figure 2: Scaled XY Cross-Section of A4 Cheek Insertion vs Lead Exit
    # -------------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(11.8, 5.4))
    fig.suptitle('A4 Cheek Insertion (+X) vs Pre-Attached Leads — Scaled Local XY Section (Z = 0, mm)',
                 fontsize=12.0, fontweight='bold', y=0.97)

    # Motor stator at Y=0 (shifted so tgt motor center is at Y=0 for clean universal view!)
    # Stator X in [-9.55, +9.45], Y in [-8.0, +8.0]
    ax.add_patch(patches.Rectangle((-9.55, -8.0), 19.0, 16.0, fc='#CFD8DC', ec='#37474F', lw=1.3, label='J1506 stator (Ø16.0, X=-9.55..+9.45)'))
    # Copper contacts at X=-9.55..-9.45, Y=-5.3..+5.3
    ax.add_patch(patches.Rectangle((-9.55, -5.3), 0.35, 10.6, fc='#D5A755', ec='#8D6E63', lw=0.9, label='Rear contact pads (X=-9.55; 3.10mm edge / 3.60mm ctr to cheek)'))
    # Assumed tap_* (FOIL=0.50 + CAP=0.75 = 1.25 mm, PASS_R=7.95)
    ax.add_patch(patches.Rectangle((-10.80, -7.95), 1.25, 15.90, fc='#FFE082', ec='#F57F17', lw=1.2, alpha=0.85,
                                   label='Assumed tap_* foil+clamp (1.25 mm, R=7.95 mm)'))
    # Placeholder P1 (axial 3.15 mm within R=7.95)
    ax.add_patch(patches.Rectangle((-12.70, -7.95), 1.90, 15.90, fc='none', ec='#F57F17', lw=1.2, ls='--',
                                   label='PLACEHOLDER P1: unknown axial exit to 3.15 mm (R≤7.95 clears A4)'))
    # Placeholder P2 (radial boot R=8.80 > GAP=8.40)
    ax.add_patch(patches.Rectangle((-11.25, -8.80), 1.70, 0.85, fc='#EF9A9A', ec='#B71C1C', lw=1.1, hatch='///',
                                   label='PLACEHOLDER P2: radial boot R=8.80 > GAP=8.40 (HARD A4 SNAG)'))

    # PETG cheek installed (X in [-9.50, -1.75], Y in [-24.0, -8.40])
    ax.add_patch(patches.Rectangle((-9.50, -24.0), 7.75, 15.60, fc='#81D4FA', ec='#0277BD', lw=1.5, alpha=0.85,
                                   label='PETG cheek installed (X=-9.50..-1.75, cutout Y=-8.40)'))
    # Ghost incoming PETG cheek at dx=10 mm (-X approach)
    ax.add_patch(patches.Rectangle((-19.50, -24.0), 7.75, 15.60, fc='#81D4FA', ec='#0277BD', lw=1.1, ls=':', alpha=0.28,
                                   label='Incoming A4 cheek stroke (+X from -X)'))
    ax.annotate('', xy=(-10.2, -16.0), xytext=(-14.5, -16.0), arrowprops=dict(arrowstyle='->', lw=2.2, color='#01579B'))
    ax.text(-12.3, -15.0, 'A4 (+X)', ha='center', fontsize=8.8, fontweight='bold', color='#01579B')

    # Un-dressed as-routed loom (X=-10.365, Y=-24..+2) -> COLLIDES with incoming cheek!
    ax.plot([-10.365, -10.365], [-24.0, -1.5], color='#C62828', lw=3.2, label='UNDRESSED as-routed loom (X=-10.365) -> A4 COLLISION')
    ax.scatter([-10.365], [-16.0], s=90, color='#C62828', marker='X', zorder=6)

    # Dressed free pigtail (axial -X inside R=8.40 cutout, R_bend=6.5 mm) -> CLEAR!
    th = np.linspace(0, math.pi / 2.0, 20)
    px = -10.365 - 6.5 + 6.5 * np.cos(th)
    py = -2.5 + 6.5 * np.sin(th)
    ax.plot(np.r_[px, -22.5], np.r_[py, 4.0], color='#2E7D32', lw=2.8, label='DRESSED free pigtail (-X axial, R=6.5mm) -> CLEAR (0.0mm³)')

    # Dressed free pigtail (distal +Y open side, R_bend=6.5 mm) -> CLEAR!
    th2 = np.linspace(0, math.pi / 3.0, 20)
    px2 = -10.365 - 6.5 * (1 - np.cos(th2))
    py2 = -1.5 + 6.5 * np.sin(th2)
    ax.plot(np.r_[px2, px2[-1] - 6.0], np.r_[py2, py2[-1] + 5.0], color='#00897B', lw=2.5, ls='-.',
            label='DRESSED free pigtail (+Y distal open side, R=6.5mm) -> CLEAR')

    # Annotate 3.10 mm edge gap & 0.45 mm radial gap
    ax.annotate('', xy=(-9.50, -8.40), xytext=(-9.50, -5.30), arrowprops=dict(arrowstyle='<->', color='#5D4037', lw=1.3))
    ax.text(-8.9, -6.85, '3.10 mm edge\n(3.60 mm ctr)', fontsize=8.0, color='#4E342E', va='center')

    ax.set_xlim(-24.0, 11.5)
    ax.set_ylim(-25.0, 12.0)
    ax.set_aspect('equal')
    ax.set_xlabel('Drive-Local X (mm)  [ -X rear  ←  |  →  +X output ]')
    ax.set_ylabel('Local Y rel. to motor ctr (mm)\n[ -Y cheek  |  +Y distal open ]')
    ax.grid(alpha=0.28)
    ax.legend(loc='upper left', bbox_to_anchor=(1.02, 1.0), fontsize=7.6, framealpha=0.95)
    plt.tight_layout(rect=[0, 0, 0.99, 0.94])

    p2 = out_dir / 'lead_exit_a4_geometry_schematic.png'
    fig.savefig(p2, dpi=160)
    plt.close(fig)
    paths.append(p2)
    return paths


def main():
    ap = argparse.ArgumentParser(description='Render HAND20 Slim lead-exit technical graphics')
    ap.add_argument('--report', required=True, type=Path)
    ap.add_argument('--out-dir', required=True, type=Path)
    o = ap.parse_args()
    for p in make_graphics(o.report, o.out_dir):
        print('Wrote', p.name)


if __name__ == '__main__':
    main()
