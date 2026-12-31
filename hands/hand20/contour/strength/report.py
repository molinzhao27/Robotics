"""Assemble Contour feasibility results.json (under strength/) and report figures (under out/).

python -m contour.strength.report --runs RUNS --here hand20/contour/strength --out out
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent


def build(runs: Path, src_root: Path | None = None) -> dict:
    read = lambda n: json.loads((runs / n).read_text())
    mcp_runs = [read(f.name) for f in sorted(runs.glob('mcp_cap_*.json'))]
    br_runs = [read(f.name) for f in sorted(runs.glob('bridge_*.json'))]
    ccx = read('crosscheck_ccx_mcp_cap.json')
    hand = read('hand_calcs.json')

    hashes = {}
    if src_root is not None:
        for rel in ('contour/metal/metal.py', 'contour/gears/loads.py',
                    'contour/layout/config/profile.json', 'contour/layout/config/layout.json'):
            p = src_root / rel
            if p.exists():
                hashes[rel] = hashlib.sha256(p.read_bytes()).hexdigest()

    return {
        'schema': 'hand20.contour.strength.v1',
        'date': '2026-12-30',
        'release': False,
        'status': 'Short independent 3D FEA feasibility screen of Contour machined drive supports. Not a hardware or strength certification.',
        'source_snapshot': 'layout50/hand20 (a6df58474e82bfc7728e8b720796c2861b5be3ef)',
        'inputs_sha256': hashes,
        'units': {'length': 'mm', 'force': 'N', 'stress': 'MPa', 'moment': 'N mm'},
        'hand_calcs': hand,
        'mcp_cap_runs': mcp_runs,
        'bridge_dorsal_runs': br_runs,
        'crosscheck_solver_ccx': ccx,
        'governing_conclusions': [
            'Machined 17-4PH H900 drive supports (middle_mcp_cap and middle_bridge_dorsal with v4.2 spread fan relief) are NOT the governing failure mode of Contour (candidate yield/peak >= 4.8 even at 0.90 Nm motor stall).',
            'Keeping middle_mcp_cap in 17-4PH H900 is essential for bevel-gear mesh stiffness: 0.019-0.028 mm elastic deflection at 0.35-0.52 Nm vs 0.050-0.074 mm in 7075-T651 (against 0.030 mm nominal backlash).',
            'v4.2 spread_fan_cut on middle_bridge_dorsal stays <= 54 MPa under 5 N sideways rod-pin load (170 MPa peak at rod-pin tab root, yield/peak = 6.5).',
            'True governing Contour limits remain: MR106 bearing static capacity & lipless Loctite 609/680 axial retention, ss045 0.45 mm tendon at uncapped stall (82.6% MBL), custom m0.5 z20 hardened gear teeth & M2 face-coupling preload, and 7075 carrier_body M1.6 tapped threads.',
        ],
    }


def figures(out_data: dict, runs: Path, out_dir: Path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap, Normalize
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    INK, SOFT, HOT = '#191919', '#666666', '#f47230'
    BLUES = ['#eef5fe', '#cce3fd', '#9dc8f7', '#6aabf1', '#338ced', '#2370cd', '#1757ac', '#0e3d7e', '#08264f']
    SERIES = ('#257de0', '#f47230', '#00b894')
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9.5, 'text.color': INK,
                         'axes.labelcolor': SOFT, 'xtick.color': SOFT, 'ytick.color': SOFT,
                         'axes.edgecolor': '#cfcfcf', 'axes.spines.top': False, 'axes.spines.right': False})
    out_dir.mkdir(parents=True, exist_ok=True)

    # Figure 1: 3D von Mises stress & displacement of actual middle_mcp_cap (h=0.18 viz).
    viz_path = runs / 'mcp_cap_h900_bonded_legs_180_viz.npz'
    if viz_path.exists():
        z = np.load(viz_path)
        xyz, tri = z['xyz'], z['tri']
        vm_p, u_p = z['vm_press'], z['u_press']
        vm_s = z['vm_side']
        mag_p = np.linalg.norm(u_p, axis=1) * 1000.0
        cmap = LinearSegmentedColormap.from_list('stress', BLUES)
        fig = plt.figure(figsize=(13.2, 5.8), dpi=150)
        fig.text(.025, .94, 'Contour middle_mcp_cap (17-4PH H900): 5 N press + 0.52 N·m gear (140 MPa) & 5 N side (46 MPa)', fontsize=12.8, weight='bold')
        fig.text(.025, .90, 'Actual layout50/hand20 BRep solid (523k DOFs, h = 0.18 mm, bonded carrier legs). Sizing feasibility screen only — not certified.', color=SOFT)
        panels = ((.01, vm_p, 0, '5 N press + 0.52 N·m gear (MPa)', Normalize(0, 150)),
                  (.34, vm_s, 0, '5 N fingertip side load (MPa)', Normalize(0, 50)),
                  (.67, mag_p, 40, '5 N press + gear disp. (µm, 40x)', Normalize(0, 30)))
        for x0, val, scale, label, norm in panels:
            ax = fig.add_axes([x0, .18, .32, .70], projection='3d', computed_zorder=False)
            pts = xyz + (scale * u_p if scale else 0.0)
            tris = pts[tri]
            nn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
            nn /= np.maximum(np.linalg.norm(nn, axis=1)[:, None], 1e-12)
            el, az = 28, -55
            e, g = np.radians((el, az))
            eye = np.array([np.cos(e)*np.cos(g), np.cos(e)*np.sin(g), np.sin(e)])
            front = nn @ eye > 0
            col = cmap(norm(val[tri[front]].mean(1)))
            col[:, :3] *= (.80 + .20*np.clip((nn @ eye)[front], 0, 1))[:, None]
            ax.add_collection3d(Poly3DCollection(tris[front], facecolors=col, edgecolors=col, linewidths=.1))
            lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
            ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(lo[2], hi[2]))
            ax.set_box_aspect(hi - lo, zoom=1.0)
            ax.view_init(el, az)
            ax.set_axis_off()
            fig.text(x0 + .04, .145, label, color=INK)
            bar = fig.add_axes([x0 + .04, .115, .24, .018])
            fig.colorbar(plt.cm.ScalarMappable(norm, cmap), cax=bar, orientation='horizontal').outline.set_visible(False)
        fig.text(.025, .025, '17-4PH H900 candidate yield 1103 MPa (not lot-tested). Gear tooth contact, MR106 brinelling, Loctite bond, and ss045 tendon govern before cap yield.', color=SOFT, fontsize=8)
        fig.savefig(out_dir / 'mcp_cap_stress.png', facecolor='white')
        plt.close(fig)

    # Figure 2: Mesh convergence (left) and fixture/material/load bar comparison (right).
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(12.0, 4.7), dpi=160, gridspec_kw={'width_ratios': [1, 1.2], 'wspace': .55})
    fig.subplots_adjust(left=.07, right=.96, top=.78, bottom=.19)
    fig.text(.03, .93, 'Contour H900 drive supports converge cleanly and stay well below yield; stiffness & bearings govern', fontsize=12.2, weight='bold')
    fig.text(.03, .875, 'Left: mesh refinement on middle_mcp_cap & middle_bridge_dorsal. Right: load, fixture & material sensitivity (MPa)', color=SOFT)

    mcp_lad = sorted([r for r in out_data['mcp_cap_runs'] if r['material'] == '17-4PH H900' and r['fixture'] == 'bonded_legs'], key=lambda q: -q['h_mm'])
    br_lad = sorted([r for r in out_data['bridge_dorsal_runs'] if r['fixture'] == 'screws_plus_key'], key=lambda q: -q['h_mm'])
    if mcp_lad:
        ax.plot([1/r['h_mm'] for r in mcp_lad], [r['cases']['tip_press_5N_with_gear']['peak_physical_vm_MPa'] for r in mcp_lad],
                '-o', color=SERIES[0], lw=2, ms=6.5, mec='white', mew=1.5, label='mcp_cap 5 N press + 0.52 Nm')
        ax.plot([1/r['h_mm'] for r in mcp_lad], [r['cases']['tip_side_5N']['peak_physical_vm_MPa'] for r in mcp_lad],
                '-s', color=SERIES[2], lw=2, ms=6.5, mec='white', mew=1.5, label='mcp_cap 5 N side (1.2 mm cheek)')
    if br_lad:
        ax.plot([1/r['h_mm'] for r in br_lad], [r['cases']['spread_side_5N_rod_pin']['peak_physical_vm_MPa'] for r in br_lad],
                '-^', color=SERIES[1], lw=2, ms=6.5, mec='white', mew=1.5, label='bridge_dorsal 5 N side rod pin')
    ax.set(xlabel='Elements per mm (1/h)', ylabel='Peak physical von Mises (MPa)', ylim=(0, 220))
    ax.grid(axis='y', color='#eeeeee')
    ax.legend(frameon=False, fontsize=8.2, loc='upper right')

    by_key = {(r['material'], r['fixture'], r['h_mm']): r for r in out_data['mcp_cap_runs']}
    br_key = {(r['fixture'], r['h_mm']): r for r in out_data['bridge_dorsal_runs']}
    bars = [
        ('mcp_cap 0.35 Nm (screws only)', by_key[('17-4PH H900', 'screws_only', 0.18)]['cases']['gear_035Nm']['peak_physical_vm_MPa']),
        ('mcp_cap 0.35 Nm (bonded legs)', by_key[('17-4PH H900', 'bonded_legs', 0.13)]['cases']['gear_035Nm']['peak_physical_vm_MPa']),
        ('mcp_cap 0.35 Nm (rigid rear)', by_key[('17-4PH H900', 'rigid_rear', 0.18)]['cases']['gear_035Nm']['peak_physical_vm_MPa']),
        ('mcp_cap 5 N press + gear (H900)', by_key[('17-4PH H900', 'bonded_legs', 0.13)]['cases']['tip_press_5N_with_gear']['peak_physical_vm_MPa']),
        ('mcp_cap 0.90 Nm stall (H900)', by_key[('17-4PH H900', 'bonded_legs', 0.13)]['cases']['gear_090Nm_stall']['peak_physical_vm_MPa']),
        ('mcp_cap 0.90 Nm stall (7075 alt)', by_key[('7075-T651', 'bonded_legs', 0.18)]['cases']['gear_090Nm_stall']['peak_physical_vm_MPa']),
        ('bridge_dorsal 5 N side rod pin', br_key[('screws_plus_key', 0.13)]['cases']['spread_side_5N_rod_pin']['peak_physical_vm_MPa']),
        ('bridge_dorsal v4.2 fan relief', br_key[('screws_plus_key', 0.13)]['cases']['spread_side_5N_rod_pin']['zones_vm_MPa']['v42_fan_relief_zone']),
    ][::-1]
    bx.barh([b[0] for b in bars], [b[1] for b in bars], color=SERIES[0], height=.58)
    for k, (_, val) in enumerate(bars):
        bx.text(val + 8, k, f'{val:.0f}', va='center', fontsize=8.5, color=INK)
    bx.axvline(372, color=INK, lw=1, ls=(0, (4, 3)))
    bx.text(372, len(bars) - .3, '7075 min\nyield 372', ha='center', va='bottom', fontsize=8, color=INK)
    bx.set(xlim=(0, 440), ylim=(-.6, len(bars) - .35), xlabel='Peak von Mises (MPa)')
    bx.tick_params(axis='y', length=0, labelcolor=INK, labelsize=8.3)
    bx.spines['left'].set_visible(False)
    fig.text(.03, .03, 'H900 candidate yield = 1103 MPa (off-scale right). CalculiX 2.24 agrees within 0.0009%. Feasibility screen only; no hardware tested.', color=SOFT, fontsize=8)
    fig.savefig(out_dir / 'contour_checks.png', facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--runs', type=Path, required=True)
    cli.add_argument('--here', type=Path, default=HERE)
    cli.add_argument('--out', type=Path, required=True)
    cli.add_argument('--src-root', type=Path, default=None)
    a = cli.parse_args()
    data = build(a.runs, a.src_root)
    (a.here / 'results.json').write_text(json.dumps(data, indent=1) + '\n')
    figures(data, a.runs, a.out)
