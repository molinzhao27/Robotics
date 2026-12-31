"""True sections through the CAD solids with drills, taps and a thread mill drawn on top."""
from __future__ import annotations

import cadquery as cq
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import PathPatch, Polygon
from matplotlib.path import Path as Outline

from engineering.small_taps import small_taps as S
from slim import links, thumb
from slim.profile import lengths

INK, METAL, BLUE, RED, GREEN = '#1d2326', '#d5dadc', '#1f5fa8', '#c0392b', '#2b7a4b'


def section(ax, shape, origin, normal, u, v):
    for face in cq.Face.makePlane(120, 120, origin, normal).intersect(shape).Faces():
        verts, codes = [], []
        for wire in [face.outerWire(), *face.innerWires()]:
            runs = [[(getattr(p, u), getattr(p, v)) for p in e.positions(np.linspace(0, 1, 2 if e.geomType() == 'LINE' else 30))]
                    for e in wire.Edges()]
            ring = runs.pop(0)
            gap = lambda run, back: np.hypot(*np.subtract(run[-1 if back else 0], ring[-1]))
            if runs and min(gap(q, b) for q in runs for b in (0, 1)) > 1e-3:
                ring = ring[::-1]
            while runs:
                i, back = min(((i, b) for i in range(len(runs)) for b in (0, 1)), key=lambda k: gap(runs[k[0]], k[1]))
                run = runs.pop(i)
                ring += (run[::-1] if back else run)[1:]
            verts += ring
            codes += [Outline.MOVETO] + [Outline.LINETO] * (len(ring) - 1)
        ax.add_patch(PathPatch(Outline(verts, codes), fc=METAL, ec=INK, lw=.9, hatch='///'))


def mark(ax, a, b, text, at, color):
    ax.annotate('', a, b, arrowprops=dict(arrowstyle='<->', color=color, lw=1.2, shrinkA=0, shrinkB=0), zorder=9)
    ax.annotate(text, ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), at, color=color, fontsize=9.5, ha='center', va='center', zorder=10,
                arrowprops=dict(arrowstyle='-', color=color, lw=.8), bbox=dict(fc='white', ec='none', pad=1.5))


def draw(path):
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'hatch.linewidth': .4, 'hatch.color': '#a5aeb2'})
    fig, axs = plt.subplots(2, 3, figsize=(18, 9.6))
    shape, y, z = S.metal('little', 'pip')
    solid = S.filled(shape, y, z)
    lead, cone, end = S.LEAD_P * .35, S.point(1.30), S.FULL + S.LEAD_P * .35
    cases = ((axs[0, 0], 3.30, 'flat', 'A  Drill 3.30, flat-ended 1.5P tap: short of one pitch'),
             (axs[0, 1], 3.30, 'centre', 'B  Drill 3.30, tap with a 0.80 centre: hits the point'),
             (axs[0, 2], 4.10, 'centre', 'C  Drill 4.10, same tap: clears by more than one pitch'),
             (axs[1, 0], 3.30, 'mill', 'D  Drill 3.30, single-form thread mill: fits'))
    for ax, depth, tool, title in cases:
        section(ax, solid, (0, 0, z), (0, 0, 1), 'x', 'y')
        x = lambda d: S.X0 + d
        ax.add_patch(Polygon([(x(0), y - .65), (x(depth), y - .65), (x(depth + cone), y), (x(depth), y + .65), (x(0), y + .65)],
                             fc='white', ec=BLUE, lw=1.3, zorder=3))
        for s in (-1, 1):
            ax.plot([x(0), x(S.FULL)], [y + .8 * s] * 2, color=GREEN, lw=1.5, zorder=4)
        if tool == 'mill':
            tip = S.FULL + S.MILL_LC
            body = [(0, .35), (S.FULL - .1, .35), (S.FULL, .585), (tip, .585)]
            mark(ax, (x(tip), y), (x(depth), y), f'{depth - tip:.2f} at least', (1.4, 11.75), BLUE)
        else:
            tip = end + (S.CENTRE if tool == 'centre' else 0)
            body = [(0, .8), (S.FULL, .8), (end, .62)] + ([(end, .46), (tip, 0)] if tool == 'centre' else [])
            room = depth + cone - tip if tool == 'centre' else depth - end
            if room > 0:
                bottom = depth + cone if tool == 'centre' else depth
                mark(ax, (x(tip), y), (x(bottom), y), f'{room:.2f} clear, rule 0.35', (2.0, 11.75), RED if room < .35 else GREEN)
            else:
                ax.annotate(f'{-room:.2f} overlap', (x(tip), y), (2.0, 11.75), color=RED, fontsize=9.5, ha='center', zorder=10,
                            arrowprops=dict(arrowstyle='-', color=RED), bbox=dict(fc='white', ec='none', pad=1.5))
        pts = [(x(a), y + b) for a, b in body] + [(x(a), y - b) for a, b in body[::-1]]
        ax.add_patch(Polygon(pts, fc='#8b9498', ec=INK, lw=.9, alpha=.75, zorder=5))
        mark(ax, (1.15, y + .65), (1.15, y + .958), '0.308 beside the drill', (2.4, 14.75), INK)
        ax.set(xlim=(-2.1, 3.6), ylim=(11.4, 15.1), xlabel='X, along the tap', ylabel='Y')
        ax.set_title(title, loc='left', fontsize=10.5)
    L = lengths('little')[2]
    for ax, part, x0, yc, r, zs, bx, title, zt in (
            (axs[1, 1], links._distal('little_dip', L), -3., links._tip_screw_y(L), .8, (-1.3, 1.3), 'y',
             'E  little_dip_link at X -3.00, M1.6 through', 0),
            (axs[1, 2], thumb._blade(), 17., -2.4, 1., (-2.4, .8), 'x', 'F  thumb_ip_blade at Y 17.00, M2 through', 1)):
        if bx == 'y':
            section(ax, part, (x0, 0, 0), (1, 0, 0), 'y', 'z')
            a, b = (yc + r, zs[0]), (yc + r + .455, zs[0])
            ax.set(xlim=(12.6, 17.6), ylim=(-2.4, 2.2), xlabel='Y', ylabel='Z')
            at = (15.1, -2.0)
        else:
            section(ax, part, (0, x0, 0), (0, 1, 0), 'x', 'z')
            a, b = (yc - r - .4, zs[0]), (yc - r, zs[0])
            ax.set(xlim=(-5.4, 6.2), ylim=(-4.4, 2.2), xlabel='X', ylabel='Z')
            at = (0.2, -3.7)
        mark(ax, a, b, ('0.455' if bx == 'y' else '0.400') + ' exit edge. Deburr only, no countersink', at, RED)
        ax.set_title(title, loc='left', fontsize=10.5)
    for ax in axs.flat:
        ax.set_aspect('equal')
        ax.spines[['top', 'right']].set_visible(False)
    fig.suptitle('Small tap sections, true CAD solids, mm. Panels A to D: little_pip_link at Z +4.35. Green: 2.60 full thread. '
                 'Tool ends are assumed shapes. BUILD HOLD, nothing cut.', x=.01, ha='left', fontsize=12, weight='bold')
    fig.tight_layout(rect=(0, 0, 1, .96))
    fig.savefig(path, dpi=115)
