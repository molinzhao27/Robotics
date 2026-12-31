"""Before and after sections of the little_pip_link study, cut from the solids."""
from __future__ import annotations

import cadquery as cq
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection
from matplotlib.patches import Circle

from engineering.small_taps.little_wall import little_wall as w

METAL, NEW, MOTOR, RED, INK = '#D5DADC', '#7FB59A', '#E7D9BF', '#C0392B', '#1C2226'


def section(ax, shape, origin, normal, axes, fc, ec, lw):
    pick = lambda p: (getattr(p, axes[0]), getattr(p, axes[1]))
    for f in cq.Face.makePlane(80, 80, origin, normal).intersect(shape).Faces():
        v, tri = f.tessellate(.01, .1)
        v = np.array([pick(p) for p in v])
        ax.add_collection(PolyCollection(v[np.array(tri)], fc=fc, ec=fc, lw=.4))
        for e in f.Edges():
            ax.plot(*zip(*map(pick, e.positions(np.linspace(0, 1, 2 if e.geomType() == 'LINE' else 40)))), color=ec, lw=lw)


def dim(ax, a, b, text, at, color=INK):
    ax.annotate('', a, b, arrowprops=dict(arrowstyle='<->', color=color, lw=1.3, shrinkA=0, shrinkB=0), zorder=8)
    ax.annotate(text, ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), at, color=color, fontsize=9.5, ha='center', va='center', zorder=9,
                arrowprops=dict(arrowstyle='-', color=color, lw=.7), bbox=dict(fc='white', ec='none', pad=1.5))


def draw(path):
    fig, axs = plt.subplots(2, 2, figsize=(12.5, 10.4), constrained_layout=True)
    root, e = w.R6H, w.Y + w.R6H
    solids = ((w.current(), 'Now', w.END), (w.candidate(), 'Study pad', w.Y + w.PAD_R))
    for col, (solid, name, edge) in enumerate(solids):
        ax = axs[0, col]
        cut = dict(origin=(0, w.SPAN, w.Z), normal=(0, 0, 1), axes='xy')
        section(ax, w.motor(), fc=MOTOR, ec='#9A8560', lw=.8, **cut)
        section(ax, solid, fc=METAL, ec=INK, lw=1., **cut)
        if col:
            section(ax, w.added(), fc=NEW, ec=INK, lw=1., **cut)
        for s in (-1, 1):
            ax.plot([w.ENTRY, w.ENTRY + 2.6, w.ENTRY + 3.125], [w.Y + s * root] * 2 + [w.Y + s * .65], color=RED, lw=1.2, ls='--')
        dim(ax, (1.05, e), (1.05, edge), f'{edge - e:.3f} at the 6H limit', (4.3, 16.3 if not col else 15.35), RED)
        dim(ax, (1.65, edge), (1.65, w.motor().intersect(cq.Edge.makeLine(cq.Vector(1.65, 13, w.Z), cq.Vector(1.65, w.SPAN, w.Z)))
                                  .BoundingBox().ymin), '1.47 to the motor ear', (-.6, 15.2)) if not col else None
        ax.set(xlim=(-2.4, 6.4), ylim=(11.4, 17.2), xlabel='X, along the tap', ylabel='Y',
               title=f'{"AB"[col]}  {name}: section through the tap at Z +4.35')
        ax = axs[1, col]
        cut = dict(origin=(1.10, w.SPAN, 0), normal=(1, 0, 0), axes='zy')
        section(ax, w.motor(), fc=MOTOR, ec='#9A8560', lw=.8, **cut)
        section(ax, solid, fc=METAL, ec=INK, lw=1., **cut)
        if col:
            section(ax, w.added(), fc=NEW, ec=INK, lw=1., **cut)
        ax.add_patch(Circle((w.Z, w.Y), root, fill=False, ec=RED, lw=1.2, ls='--', zorder=6))
        ax.text(3.2, 17.3, 'next motor', color='#7A6740', fontsize=9.5, ha='center')
        if col:
            a, b = nearest(w.added(), w.motor())
            dim(ax, a, b, f'{np.hypot(a[0] - b[0], a[1] - b[1]):.2f} to the motor', (7.9, 13.4))
            ax.annotate('R1.70 about the tap, R1.00 blends', (w.Z - 1.2, w.Y + 1.2), (1.6, 12.0), fontsize=9.5, ha='center',
                        arrowprops=dict(arrowstyle='-', lw=.7), bbox=dict(fc='white', ec='none', pad=1.5))
        ax.set(xlim=(-.6, 9.4), ylim=(11.4, 18.0), xlabel='Z', ylabel='Y',
               title=f'{"CD"[col]}  {name}: section at X 1.10, past the seat face')
    for ax in axs.flat:
        ax.set_aspect('equal')
        ax.spines[['top', 'right']].set_visible(False)
        ax.title.set_fontsize(10.5)
    fig.suptitle('little_pip_link tap wall, mm. Red dashes: 6H limit thread with a sharp root. Green: study metal only.\n'
                 'BUILD HOLD. Not in the CAD, nothing cut or tested.', fontsize=11.5, fontweight='bold')
    fig.savefig(path, dpi=130)


def nearest(a, b):
    """Closest points of two solids on the +Z side, as (z, y)."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    pad = max(a.Solids(), key=lambda s: s.Center().z)
    d = BRepExtrema_DistShapeShape(pad.wrapped, b.wrapped)
    p, q = d.PointOnShape1(1), d.PointOnShape2(1)
    return (p.Z(), p.Y()), (q.Z(), q.Y())
