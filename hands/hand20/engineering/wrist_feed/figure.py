"""Plan view of the released and study routes. python -m engineering.wrist_feed.figure"""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

from engineering.wrist_feed import check, route
from slim import palm
from slim.wiring import feeds, rod

COLORS = ('#B5483A', '#C08A1E', '#2F7D6B', '#2F6DB5', '#7A4BB0')


def main():
    frame = next(p.shape for p in palm.build() if p.name == 'palm_frame')
    import cadquery as cq
    cut = cq.Solid.makeBox(60, 40, .02, cq.Vector(-26, -26, 3.8)).intersect(frame)
    outlines = [[e.positionAt(t).toTuple()[:2] for t in np.linspace(0, 1, 12)] for e in cut.Edges()
                if e.BoundingBox().zmin > 3.8199]
    fig, axes = plt.subplots(1, 2, figsize=(11, 6.6), sharey=True)
    for ax, title, x, y0, y1, (x0, x1) in ((axes[0], 'Released route', route.production(), 1.5, 3.5, (-9.7, 15.7)),
                                 (axes[1], 'Study route', route.load(), *route.TAPE_Y, route.LEGS)):
        for o in outlines:
            ax.plot(*np.array(o).T, color='#30393D', lw=1.1)
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color='#9AA5A8', alpha=.45, lw=0))
        k = np.linalg.norm(rod.curvature(x), axis=2)
        for q, w in enumerate(x):
            ax.plot(w[:, 0], w[:, 1], color=COLORS[q // 4], lw=2.1, solid_capstyle='round')
        q, n = np.unravel_index(k.argmax(), k.shape)
        p = x[q, n + 1]
        r = check.summary(x)['worst_radius_mm']
        ax.plot(*p[:2], 'o', ms=13, mfc='none', mec='#111', mew=1.6)
        ax.set_title(f'{title}\ntightest bend {r:.1f} mm, {route.ratio(r):.1f} x wire diameter', fontsize=13)
        for i, jx in enumerate(feeds.JX):
            ax.add_patch(Rectangle((jx - 3.7, 9.5), 7.4, 3, fc='#E4E8E9', ec='#30393D', lw=.8))
            ax.text(jx, 11, f'J{i+1}', ha='center', va='center', fontsize=11)
        ax.text(x1 + .4, y0 + .2, 'tie', fontsize=11, color='#4A5559')
        ax.set(xlim=(-18, 24), ylim=(-26, 13.5), aspect='equal', xlabel='X, mm')
        for s in ('top', 'right'):
            ax.spines[s].set_visible(False)
    axes[0].set_ylabel('Y, mm, toward the fingers')
    fig.tight_layout()
    fig.savefig(route.HERE / 'route.png', dpi=110)


if __name__ == '__main__':
    main()
