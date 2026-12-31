"""Draw declared beads so layers and support reach can be inspected without the slicer window."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import toolpaths
from matplotlib.collections import LineCollection
from matplotlib.patches import PathPatch
from matplotlib.path import Path as Outline

MODEL, SUPPORT, BRIM, MARK = "#3B4A54", "#F28C38", "#B9C4CC", "#D6246E"


def fill(ax, shape, color):
    for p in toolpaths.pieces(shape):
        rings = [np.asarray(r.coords) for r in (p.exterior, *p.interiors)]
        codes = [
            c for r in rings for c in [Outline.MOVETO, *[Outline.LINETO] * (len(r) - 2), Outline.CLOSEPOLY]
        ]
        ax.add_patch(PathPatch(Outline(np.vstack(rings), codes), fc=color, lw=0))


def side(ax, layers, axis):
    for pick, color, alpha in (("support", SUPPORT, 0.10), ("model", MODEL, 0.10)):
        rows = []
        for layer in layers:
            lines = layer.support if pick == "support" else [p for v in layer.model.values() for p in v]
            for _, points in lines:
                v = [p[axis] for p in points]
                rows.append([(min(v), layer.z), (max(v), layer.z)])
        ax.add_collection(LineCollection(rows, colors=color, linewidths=0.6, alpha=alpha))
    ax.set_xlabel("XY"[axis] + " mm")
    ax.set_ylabel("Z mm")


def draw(layers, items, audits, path, title):
    """First layer, the layers that most need a look, then two side projections."""
    marks = []
    for item in items:
        seen = audits[item.info["name"]]
        for row in [*seen["floating"][:2], *seen["missing_edge"][:1], *seen["overhang"][:3]]:
            marks.append((row["z_mm"], np.array(row["box_mm"]) + np.tile(item.mesh.bounds[0, :2], 2)))
    zs = [layers[0].z]
    for z in [m[0] for m in marks] + [layers[int(len(layers) * f)].z for f in (0.25, 0.5, 0.72)]:
        if len(zs) < 4 and all(abs(z - other) > 0.5 for other in zs):
            zs.append(z)
    pad = 32 if any(layer.support for layer in layers) else 6
    low = np.min([i.mesh.bounds[0] for i in items], axis=0) - pad
    high = np.max([i.mesh.bounds[1] for i in items], axis=0) + pad
    tall = float(np.clip(5.5 * (high[1] - low[1]) / (high[0] - low[0]), 3, 8))
    fig, axes = plt.subplots(2, 3, figsize=(18, 2 * tall + 1), constrained_layout=True)
    for ax, z in zip(axes.flat, zs):
        layer = min(layers, key=lambda a: abs(a.z - z))
        fill(ax, toolpaths.beads(layer.brim), BRIM)
        fill(ax, toolpaths.beads(layer.support), SUPPORT)
        fill(ax, toolpaths.beads([p for v in layer.model.values() for p in v]), MODEL)
        for at, (a, b, c, d) in marks:
            if abs(at - layer.z) < 0.01:
                ax.add_patch(plt.Rectangle((a - 0.5, b - 0.5), c - a + 1, d - b + 1, fill=False, ec=MARK, lw=1.5))
        ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), title=f"layer top z = {layer.z:.2f} mm")
        ax.set_aspect("equal")
    for ax, axis in zip(axes.flat[len(zs) :], (0, 1)):
        side(ax, layers, axis)
        ax.set(xlim=(low[axis], high[axis]), ylim=(0, high[2] - pad + 2), title="all layers from the side")
        ax.set_aspect("equal")
    fig.suptitle(f"{title}  |  dark model, orange support, grey brim, pink outline = inspect")
    fig.savefig(path, dpi=80)
    plt.close(fig)
