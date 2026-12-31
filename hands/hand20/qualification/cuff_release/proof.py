"""Pictures from the real solids: two sections through the wrist and the collar going on. Pillow and matplotlib only."""
from __future__ import annotations
import sys
import numpy as np
import trimesh
from matplotlib import pyplot as plt
from matplotlib.patches import PathPatch, Polygon as Patch
from matplotlib.path import Path
from shapely.geometry.polygon import orient
from . import collar as C, flex as F

sys.path.insert(0, str(C.HERE.parents[1] / 'slim' / 'mockup'))
INK = dict(palm='#59636B', guard='#8A949B', collar='#E07A3E', glove='#C9D3DA', skin='#C9D3DA', cord='#2F7FB5', screw='#B8935A', old='#E07A3E')


def cut(m, axis, at):
    """Closed outlines of a mesh on a plane. Axis 0 gives (Y, Z), axis 1 gives (X, Z)."""
    from shapely import linestrings, polygonize
    from shapely.ops import unary_union
    n = np.eye(3)[axis]; o = n * at; s = trimesh.intersections.mesh_plane(m, n, o); k = [i for i in range(3) if i != axis]
    if not len(s): return []
    g = [p for p in polygonize([unary_union(linestrings(np.round(s[..., k], 3)))]).geoms if p.area > 1e-4]
    if not g: return []
    q = np.zeros((len(g), 3)); r = [p.representative_point() for p in g]; q[:, k] = [(p.x, p.y) for p in r]; q[:, axis] = at
    votes = sum(m.contains(q + d).astype(int) for d in np.random.default_rng(1).normal(0, 2e-3, (5, 3)))      # rays can graze an edge
    return [p for p, v in zip(g, votes) if v > 2]


def fill(ax, polys, color, z=1, **kw):
    for p in polys:
        o = orient(p); rings = [np.array(r.coords) for r in (o.exterior, *o.interiors)]; codes = np.concatenate([[Path.MOVETO] + [Path.LINETO] * (len(r) - 2) + [Path.CLOSEPOLY] for r in rings])
        ax.add_patch(PathPatch(Path(np.concatenate(rings), codes), fc=color, ec='#20262A', lw=.5, zorder=z, **kw))


def skirt_line(back=True):
    """Drawn run of the skirt from the cord to the glove. Not a solved shape."""
    z = [11.65 + .75 + .75, 13.0, 13.0, 11.15, 11.15, 13.9] if back else [13.15, 13.0, 13.0, 13.0, 13.0, 14.3]
    return np.c_[[-2.6, -1.75, .15, 2.0, 3.45, 7.0], z]


def sections(near, collar_mesh, cord_mesh, path):
    fig, ax = plt.subplots(2, 2, figsize=(13, 9.4))
    screws = [F.mesh(s) for s in C.screws()]
    for a, (axis, at, box, title) in zip(ax.flat, ((0, 0., (-9, 10, 7.5, 17), 'Back of the wrist, x 0'), (0, 16.01, (-9, 10, -17, -7.5), 'At a cuff screw, x 16'), (0, 0., (-9, 10, -17.5, -8), 'Palm side with Pearl, x 0'), (1, -.6, (-33, -23, -5, 5), 'Thumb side, y -0.6: tongue in the key slot'))):
        pearl = 'Pearl' in title
        fill(a, cut(near['organic_skin' if pearl else 'balanced_glove'], axis, at), INK['glove'])
        palm = cut(near['palm_frame'], axis, at); assert sum(p.area for p in palm) > 500, f'{title}: palm outline did not close'
        fill(a, palm, INK['palm']); fill(a, cut(near['palm_guard'], axis, at), INK['guard'])
        fill(a, cut(collar_mesh, axis, at), INK['collar'], 3); fill(a, cut(cord_mesh, axis, at), INK['cord'], 4)
        for s in screws: fill(a, cut(s, axis, at), INK['screw'], 5)
        if axis == 0 and at == 0 and not pearl: a.plot(*skirt_line().T, color=INK['cord'], lw=2, zorder=6)
        a.set(xlim=box[:2], ylim=box[2:], aspect='equal', title=title, xlabel=('y' if axis == 0 else 'x') + ', mm', ylabel='z, mm'); a.grid(alpha=.2)
    fig.legend(handles=[Patch([(0, 0)], fc=INK[k], ec='k', label=t) for k, t in (('palm', 'palm, unchanged'), ('guard', 'guard, unchanged'), ('collar', 'collar'), ('cord', 'cord and skirt (skirt run is drawn)'), ('glove', 'Seam knit or Pearl skin'), ('screw', 'existing M2 screw'))], ncol=6, loc='lower center', frameon=False)
    fig.tight_layout(rect=(0, .06, 1, 1)); fig.savefig(path, dpi=130); plt.close(fig)


def going_on(near, path, force=.45, offsets=(46, 20, 0)):
    from render import Scene, view
    from PIL import Image
    m, u, P, S = F.model(); Q, th, _ = F.bend(u, P, S, ((0, force), (0, -force))); wide = F.carry(m, P, Q, th); out = []
    R = view((.45, -.75, .55), (0, 0, 1.)); keep = near['palm_frame'].copy(); keep.update_faces((keep.triangles_center[:, 1] < 30)); keep.remove_unreferenced_vertices()
    for d in offsets:
        s = Scene(R, 5.2, (620, 520), (14., 2.)); g = (m if d == 0 else wide).copy(); g.vertices = g.vertices + (d, 0, 0)
        for mm, c in ((keep, INK['palm']), (near['palm_guard'], INK['guard']), (g, INK['collar'])): s.add(np.asarray(mm.vertices), np.asarray(mm.faces), c)
        out.append(s.image())
    sheet = Image.new('RGB', (sum(i.width for i in out), out[0].height), 'white'); x = 0
    for i in out: sheet.paste(i, (x, 0)); x += i.width
    sheet.save(path)
