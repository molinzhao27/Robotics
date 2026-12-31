"""Pictures from the exported GLBs only: shaded views, cover over hardware, and true plane cuts.

    python -m contour.glove.proof <combined.glb> <pose> <out dir>
"""
from __future__ import annotations
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw
from contour.glove import field as fd, glb, nails, preview as pv, sections as sc
from contour.glove.export import SHELL
from contour.layout import frames as fr
from contour.tip import curves as tip

VIEWS = {'neutral': dict(back=(0, 4), three_quarter=(22, 26), palm=(180, 4), palm_three_quarter=(-150, 16), little_side=(90, 6), thumb_side=(-78, 12)),
         'graceful': dict(back=(0, 4), three_quarter=(-42, 22), palm=(180, 4), palm_three_quarter=(-150, 16), little_side=(90, 6), thumb_side=(-80, 12))}
STEEL = (.40, .43, .47), .5


def hand_mesh(M):
    n = [k for k in M if not k.startswith(('contour_cover_', 'contour_nail_'))]; o = np.cumsum([0]+[len(M[k][0]) for k in n]); return np.concatenate([M[k][0] for k in n]), np.concatenate([M[k][1]+o[i] for i, k in enumerate(n)])


def cut(v, f, origin, normal, up):
    """2D segments of a mesh cut by a plane: axes (normal x up... right, up)."""
    import trimesh
    n = np.asarray(normal, float); u = np.asarray(up, float); r = np.cross(u, n); d = (v-origin)@n; k = (d[f].min(1) <= 0) & (d[f].max(1) >= 0)
    s = trimesh.intersections.mesh_plane(trimesh.Trimesh(v, f[k], process=False), n, origin); return np.stack([(s-origin)@r, (s-origin)@u], -1)


def sections(M, pose, out):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection as LC
    F = fd.Field(pose); hv, hf = hand_mesh(M); fig, A = plt.subplots(2, 5, figsize=(22, 9.2), gridspec_kw={'height_ratios': [.72, 1]})
    for i, d in enumerate(fr.DIGITS):
        N = nails.Nail(F, d); T = N.M; L = fr.lengths(d)[2]; near = lambda v, f, r=34: (v, f[np.linalg.norm(v[f[:, 0]]-N.world(np.array([[0, 8., 0]]))[0], axis=1) < r]); n, y, z = T[:3, 0], T[:3, 1], T[:3, 2]
        for ax, o, no, up, lab in ((A[0, i], N.world(np.array([[N.shift*0+float(N.x0(12.)-N.shift), 0, 0]]))[0], n, z, f'{d}: length cut'), (A[1, i], N.world(np.array([[0, .60*L, 0]]))[0], y, z, f'{d}: cross cut at {.60*L:.1f} mm')):
            for m, c, w in ((near(hv, hf), '#8a939c', .7), (near(*M[SHELL]), '#1d6fd1', 1.3), (near(*M[f'contour_nail_{d}']), '#d1603d', 1.5)):
                s = cut(*m, o, no, up)
                if ax is A[0, i] and np.cross(up, no)@y < 0: s[..., 0] *= -1
                ax.add_collection(LC(s, colors=c, linewidths=w))
            if ax is A[0, i] and d != 'thumb':
                q = L*np.sin(np.linspace(0, np.pi/2, 300)); zd, zp, _ = tip.pure_panel_a_outer_station(d, q); ax.plot(np.r_[q, q[::-1]], np.r_[zd, zp[::-1]], 'k--', lw=.9)
            ax.set_xlim(*((-14, 30) if ax is A[0, i] else (-15, 15))); ax.set_ylim(-14, 13); ax.set_aspect('equal'); ax.set_title(lab, fontsize=11); ax.grid(alpha=.2); ax.spines[['top', 'right']].set_visible(False)
    h = [plt.Line2D([], [], color=c, ls=l, label=t) for c, l, t in (('#1d6fd1', '-', 'cover knit (cut)'), ('#d1603d', '-', 'nail plate (cut)'), ('#8a939c', '-', 'real hand parts (cut)'), ('k', '--', 'approved Panel A line'))]
    fig.legend(handles=h, loc='lower center', ncol=4, frameon=False, fontsize=12); fig.suptitle(f'Contour cover, {pose}: plane cuts through the exported file (mm)', fontsize=14); fig.tight_layout(rect=(0, .04, 1, .98)); fig.savefig(out/f'sections_{pose}.png', dpi=110); plt.close(fig)


def main(path, pose, out, only=()):
    out = Path(out); out.mkdir(parents=True, exist_ok=True); M = glb.meshes(path); skin = [(*M[SHELL], None, *pv.SKIN)]+[(*M[f'contour_nail_{d}'], None, *pv.NAIL) for d in fr.DIGITS]; hv, hf = hand_mesh(M)
    V = VIEWS.get(pose, VIEWS['graceful'])
    for k, (a, e) in V.items():
        if not only or k in only: pv.render(skin, a, e, (1200, 1500)).save(out/f'{pose}_{k}.png')
    if not only or 'overlay' in only:
        allv = np.concatenate([M[SHELL][0]]); c = (allv.min(0)+allv.max(0))/2; ims = []
        for k in ('back', 'three_quarter', 'palm', 'little_side'):
            q = dict(size=(900, 1200), center=c, span=np.ptp(allv[:, 1])*1.12); s = pv.render(skin, *V[k], **q); h = pv.render([(hv, hf, None, *STEEL)], *V[k], **q); ims.append(Image.blend(h, s, .42))
        S = pv.sheet(ims, 4); ImageDraw.Draw(S).text((24, 20), f'Contour cover over the real 399 parts, {pose}. Cover blended at 42 % opacity.', fill=(235, 235, 235)); S.save(out/f'{pose}_overlay.png')
    if not only or 'sections' in only: sections(M, pose, out)


if __name__ == '__main__': main(*sys.argv[1:4], only=sys.argv[4:])
