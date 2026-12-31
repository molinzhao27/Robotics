"""Pictures of the pieces and drawings of the lip, from the exported files: python -m qualification.pearl_tooling.proof --out OUT"""
from __future__ import annotations
import argparse, json
from pathlib import Path
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from . import cavity as V, parts as T, release as R

COLOR = {'core': (.93, .55, .32), 'side_thumb': (.55, .70, .80), 'side_little': (.55, .70, .80), 'index': (.90, .89, .85), 'middle': (.80, .79, .75), 'ring': (.90, .89, .85), 'little': (.80, .79, .75), 'thumb': (.86, .84, .78),
         'foot': (.38, .42, .45), 'key': (.85, .75, .35), 'gauge': (.80, .79, .75)}
MOVE = {'core': (0, -95, 0), 'side_thumb': (-6, -48, 0), 'side_little': (6, -48, 0), 'index': (-6, 14, 0), 'middle': (-2, 14, 0), 'ring': (2, 14, 0), 'little': (6, 14, 0), 'thumb': (-22, 16, 0), 'foot': (0, -110, 0)}


def world(out, name, rows):
    m = trimesh.load(out / 'stl' / f'{name}.stl'); m.merge_vertices(); m.apply_transform(np.linalg.inv(np.array(rows[name]['world_to_print']))); return m


def paint(items, eye, size=900, up=(0, 1., 0)):
    """Flat shaded picture with matching depth, `eye` is the view direction."""
    z = np.array(eye, float) / np.linalg.norm(eye); x = np.cross(up, z); x /= np.linalg.norm(x); B = np.array([x, np.cross(z, x), z]); allp = np.concatenate([m.vertices @ B.T for m, _ in items]); lo, hi = allp.min(0), allp.max(0)
    k = (size - 60) / max(hi[0] - lo[0], hi[1] - lo[1]); W, H = int((hi[0] - lo[0]) * k) + 60, int((hi[1] - lo[1]) * k) + 60; D = np.full((H, W), -np.inf); I = np.full((H, W, 3), .975); light = np.array([-.45, .55, .70]); light /= np.linalg.norm(light)
    for m, c in items:
        t = m.triangles @ B.T; n = m.face_normals @ B.T; f = n[:, 2] > 0; t, n = t[f], n[f]; s = (.34 + .66 * np.clip(n @ light, 0, 1))[:, None] * np.array(c)
        for a in range(len(t)):                     # one triangle at a time, inside its own box
            p = np.c_[(t[a, :, 0] - lo[0]) * k + 30, H - 30 - (t[a, :, 1] - lo[1]) * k]; x0, y0 = np.floor(p.min(0)).astype(int); x1, y1 = np.ceil(p.max(0)).astype(int) + 1
            X, Y = np.meshgrid(np.arange(x0, x1), np.arange(y0, y1)); d = (p[1, 1] - p[2, 1]) * (p[0, 0] - p[2, 0]) + (p[2, 0] - p[1, 0]) * (p[0, 1] - p[2, 1])
            if abs(d) < 1e-9: continue
            u = ((p[1, 1] - p[2, 1]) * (X - p[2, 0]) + (p[2, 0] - p[1, 0]) * (Y - p[2, 1])) / d; v = ((p[2, 1] - p[0, 1]) * (X - p[2, 0]) + (p[0, 0] - p[2, 0]) * (Y - p[2, 1])) / d; w = 1 - u - v
            zz = u * t[a, 0, 2] + v * t[a, 1, 2] + w * t[a, 2, 2]; ok = (u > -1e-3) & (v > -1e-3) & (w > -1e-3) & (zz > D[y0:y1, x0:x1]); D[y0:y1, x0:x1][ok] = zz[ok]; I[y0:y1, x0:x1][ok] = s[a]
    return Image.fromarray((np.clip(I, 0, 1)**(1 / 1.6) * 255).astype(np.uint8))


def light(m, n=9000): return m.simplify_quadric_decimation(face_count=n) if len(m.faces) > n else m


def pieces(out, rows):
    M = {n: world(out, n, rows) for n in (*T.STRIPS, *T.JOINTS, 'foot')}
    try: M = {n: light(m) for n, m in M.items()}
    except Exception: pass                          # no decimation library, only slower
    a = paint([(M[n], COLOR[n]) for n in M], (-.35, .25, 1.)); b = paint([(M[n].copy().apply_translation(MOVE[n]), COLOR[n]) for n in M], (-.35, .25, 1.), 1250)
    F = ImageFont.load_default(26); pic = Image.new('RGB', (a.width + b.width + 60, max(a.height, b.height) + 90), (249, 249, 249)); pic.paste(a, (20, 70)); pic.paste(b, (a.width + 40, 70)); d = ImageDraw.Draw(pic)
    d.text((30, 20), 'Assembled, back of the hand', fill=(30, 30, 30), font=F); d.text((a.width + 50, 20), 'Out: foot, orange, blue, thumb, index to little', fill=(30, 30, 30), font=F); pic.save(out / 'proof_pieces.png')


def outline(m, o, n, i, j): return [d[:, [i, j]] for d in m.section(plane_origin=o, plane_normal=n).discrete]


def lip(out, rows, rep):
    M = {n: world(out, n, rows) for n in T.STRIPS}; k = V.SHRINK; fig, A = plt.subplots(1, 3, figsize=(17, 5.6), gridspec_kw=dict(width_ratios=(1.5, 1, 1)))
    for n, m in M.items():
        for q in outline(m, (0, -1.5 * k, 0), (0, 1, 0), 0, 2): A[0].plot(*q.T, color=np.array(COLOR[n]) * .75, lw=1.6, label=n)
        for q in outline(m, (0, 1.2, 0), (0, 1, 0), 0, 2): A[0].plot(*q.T, color='#999', lw=.7)
    A[0].set_title('Bottom of the lip groove (colour) and the surface just above it (grey), X and Z'); h = dict(zip(*A[0].get_legend_handles_labels()[::-1])); A[0].legend(h.values(), h.keys(), fontsize=8, loc='center')
    for ax, (n, o, nn, i, s, t) in zip(A[1:], (('side_thumb', (0, 0, -1.), (0, 0, 1), 0, -1, 'Thumb side, section at Z -1'), ('core', (10., 0, 0), (1, 0, 0), 2, 1, 'Back of the wrist, section at X 10'))):
        for q in outline(M[n], o, nn, i, 1): ax.fill(*q.T, color=COLOR[n], alpha=.55); ax.plot(*q.T, color='k', lw=1)
        edge = 31. if i == 0 else 14.9; ax.set_xlim(*sorted((s * (edge - 4), s * (edge + 3)))); ax.set_ylim(-6, 3); ax.set_aspect('equal'); ax.set_title(t); ax.grid(alpha=.3)
        for y, w in ((T.LIP[0] * k, 'lip, arm side'), (T.LIP[1] * k, 'lip, finger side'), (T.TRIM['top'] * k, 'cut here: hem')): ax.axhline(y, color='#b03020', lw=.7, ls='--'); ax.annotate(f'{w} {y:.2f}', (s * (edge + 2.9), y), ha='right' if s > 0 else 'left', va='bottom', fontsize=7, color='#b03020')
    A[0].set_aspect('equal'); A[0].grid(alpha=.3); fig.suptitle('Lip groove from the exported STL files, mm at mould scale 1.004. CAD only'); fig.tight_layout(); fig.savefig(out / 'proof_lip.png', dpi=110); plt.close(fig)


def bars(out, rep):
    L = rep['lip_inside_length_mm']['at_mould_scale']; r = rep['release']; n = ['one rigid piece', *r]; g = [rep['one_piece_former']['least_peak_girth_mm'], *(v['girth_mm'] for v in r.values())]
    fig, ax = plt.subplots(figsize=(9, 4.4)); ax.barh(n[::-1], g[::-1], color=['#4f7f97'] * len(r) + ['#c8643c']); ax.axvline(L, color='k', lw=1.2); ax.text(L + 2, len(n) - .45, f'lip at rest {L:.0f}', fontsize=9)
    for i, v in enumerate(g[::-1]): ax.text(v + 2, i, f'{v:.0f}', va='center', fontsize=9)
    ax.set_xlabel('Taut girth that has to pass the wrist lip, mm'); ax.set_ylim(-.6, len(n) + .1); ax.spines[['top', 'right']].set_visible(False); ax.set_title('Only the one-piece former needs the lip to stretch'); fig.tight_layout(); fig.savefig(out / 'proof_release.png', dpi=120); plt.close(fig)


def trial(out, rows):
    names = ('trial_core', 'trial_side_thumb', 'trial_side_little', 'foot'); M = {n: world(out, n, rows) for n in names}; col = lambda n: COLOR[n.replace('trial_', '')]
    a = paint([(M[n], col(n)) for n in names], (-.5, .45, 1.), 620); g = trimesh.load(out / 'stl' / 'gauge.stl'); g.merge_vertices(); b = paint([(g, COLOR['gauge'])], (.5, -1., .45), 620, (0, 0, 1.))
    pic = Image.new('RGB', (a.width + b.width + 60, max(a.height, b.height) + 70), (249, 249, 249)); pic.paste(a, (20, 60)); pic.paste(b, (a.width + 40, 60)); d = ImageDraw.Draw(pic); F = ImageFont.load_default(22)
    d.text((24, 18), 'Wrist trial on its foot', fill=(30, 30, 30), font=F); d.text((a.width + 44, 18), 'Stretch gauge, lines at six girths', fill=(30, 30, 30), font=F); pic.save(out / 'proof_trial.png')


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', required=True); out = Path(ap.parse_args().out); rep = json.loads((out / 'report.json').read_text()); rows = rep['parts']
    lip(out, rows, rep); bars(out, rep); trial(out, rows); pieces(out, rows)
    from .export import manifest; manifest(out, rows, rep['skin'])


if __name__ == '__main__': main()
