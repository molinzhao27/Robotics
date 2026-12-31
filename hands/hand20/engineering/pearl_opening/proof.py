"""Pictures from the exported files: python -m engineering.pearl_opening.proof --skin SKIN --out OUT --mechanism mechanism.pkl"""
from __future__ import annotations
import argparse, pickle
from pathlib import Path
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont
from qualification.cuff_release import collar as C, flex as F
from qualification.pearl_tooling.proof import paint
from . import parts as T, skin as S

WHITE, FLAP, PRINT, RED = (.93, .92, .90), (.93, .60, .35), (.62, .72, .80), (.75, .15, .10)
BG = (249, 249, 249)


def net(G, d=.35):
    """Closed thin sheet from the flap's points, laid under the skin."""
    n, m = G.shape[:2]; du, dv = np.gradient(G, axis=0), np.gradient(G, axis=1); N = np.cross(du, dv); N /= np.linalg.norm(N, axis=2)[..., None]; c = G.reshape(-1, 3).mean(0); s = -np.sign((N * (G - [c[0] * .3, 0, 0]) * [1, 0, 0]).sum()); a = G + s * .08 * N; b = G + s * (.08 + d) * N
    I = np.arange(n * m).reshape(n, m); q = np.stack([I[:-1, :-1], I[1:, :-1], I[1:, 1:], I[:-1, 1:]], -1).reshape(-1, 4); f = np.r_[q[:, [0, 1, 2]], q[:, [0, 2, 3]]]; return trimesh.Trimesh(np.r_[a.reshape(-1, 3), b.reshape(-1, 3)], np.r_[f, f[:, ::-1], f + n * m, f[:, ::-1] + n * m], process=False)


def opened(v, k, spread=90., back=False):
    """Back and palm swung apart round the line through both holes. A drawing of the idea, not a computed shape."""
    a, b = (np.array([k.section(k.centre(s)).at(s, float(S.z_cut(s, k.centre(s)))), k.centre(s), float(S.z_cut(s, k.centre(s)))]) for s in ('thumb', 'little')); e = (b - a) / np.linalg.norm(b - a); y = v[:, 1]; xa, xb = (np.interp(y, k.line(s)[0][:, 1], k.line(s)[0][:, 0]) for s in ('thumb', 'little')); w = np.clip((v[:, 0] - xa) / (xb - xa), 0, 1); z = S.z_cut('thumb', y) * (1 - w) + S.z_cut('little', y) * w
    d = np.maximum((a[1] * (1 - w) + b[1] * w) - y, 0); t = np.where((v[:, 2] > z) | back, -1., 1.) * np.radians(spread / 2) * np.clip(d / 16., 0, 1); r = v - a; c, s = np.cos(t)[:, None], np.sin(t)[:, None]; return a + r * c + np.cross(e, r) * s + (r @ e)[:, None] * e * (1 - c)


def rope(p, r=.35):
    return trimesh.util.concatenate([trimesh.creation.cylinder(r, segment=(p[i], p[i + 1]), sections=6) for i in range(len(p) - 1)])


def crop(m, y): return m.submesh([np.flatnonzero(m.triangles[:, :, 1].min(1) < y)], append=True)


def sheet(path, rows, title, size=30):
    f, g = ImageFont.load_default(size), ImageFont.load_default(size - 6); W = max(sum(p.width for p, _ in r) + 30 * (len(r) + 1) for r in rows); H = 80 + sum(max(p.height for p, _ in r) + 60 for r in rows); pic = Image.new('RGB', (W, H), BG); d = ImageDraw.Draw(pic); d.text((30, 22), title, fill=(30, 30, 30), font=f); y = 80
    for r in rows:
        x = 30
        for p, t in r: d.text((x, y), t, fill=(60, 60, 60), font=g); pic.paste(p, (x, y + 34)); x += p.width + 30
        y += max(p.height for p, _ in r) + 60
    pic.save(path)


def pictures(out, m, k):
    cut = trimesh.load(out / 'stl/reference_cut_skin.stl'); cut.merge_vertices(); lines = [(rope(k.line(s, 'out')[0][(k.line(s)[0][:, 1] < k.centre(s) - S.HOLE)] + [S.SIGN[s] * .1, 0, 0]), RED) for s in ('thumb', 'little')]; flaps = [(net(T.flap(k, s)), FLAP) for s in ('thumb', 'little')]
    whole = cut if len(cut.faces) < 60000 else cut.simplify_quadric_decimation(face_count=60000); low = crop(cut, 62.)
    a = [(paint([(whole, WHITE)], (0, 0, 1.), 620), 'Back of the hand, closed'), (paint([(whole, WHITE)], (0, 0, -1.), 620), 'Palm, closed'), (paint([(low, WHITE), *lines, *flaps], (-1., -.35, .1), 620), 'Thumb side, cut in red'), (paint([(low, WHITE), *lines, *flaps], (1., -.1, .1), 620), 'Little-finger side, cut in red')]
    sheet(out / 'proof_closed.png', [a[:2], a[2:]], 'Two side cuts, outside shape unchanged. Orange: flap behind the hole')
    fine = low.subdivide_to_size(2.5); w = trimesh.Trimesh(opened(fine.vertices, k), fine.faces, process=False); fl = [(trimesh.Trimesh(opened(q.vertices, k, back=True), q.faces, process=False), c) for q, c in flaps]
    b = [(paint([(w, WHITE), *fl], (-.75, -1., .35), 760), 'Open, seen from the arm and thumb side'), (paint([(w, WHITE), *fl], (.8, -.9, .3), 760), 'Open, seen from the little-finger side')]; sheet(out / 'proof_open.png', [b], 'Opened to a 90 degree V. A drawing, not a calculated shape')


def tools(out):
    import json
    rows = json.loads((out / 'results.json').read_text())['parts']
    def world(n): q = trimesh.load(out / f'stl/{n}.stl'); q.merge_vertices(); q.apply_transform(np.linalg.inv(np.array(rows[n]['world_to_print']))); return q
    low = crop(trimesh.load(out / 'stl/reference_cut_skin.stl'), 60.); a = [(paint([(world(f'{s}_guide').apply_translation((q * 22, 0, 0)), PRINT), (low, WHITE), (world(f'{s}_block').apply_translation((-q * 6, -62, 0)), (.80, .80, .62))], (q, -.55, .45), 620), f'{n} side') for s, q, n in (('thumb', -1, 'Thumb'), ('little', 1, 'Little-finger'))]
    b = [(paint([(trimesh.load(out / 'stl/flat_guide.stl'), PRINT)], (.2, -.5, 1.), 520), 'Flat guide for scrap sheets'), (paint([(trimesh.load(out / 'stl/loop_bar.stl'), PRINT)], (.2, -.6, .8), 640), 'Loop bar: pegs for a 300 and a 350 mm string')]; sheet(out / 'proof_tools.png', [a, b], 'Guide on the skin (blue), block from inside (tan)', 26)


def layers(out, m, k, parts, heights=(-1.5, 24.)):
    """True sections at the cuts: skin, flap, collar and the mechanism behind them, neutral pose."""
    col = F.mesh(C.collar(), .03); fig, A = plt.subplots(2, 2, figsize=(11, 10.5)); near = [trimesh.Trimesh(v, f, process=False) for _, v, f in parts.values() if v[:, 1].min() < 30 and v[:, 1].max() > -4]
    for r, y in enumerate(heights):
        for c, s in enumerate(('thumb', 'little')):
            ax = A[r, c]; G = T.flap(k, s); y = float(G[int(abs(G[:, 0, 1] - y).argmin()), 0, 1]) if y > C.Y1 else y; z = float(S.z_cut(s, y)); x = k.section(y).at(s, z, 'out'); se = k.section(y); ax.fill(*se.out.T, color='#d9d4ca', lw=0, zorder=0); ax.fill(*se.inn.T, color='white', lw=0, zorder=.5)
            for q in near:
                seg = trimesh.intersections.mesh_plane(q, (0, 1., 0), (0, y + .011, 0))
                for e in seg: ax.plot(e[:, 0], e[:, 2], color='#6d7a86', lw=.8, zorder=1)
            if y < C.Y1:
                for e in trimesh.intersections.mesh_plane(col, (0, 1., 0), (0, y + .011, 0)): ax.plot(e[:, 0], e[:, 2], color='#2f6f9f', lw=1.6, zorder=3)
            else:
                q = net(G)
                p = trimesh.intersections.mesh_plane(q, (0, 1., 0), (0, y + .01, 0))
                for e in p: ax.plot(e[:, 0], e[:, 2], color='#d9703a', lw=2, zorder=4)
            ax.plot([x - 2.6, x + 2.6], [z, z], color='#b03020', lw=1.4, ls='--', zorder=5); ax.set_xlim(x - 9, x + 9); ax.set_ylim(z - 9, z + 9); ax.set_aspect('equal'); ax.set_title(f'{"Thumb" if s == "thumb" else "Little-finger"} side at Y {y:.1f}', fontsize=11); ax.set_xlabel('X, mm'); ax.set_ylabel('Z, mm')
    fig.suptitle('Sections at the cuts, neutral. Beige skin, red cut, orange flap (0.35 mm), blue collar, grey hardware', fontsize=12); fig.tight_layout(); fig.savefig(out / 'proof_sections.png', dpi=110); plt.close(fig)


def main():
    a = argparse.ArgumentParser(description=__doc__); a.add_argument('--skin', required=True); a.add_argument('--out', required=True); a.add_argument('--mechanism', required=True); o = a.parse_args(); out = Path(o.out); _, m, _ = S.load(o.skin, .04); k = S.Skin(m)
    pictures(out, m, k); tools(out); layers(out, m, k, pickle.loads(Path(o.mechanism).read_bytes())['parts'])


if __name__ == '__main__': main()
