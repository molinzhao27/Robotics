"""Annotated comparison images from the exported STEP files. CPU only.

python -m engineering.overtravel.cmc.proof TRIAL_DIR RELEASE/assembly.step --shapes wire_shapes.npz --wires wires.json --out DIR

Labels sit beside the models, never on them. Wires are the solver's shapes at the
angle shown. Looms to other joints, taps and covers are left out and the captions say so.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

from engineering.overtravel.cmc import clip as K
from engineering.overtravel.cmc import common as C
from engineering.overtravel.cmc.export import COLOR, paint
from slim import profile as S
from slim.mockup.render import Scene, view
from slim.wiring import routes

J, INK, MUTED, BAD = K.JOINT, '#1F2529', '#5A646B', '#A32818'
F = S.drive_frame(J)
I = np.linalg.inv(F)


def font(size, bold=False):
    return ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc', size, index=1 if bold else 0)


def tube(path, r=routes.OD / 2, n=10):
    t = np.gradient(path, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    a = np.cross(t, [1., .13, .07])
    a /= np.linalg.norm(a, axis=1)[:, None]
    b = np.cross(t, a)
    w = np.linspace(0, 2 * np.pi, n, endpoint=False)
    v = (path[:, None] + r * (np.cos(w)[None, :, None] * a[:, None] + np.sin(w)[None, :, None] * b[:, None])).reshape(-1, 3)
    i, k = np.meshgrid(np.arange(len(path) - 1), np.arange(n), indexing='ij')
    p, q, s, u = i * n + k, i * n + (k + 1) % n, (i + 1) * n + (k + 1) % n, (i + 1) * n + k
    return v, np.vstack([np.c_[p.ravel(), q.ravel(), s.ravel()], np.c_[p.ravel(), s.ravel(), u.ravel()]])


class Bench:
    """Thumb CMC parts of one STEP file, in the fixed joint frame."""

    def __init__(self, path, rows):
        self.items = {}
        for n, s in C.read_step(path).items():
            link = rows[n]['link'] if n in rows else 'thumb_opposition'
            if link not in ('thumb_opposition', 'thumb_cmc') or n.startswith(('loom_', 'tap_')) or 'mcp' in n:
                continue
            v, f = C.mesh(s, .015)
            self.items[n] = v, f, link, paint(n, rows[n]['material'] if n in rows else '')

    def posed(self, q):
        """At a stop angle the clip that stops it is drawn pushed onto the plate."""
        D = S.delta({J: q})
        for n, (v, f, link, c) in sorted(self.items.items(), key=lambda t: 'yoke' not in t[0]):
            T = I @ D[link]
            w = v @ T[:3, :3].T + T[:3, 3]
            for s in K.SIDES:
                if n == f'cmc_{s}_clip' and q == K.stop_angle(s):
                    w = w - [0, K.SEAT, K.SIGN[s] * K.SEAT]
            yield n, w, f, c


def shot(items, direction, scale, size, centre=(0., 0., 0.)):
    v = view(direction, (0, 0, 1))
    s = Scene(v, scale, size, (v[0] @ np.array(centre), v[1] @ np.array(centre)))
    for p, f, c in items:
        s.add(p, f, c)
    return s.image()


def cut(bench, q, x, size, scale):
    """Filled section across the joint axis at height x."""
    im = Image.new('RGB', (size[0] * 2, size[1] * 2), 'white')
    d, k = ImageDraw.Draw(im), scale * 2
    for n, v, f, c in bench.posed(q):
        if v[:, 0].min() >= x or v[:, 0].max() <= x:
            continue
        sec = trimesh.Trimesh(v, f).section(plane_origin=(x, 0, 0), plane_normal=(1, 0, 0))
        if sec is None:
            continue
        rings = [p[:, 1:] * [k, -k] + [size[0], size[1]] for p in sec.discrete]
        area = [abs(np.sum(p[:-1, 0] * p[1:, 1] - p[1:, 0] * p[:-1, 1])) for p in rings]
        order = np.argsort(area)[::-1]
        for r in order:
            inside = sum(_in(rings[r][0], rings[o]) for o in order if area[o] > area[r])
            d.polygon([tuple(p) for p in rings[r]], fill='white' if inside % 2 else c, outline=INK)
    return im.resize(size, Image.LANCZOS)


def _in(p, ring):
    a, b = ring[:-1], ring[1:]
    k = (a[:, 1] > p[1]) != (b[:, 1] > p[1])
    return int((p[0] < a[k, 0] + (p[1] - a[k, 1]) * (b[k, 0] - a[k, 0]) / (b[k, 1] - a[k, 1])).sum() % 2)


def tile(im, head, body, tone=INK):
    w, h = im.size
    out = Image.new('RGB', (w, h + 92), 'white')
    out.paste(im, (0, 92))
    d = ImageDraw.Draw(out)
    head, body = head.replace(' -', ' \u2212'), body.replace(' -', ' \u2212')
    d.text((18, 14), head, font=font(25, True), fill=tone)
    for i, line in enumerate(body.split('\n')):
        d.text((18, 46 + 22 * i), line, font=font(18), fill=MUTED)
    return out


def sheet(title, sub, rows, path, wires=False):
    w = max(sum(t.width for t in r) for r in rows)
    h = 128 + sum(r[0].height for r in rows) + 56
    out = Image.new('RGB', (w, h), 'white')
    d = ImageDraw.Draw(out)
    d.text((18, 20), title, font=font(38, True), fill=INK)
    d.text((18, 72), sub, font=font(21), fill=MUTED)
    y = 128
    for r in rows:
        d.line((18, y, w - 18, y), fill='#D9DEE1', width=2)
        x = 0
        for t in r:
            out.paste(t, (x, y + 4))
            x += t.width
        y += r[0].height
    x = 18
    for c, name in ((COLOR['cmc_back_clip'], 'Back clip (new)'), (COLOR['cmc_bend_clip'], 'Bend clip (new)'),
                    ('#B9C4AA', 'Opposition yoke, 7075, released'), ('#8EA4B8', 'CMC yoke, 17-4PH, released'),
                    ('#D5D8DA', 'Motor'), ('#C9A227', 'CMC wires'))[:6 if wires else 5]:
        d.rectangle((x, y + 16, x + 22, y + 38), fill=c, outline=INK)
        d.text((x + 32, y + 17), name, font=font(19), fill=INK)
        x += 62 + int(d.textlength(name, font=font(19)))
    out.save(path)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('trial', type=Path)
    p.add_argument('step', type=Path)
    p.add_argument('--shapes', type=Path, required=True)
    p.add_argument('--wires', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    rows = {q['name']: q for q in json.loads((a.step.parent / 'manifest.json').read_text())['parts']}
    old, new = Bench(a.trial / 'thumb_release.step', rows), Bench(a.trial / 'thumb_cmc_trial.step', rows)
    lines = np.load(a.shapes)
    radius = {f'{r["deg"]:g}': r['radius_mm'] for d in json.loads(a.wires.read_text()).values() for r in d}

    def wires(q):
        return [(*tube(shape), '#C9A227') for shape in lines[f'{q:g}']]
    body = lambda b, q: [(v, f, c) for _, v, f, c in b.posed(q)]
    front = {'back': (1, .25, .35), 'bend': (1, -.3, -.5)}
    big, mid = (620, 500), (620, 430)
    grid = []
    for side, past, word in (('back', -45., 'Backwards'), ('bend', 95., 'Folding')):
        lim, stop = K.limit(side), K.stop_angle(side)
        at = (0, 4, 1) if side == 'back' else (0, 2, -3)
        grid.append([
            tile(shot(body(new, lim), front[side], 14, big, at), f'{word}: limit {lim:g}°', 'With clips. The clip is still clear of the CMC yoke.'),
            tile(shot(body(new, stop), front[side], 14, big, at), f'With clips: stops at {stop:g}°', f'Metal on metal, {K.PAST:g}° past the limit.'),
            tile(shot(body(old, past), front[side], 14, big, at), 'Release: nothing stops it', f'Shown at {past:g}°, 30° past the limit.', BAD)])
    sheet('Thumb CMC: two clips against the released hand', 'CAD of an unmade trial part. Other thumb parts, wires and covers are left out of this view.',
          grid, a.out / 'cmc_comparison.png')
    behind = (-1., .12, .12)
    row = [tile(shot(body(b, q) + wires(q), behind, 13, big, (0, 3, 0)), h, f'Tightest bend in the CMC wires: {radius[f"{q:g}"]:.1f} mm radius', t)
           for b, q, h, t in ((new, -17.5, 'Clips, back stop -17.5°', INK), (old, -45., 'Release, -45°', BAD),
                              (new, 67.5, 'Clips, bend stop 67.5°', INK), (old, 95., 'Release, 95°', BAD))]
    sheet('What the clips protect: the CMC wires', 'Seen from the motor back. Solved wire shapes at each angle. 5.4 mm is the tightest radius accepted in the release.',
          [row], a.out / 'cmc_wires.png', wires=True)
    cuts = [[tile(cut(new, K.stop_angle(s), 5.9, mid, 17), f'Contact, {s} stop', 'Section 5.9 mm in front of the seat centre.\nThe horn meets the flat end of the CMC yoke cheek.'),
             tile(cut(new, K.stop_angle(s), 0., mid, 17), f'Seat, {s} stop', 'Section through the seat plate.\nEach clip hooks two edges of the plate.'),
             tile(shot([(v, f, c) for n, v, f, c in new.posed(0.) if n.startswith(f'cmc_{s}')],
                       (.8, .6, .8) if s == 'back' else (.8, .6, -.8), 19, mid, (2, 3, 6 if s == 'back' else -6)),
                  f'{s.capitalize()} clip and its screw', 'One M1.6x5 replaces an M1.6x4 ear screw.\nIt only keeps the clip from coming off.')] for s in K.SIDES]
    sheet('How each clip seats and stops', 'Sections cut from the exported trial STEP, at the stop angle. The working clip is drawn pushed home, the other with its 0.05 mm gaps.', cuts, a.out / 'cmc_sections.png')


if __name__ == '__main__':
    main()
