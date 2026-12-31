"""Measure one exported Pearl skin and write the trial kit. From `hands/hand20`:

    python -m engineering.pearl_opening.export --skin organic_skin.step --mechanism mechanism.pkl --room room.json --out OUT [--steps measure,tools,rest]

It stops with a list of problems if the skin, the room under it or a printed part breaks a limit. STEP files are in palm world mm at
the size of the cured skin, STL files are turned as printed. The skin is only read. Nothing in the glove build uses these files.
"""
from __future__ import annotations
import argparse, hashlib, json, pickle
from pathlib import Path
import numpy as np
import trimesh
from qualification.cuff_release import collar as C
from qualification.cuff_release.retention import layout as R
from qualification.pearl_tooling import cavity as V, export as X, release
from . import loops as L, parts as T, skin as S

SHEET, GLUE = .35, .15           # flap sheet and glue under it, assumed
ROOM = SHEET + GLUE              # least room asked for under the flap
SIDES = ('thumb', 'little')
INSIDE = dict(thumb=(-1, -1), little=(1, -1))         # flat net to paper (Y down): from inside the glove, fingers up, the back of the hand is on the left at the thumb and on the right at the little finger
KIT = dict(thumb_block=(0, 1, 0), thumb_guide=(0, 1, 0), little_block=(0, 1, 0), little_guide=(0, 1, 0), flat_guide=(0, 0, 1), loop_bar=(0, 0, 1))      # which way is up on the printer
RELEASE = 'p58 (poses62), experimental, HOLD: scrap and string tests only'


def strips(k):
    """Where each cut leaves the wrist, against the ends of the two skirt strips that hold the skin there."""
    out = {}
    for s in SIDES:
        i = SIDES.index(s); z = float(S.z_cut(s, C.GROOVE[1])); out[s] = dict(cut_z=round(z, 2), back_strip_ends_z=R.ENDS['back'][i], palm_strip_ends_z=R.ENDS['palm'][i], free_corner_mm=[round(R.ENDS['back'][i] - z, 2), round(z - R.ENDS['palm'][i], 2)],
                         lip_depth_mm=round(abs(k.section(-.3).at(s, z) - k.section(-1.5).at(s, z)), 2))
    return out


def thinnest(k):
    """Least depth of the lip and where it is, far from the cuts."""
    from shapely.geometry import LineString, Point
    a, t = k.section(-.6).inn, LineString(k.section(-1.5).inn); b = k.section(-.3).inn; d = np.array([t.distance(Point(p)) for p in b]); j = int(d.argmin()); return dict(mm=round(float(d[j]), 2), at_xz=b[j].round(1).tolist())


def turn(name, m):
    z = np.array(KIT[name], float); x = np.array([1., 0, 0]); M = np.eye(4); M[:3, :3] = [x, np.cross(z, x), z]; q = m.copy(); q.apply_transform(M); lo, hi = q.bounds; M[:3, 3] = (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]); q = m.copy(); q.apply_transform(M); return q, M


def overlap(q):
    """Least width of the loose part, square to the cut, away from its two ends."""
    from shapely.geometry import LineString, Point
    c = np.interp(0, np.linspace(-T.FREE, T.BOND, q.shape[1]), np.arange(q.shape[1])); j = int(c); line = LineString(q[:, j] * (1 - c + j) + q[:, j + 1] * (c - j)); return round(min(line.distance(Point(p)) for p in q[4:-4, 0]), 1)


def template(path, nets):
    """Both flaps at true size on one A4 page."""
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297" font-family="Helvetica,Arial" font-size="3.4">', '<rect width="210" height="297" fill="#fff"/>',
         f'<text x="15" y="16" font-size="5">HAND20 Pearl, inner flaps, RIGHT hand, inside of the skin facing you</text><text x="15" y="23">{RELEASE}</text>', '<text x="15" y="29">Print at 100 %. The square must be 50 mm.</text><rect x="145" y="36" width="50" height="50" fill="none" stroke="#000" stroke-width=".25"/>']
    for i, (s, q) in enumerate(nets.items()):
        q = q * INSIDE[s]; q = q - q.min((0, 1)) + (28 + 58 * i, 45); ring = np.r_[q[:, 0], q[-1], q[::-1, -1], q[0, ::-1]]; pts = lambda a: ' '.join(f'{x:.2f},{y:.2f}' for x, y in a); c = np.interp(0, np.linspace(-T.FREE, T.BOND, q.shape[1]), np.arange(q.shape[1])); j = int(c); w = c - j; line = q[:, j] * (1 - w) + q[:, j + 1] * w; run = np.r_[0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))]; at = run[-1] - T.ROOT - S.HOLE; h = np.array([np.interp(at, run, line[:, a]) for a in (0, 1)])
        glue = np.r_[line[run < at], q[run >= at][:, 0], q[-1], q[::-1, -1], q[0, ::-1][q[0, ::-1, 0].argsort()[::-1]][:0], line[:1]]
        o += [f'<polygon points="{pts(glue)}" fill="#f6d9b8"/>', f'<polygon points="{pts(ring)}" fill="none" stroke="#000" stroke-width=".25"/>', f'<polyline points="{pts(line)}" fill="none" stroke="#b03020" stroke-width=".25" stroke-dasharray="2 1"/>', f'<circle cx="{h[0]:.2f}" cy="{h[1]:.2f}" r="{S.HOLE}" fill="none" stroke="#b03020" stroke-width=".25"/>',
              f'<text x="{q[..., 0].min():.1f}" y="{q[..., 1].max() + 7:.1f}">{"Thumb" if s == "thumb" else "Little-finger"} side</text>']
    o += ['<text x="15" y="130">Black: cut line. Red dashed: lies under the cut in the skin. Red circle: the round hole in the skin, do not cut it in the flap.</text>', '<text x="15" y="136">Orange: glue area, on the back-of-hand side and all round beyond the hole. White: stays loose under the palm side.</text>', '<text x="15" y="142">The lower end sits 12.5 mm above the finished hem, clear of the skirt bond.</text>', '</svg>']; Path(path).write_text('\n'.join(o) + '\n')


def measure(k, parts): return dict(target_mm=L.TARGET, closed_lip=L.closed(k, L.TARGET), one_cut_flat_pct=L.one_cut(k, L.TARGET), two_cuts=L.table(k), closed_palm=L.closed_palm(k, parts), strips=strips(k), thinnest_lip=thinnest(k), cut_from_hem_mm={s: round(float(k.below(s, S.HEM + .1)) + .1, 1) for s in SIDES}, hole_centre_y={s: round(k.centre(s), 2) for s in SIDES})


def problems(rep):
    bad = []; m, r = rep.get('measure'), rep.get('room')
    if m:
        for s, q in m['strips'].items():
            if not q['palm_strip_ends_z'] < q['cut_z'] < q['back_strip_ends_z']: bad.append(f'{s}: the cut meets a skirt strip at the wrist')
        y40 = next(q for q in m['two_cuts'] if q['top_y'] == [40., 40.])
        if y40['uncut_above_mm'] < 270: bad.append('the skin above the holes is shorter than the one this was drawn for')
    if r:
        for n in ('thumb Y 40', 'little Y 40'):
            w = min(r['flap'][n], key=lambda q: q['room_mm'])
            if w['room_mm'] < ROOM: bad.append(f"{n}: {w['room_mm']} mm under the flap at {w['part']}, needs {ROOM:.2f}")
    for n, q in rep.get('parts', {}).items():
        if not q['closed']: bad.append(f'{n}: STL is not closed')
        if abs(q.get('in_skin_mm3', 0)) > .5: bad.append(f"{n}: {q['in_skin_mm3']} mm3 inside the skin")
        if q.get('shadow_mm') and q['shadow_mm'] > release.lip_length(1.): bad.append(f'{n}: does not go through the closed lip')
        if max(q['size_mm']) > 200: bad.append(f'{n}: too large')
    return bad


def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__); a.add_argument('--skin', required=True); a.add_argument('--mechanism', required=True); a.add_argument('--room', required=True); a.add_argument('--out', required=True); a.add_argument('--steps', default='measure,thumb,little,rest'); o = a.parse_args(argv)
    out = Path(o.out); [(out / d).mkdir(parents=True, exist_ok=True) for d in ('step', 'stl')]; steps = o.steps.split(','); f = out / 'results.json'; solid, m, ident = S.load(o.skin); k = S.Skin(m); rep = json.loads(f.read_text()) if f.exists() else {}
    if rep.get('skin') != ident: rep = dict(release=RELEASE, skin=ident, parts={})
    rep['room'] = json.loads(Path(o.room).read_text()); made = {}
    if 'measure' in steps: rep['measure'] = json.loads(json.dumps(measure(k, pickle.loads(Path(o.mechanism).read_bytes())['parts']), default=float))
    inside = V.cavity(solid, 1.)[0] if {'thumb', 'little'} & set(steps) else None
    for s in SIDES:
        if s in steps: made[f'{s}_block'], made[f'{s}_guide'] = T.tools(solid, k, s, inside)
    if 'rest' in steps:
        made['flat_guide'] = T.flat_guide(); made['loop_bar'], rep['loop_pegs_mm'] = T.loop_bar(); c = T.cut_skin(solid, k); c.exportStep(str(out / 'step/reference_cut_skin.step')); V.mesh(c, .03).export(out / 'stl/reference_cut_skin.stl'); rep['cut_skin'] = dict(solids=len(c.Solids()), removed_mm3=round(solid.Volume() - c.Volume(), 1))
        nets = {s: T.flat(T.flap(k, s)) for s in SIDES}; template(out / 'flap_templates_a4.svg', {s: q[0] for s, q in nets.items()}); rep['flap_flat_error_pct'] = {s: q[1] for s, q in nets.items()}; rep['flap_under_palm_side_mm'] = {s: overlap(q[0]) for s, q in nets.items()}
    for n, p in made.items():
        p.exportStep(str(out / f'step/{n}.step')); w = V.mesh(p, .03); q, M = turn(n, w); q.export(out / f'stl/{n}.stl'); rep['parts'][n] = dict(closed=bool(q.is_watertight), volume_cm3=round(q.volume / 1000, 1), world_to_print=M.round(6).tolist(), **{a: b for a, b in X.printing(q).items() if a != 'mould_face_beyond_45_mm2'}, sha256=hashlib.sha256((out / f'stl/{n}.stl').read_bytes()).hexdigest())
        if n.startswith(SIDES): b = p.BoundingBox(); near = solid.intersect(T.box(b.xmin - 2, b.xmax + 2, b.ymin - 2, b.ymax + 2, b.zmin - 2, b.zmax + 2)); rep['parts'][n]['in_skin_mm3'] = round(sum(v.Volume() for v in p.intersect(near).Solids()), 3)
        if n.endswith('block'): rep['parts'][n]['shadow_mm'] = round(release.least_shadow(w.vertices, (0, 1., 0))[0], 1)
    rep['parts'] = {n: rep['parts'][n] for n in KIT if n in rep['parts']}; rep['problems'] = problems(rep); f.write_text(json.dumps(rep, indent=1) + '\n'); print('problems:', rep['problems']); return 1 if rep['problems'] else 0


if __name__ == '__main__': raise SystemExit(main())
