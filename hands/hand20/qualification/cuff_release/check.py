"""Checks on the real mechanism. `python -m qualification.cuff_release.check --cache DIR --out report.json`

DIR keeps the tessellated mechanism and both gloves in six poses between runs. What is missing or out of date is built from this
checkout. A Pearl pose takes a few minutes, so build them one at a time first: `--cache DIR --solve pearl rest`.
"""
from __future__ import annotations
import argparse, hashlib, json, pickle
from pathlib import Path
import cadquery as cq
import numpy as np
from slim.profile import Part
from . import collar as C, fit, flex as F
from .pattern import LOOP
from .production import with_lip

ROOT = C.HERE.parents[1]
HARD = ('slim/palm.py', 'slim/profile.py', 'slim/architecture/profile.json', 'slim/architecture/stack.py', 'slim/fingers.py', 'slim/thumb.py', 'slim/drives.py', 'slim/links.py', 'slim/tipshape.py', 'slim/assembly.py', 'slim/electronics.py', *(f'slim/wiring/{n}' for n in ('feeds.py', 'routes.py', 'rod.py', 'shapes.py', 'simulate.py', 'shapes.npz')), *(f'handcad/{n}.py' for n in ('core', 'skeleton', 'mounts', 'palm', 'drives', 'assembly')), 'config/skeleton.json')
COVER_SOURCES = dict(        # the Pearl skin is solved round the moving wires, so it depends on all hard parts
    seam=('slim/profile.py', 'slim/architecture/profile.json', 'slim/balanced.py', 'handcad/core.py', 'handcad/mounts.py', 'handcad/palm.py', *(f'handcad/balanced{n}.py' for n in ('', '_rig', '_shape', '_surface')), 'gloves/balanced/contacts_slim.npz'),
    pearl=(*HARD, 'slim/organic.py', *(f'handcad/organic{n}.py' for n in ('', '_hand', '_shape', '_surface'))))
OWN = tuple(f'qualification/cuff_release/{n}' for n in ('collar.py', 'fit.py', 'flex.py', 'production.py', 'data/pearl_opening.json'))
SOURCES = tuple(dict.fromkeys((*HARD, *COVER_SOURCES['seam'], *COVER_SOURCES['pearl'], *OWN)))
POSES = ('neutral', 'hero', 'personal', 'spread', 'open', 'rest')        # every pose either glove is offered in
SCREW_AIR = .1                              # least CAD air from a glove to the two cuff screws
COVER = dict(seam=('balanced', 'balanced_glove'), pearl=('organic', 'organic_skin'))
ESCAPE = dict(squash=.30, wedge=(.5, 1.0), softer=.7)      # assumed: cord bundle can thin by 30 %; radial push per unit pull; printed PETG against its data sheet


def digest(paths): return {str(p): hashlib.sha256((ROOT / p).read_bytes()).hexdigest() for p in paths}


def mechanism(cache):
    f = Path(cache) / 'mechanism.pkl'; key = digest(HARD)
    if f.exists():
        d = pickle.loads(f.read_bytes())
        if d['key'] == key: return d['parts']
    from slim import assembly
    parts = {}
    for p in assembly.build():
        v, t = p.shape.tessellate(.05, .25); parts[p.name] = (p.link, np.array([a.toTuple() for a in v]), np.array(t))
    f.parent.mkdir(parents=True, exist_ok=True); f.write_bytes(pickle.dumps(dict(key=key, parts=parts))); return parts


def cover(kind, cache, pose='neutral'):
    module, name = COVER[kind]; f = Path(cache) / f'{name}_{pose}.brep'; k = f.with_suffix('.json'); key = digest(COVER_SOURCES[kind])
    if not (f.exists() and k.exists() and json.loads(k.read_text()) == key):
        from importlib import import_module
        f.parent.mkdir(parents=True, exist_ok=True); next(p.shape for p in import_module(f'slim.{module}').build(pose) if p.name == name).exportBrep(str(f)); k.write_text(json.dumps(key))
    return cq.Shape.importBrep(str(f))


def pearl_with_lip(cache, pose='neutral'): return with_lip(Part('organic_skin', 'palm', cover('pearl', cache, pose), 'silicone', 'cast', '#FFFFFF', 'organic', {})).shape


def volume(a, b): return round(sum(s.Volume() for s in a.intersect(b).Solids()), 4)


def worn(kind, cache, pose):
    """One glove in one pose as the Slim build delivers it, against the collar, both cuff screws with their heads and the palm."""
    from slim import palm as SP
    c, bare = C.collar(), cover(kind, cache, pose); s = pearl_with_lip(cache, pose) if kind == 'pearl' else bare; palm = {p.name: p.shape for p in SP.build() if p.name in ('palm_frame', 'palm_guard')}
    r = dict(valid=s.isValid(), solids=len(s.Solids()), collar_mm3=volume(s, c), screws_mm3=[volume(s, q) for q in C.screws()], screw_air_mm=[round(s.distance(q), 3) for q in C.screws()], collar_air_mm=round(s.distance(c), 4))
    if kind == 'pearl':
        wrist = palm['palm_frame'].intersect(C.box(-45, 45, -6, 3, -30, 30))
        r.update(lip_mm3=round(s.Volume() - bare.Volume(), 1), lip_in_palm_mm3=volume(C.pearl_lip(), palm['palm_frame']), lip_to_palm_mm=round(C.pearl_lip().distance(wrist), 3), hem_air_mm=round(bare.distance(c), 4))
    return r


def solids(cache):
    """Exact overlaps in the wrist. The closed ring is measured the same way for comparison."""
    from slim import palm as SP
    c, old = C.collar(), SP.cuff_tongue(); near = {p.name: p.shape for p in SP.build() if p.shape.BoundingBox().ymin < 9}; rows = {n: volume(c, s) for n, s in near.items()}; frame = near['palm_frame']
    seam, lip = cover('seam', cache), C.pearl_lip(); pearl = pearl_with_lip(cache)
    return dict(valid=c.isValid(), volume_mm3=round(c.Volume(), 1), parts_checked=len(near), overlap_mm3={n: v for n, v in rows.items() if v > 1e-3},
                must_be_clear_mm3=dict(cord=volume(c, C.cord()), skirt_band=volume(c, C.skirt_band()), cord_in_palm=volume(C.cord(), frame), skirt_band_in_palm=volume(C.skirt_band(), frame), pearl_skin=volume(c, pearl), pearl_lip=volume(c, lip),
                                       pearl_skin_and_screws=round(sum(volume(pearl, s) for s in C.screws()), 4), outside_old_outline=round(c.cut(C.tube(C.Y0, 6, 0)).Volume(), 3)),
                seam_knit_mm3=dict(collar=volume(c, seam), closed_ring=volume(old, seam), screws=round(sum(volume(seam, s) for s in C.screws()), 4)), pearl=dict(solids=len(pearl.Solids()), lip_mm3=round(pearl.Volume() - cover('pearl', cache).Volume(), 1), screw_air_mm=round(min(pearl.distance(s) for s in C.screws()), 3)))


def layers(shape, step=.16):
    """Printed arm side down, no supports. Islands, and how far any layer reaches past the one below."""
    from .proof import cut
    from shapely.ops import unary_union
    import shapely
    m = F.mesh(shape, .02); lo, hi = m.bounds[:, 1]; last = None; islands, reach = [], []
    for y in np.arange(lo + step / 2, hi, step):
        now = unary_union(cut(m, 1, y))
        if last is not None:
            parts = list(getattr(now, 'geoms', [now])); islands += [(round(float(y), 2), round(p.area, 2)) for p in parts if not p.intersects(last)]
            past = now.difference(last.buffer(.02)); d = max((shapely.distance(shapely.Point(q), last) for g in getattr(past, 'geoms', [past]) if not g.is_empty for q in g.exterior.coords), default=0); reach.append((round(float(d), 2), round(float(y), 2)))
        last = now
    return dict(layer_mm=step, bed_contact_mm2=round(unary_union(cut(m, 1, lo + .05)).area, 1), islands=islands, longest_reach_mm=max(reach)[0], at_height_mm=round(max(reach)[1] - lo, 2), reaches_over_quarter_mm=[r for r in reach if r[0] > .25])


def retention():
    """Pull at which the collar has moved out far enough for the cord to slip past. An estimate for planning a pull test."""
    m, u, P, S = F.model(); bundle = C.CORD + 2 * C.SKIRT; slot = C.NECK_IN - C.RIM; allow = bundle * (1 - ESCAPE['squash']) - slot; run = 2 * (C.W + C.H) - 4 * C.FLOOR_IN * 2 - (8 - 2 * np.pi) * (C.R - C.FLOOR_IN)
    out = dict(cord_bundle_mm=bundle, slot_mm=round(slot, 2), allowed_movement_mm=round(allow, 2), groove_length_mm=round(run, 1))
    for y, e in F.E.items():
        k = float(F.hold(u, P, S, e * ESCAPE['softer'], .1).max()); w = allow / k * .1; out[y] = dict(moves_mm_at_0p1_N_per_mm=round(k, 2), pull_N=[round(w * run / q, 1) for q in reversed(ESCAPE['wedge'])])
    return out


def passing():
    """How far each closed loop would have to stretch to pass the powered hand. Lengths only, no fabric or force."""
    per = lambda i: 2 * (C.W + C.H) - 8 * i - (8 - 2 * np.pi) * (C.R - i); d = C.CORD + 2 * C.SKIRT
    loops = dict(old_ring=per(2.5), cord=.95 * per(C.FLOOR_IN - d / 2), skirt=.95 * per(C.NECK_IN - C.SKIRT / 2), seam_hem=171.5, pearl_lip=per(0))         # Seam hem: least inside girth, neutral
    return dict(loop_mm=LOOP, note='Closed loops. None of them can be expected to pass. For Pearl no way on has been designed', closed={n: dict(mm=round(v, 1), **{f'stretch_{k}': round(b / v - 1, 3) for k, b in LOOP.items()}) for n, v in loops.items()})


def run(cache):
    parts = mechanism(cache); k = F.mesh(C.cord(), .03); fixed = {n: (v, f) for n, (l, v, f) in parts.items() if not (n.startswith('palm_cuff') and n.endswith('screw'))}; fixed['cord'] = (k.vertices, k.faces)
    w = fit.Solids(fixed); s, _ = fit.slide(w); s['least_mm'], s['nearest'], s['at_offset_mm'] = min((d, n, x) for x, d, n in s['rows']); tight = fit.slide(w, .27)[0]
    return dict(mechanism_parts=len(parts), near_parts=len(w.b) - 1, solids=solids(cache), covers={k: {p: worn(k, cache, p) for p in POSES} for k in COVER}, slide=s, too_little_force_hits=bool(min(r[1] for r in tight['rows']) == 0), close=fit.close(w), poses=fit.poses({n: q for n, q in parts.items() if q[0] != 'palm'}), print=layers(C.collar()), retention=retention(), passing=passing())


def failures(q):
    g = q['solids']; bad = []
    if not g['valid'] or g['overlap_mm3'] or any(g['must_be_clear_mm3'].values()): bad.append('overlap')
    if g['seam_knit_mm3']['collar'] > g['seam_knit_mm3']['closed_ring'] + .01: bad.append('presses the knit more than the closed ring')
    if set(q['covers']) != set(COVER) or any(set(v) != set(POSES) for v in q['covers'].values()): bad.append('a glove or pose is missing')
    for k, v in q['covers'].items():
        for p, r in v.items():
            if not r['valid'] or r['solids'] != 1: bad.append(f'{k} {p}: not one valid body')
            if r['collar_mm3'] or any(r['screws_mm3']) or r.get('lip_in_palm_mm3'): bad.append(f'{k} {p}: overlap')
            if min(r['screw_air_mm']) < SCREW_AIR: bad.append(f'{k} {p}: too near a cuff screw')
            if k == 'pearl' and not r['lip_mm3'] > 100: bad.append(f'{k} {p}: the wrist lip is missing')
    if q['mechanism_parts'] != 412: bad.append('not the 412-part mechanism')
    if q['slide']['least_mm'] <= 0 or q['slide']['peak_strain'] > .015: bad.append('does not slide on')
    if any(x['push_out_N'] is None for x in q['close']): bad.append('does not close')
    if not q['too_little_force_hits']: bad.append('the slide check cannot fail')
    if min(v[0] for v in q['poses'].values() if v[0] is not None) < 1: bad.append('near a moving part')
    if q['print']['islands'] or q['print']['longest_reach_mm'] > .5: bad.append('needs support')
    return bad


def main():
    a = argparse.ArgumentParser(); a.add_argument('--cache', type=Path, required=True); a.add_argument('--out', type=Path); a.add_argument('--solve', nargs=2, metavar=('GLOVE', 'POSE'), help='only build one glove into the cache, for example pearl rest'); o = a.parse_args()
    if o.solve: cover(o.solve[0], o.cache, o.solve[1]); print(*o.solve, 'ready'); return
    if not o.out: a.error('--out is needed')
    q = run(o.cache); bad = failures(q); r = dict(schema='cuff_release.check.v2', status='CAD and arithmetic only. Not printed, worn or pulled.', sources=digest(SOURCES), failures=bad, **q)
    o.out.parent.mkdir(parents=True, exist_ok=True); o.out.write_text(json.dumps(r, indent=1, default=float) + '\n'); print(o.out, 'PASS' if not bad else bad); raise SystemExit(bool(bad))


if __name__ == '__main__': main()
