"""Write the cover for one pose, on its own and on the 399-part hand.

    python -m contour.glove.export <399-part pose.glb> <pose> <out dir> [--h 0.45]
"""
from __future__ import annotations
import argparse, hashlib, json
from pathlib import Path
import numpy as np
import manifold3d as m3
from contour.glove import cover, glb

SHELL = 'contour_cover_shell'


def weld(v, f):
    """Drop sliver facets under 0.002 mm so the float32 metres stored in the file stay closed and non-degenerate."""
    s = cover.solid(v, f).simplify(2e-3)
    if s.status() != m3.Error.NoError: raise ValueError(s.status())
    return cover.mesh(cover.largest(s))


def stl(path, v, f):
    t = v[f].astype('<f4'); n = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]); n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-20); r = np.zeros(len(f), np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])); r['n'], r['v'] = n, t
    Path(path).write_bytes(b'contour cover, mm'.ljust(80)+np.uint32(len(f)).tobytes()+r.tobytes())


def main(hand, pose, out, h):
    out = Path(out); (out/'glb').mkdir(parents=True, exist_ok=True); (out/'stl').mkdir(exist_ok=True); c = cover.build(pose, h, inner_h=1.3*h)
    nodes = [(SHELL, *weld(*c['shell']), glb.KNIT)]+[(f'contour_nail_{d}', *weld(*m), glb.SATIN) for d, m in c['nails'].items()]
    j, b = glb.add(*glb.empty(), nodes); a = out/'glb'/f'contour_glove_{pose}_cover_only.glb'; glb.write(a, j, b)
    j, b = glb.read(hand); n0 = len(j['nodes']); names = {n['name'] for n in j['nodes']}; assert not names & {n[0] for n in nodes}
    j, b = glb.add(j, b, nodes); d = out/'glb'/f'contour_glove_{pose}_combined.glb'; glb.write(d, j, b)
    for n, v, f, _ in nodes: stl(out/'stl'/f'{n}_{pose}.stl', v, f)
    sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
    r = dict(schema='contour.glove.registration.v1', pose=pose, frame='glTF Y-up metres; Contour mm: X = 1000x, Y = -1000z, Z = 1000y; identity node transforms, no extra placement', hand=dict(file=Path(hand).name, sha256=sha(hand), nodes=n0), mesh_pitch_mm=h,
        files={p.name: sha(p) for p in (a, d)}, added_nodes=[dict(name=n, vertices=len(v), triangles=len(f), material=m['name'], bounds_mm=[v.min(0).round(3).tolist(), v.max(0).round(3).tolist()]) for n, v, f, m in nodes], genus=c['genus'], volume_mm3=round(c['volume'], 1))
    (out/f'registration_{pose}.json').write_text(json.dumps(r, indent=1)+'\n'); print(pose, 'genus', c['genus'], [(n['name'], n['triangles']) for n in r['added_nodes']])


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('hand'); p.add_argument('pose'); p.add_argument('out'); p.add_argument('--h', type=float, default=.45); a = p.parse_args(); main(a.hand, a.pose, a.out, a.h)
