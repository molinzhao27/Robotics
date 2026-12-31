"""Little finger: how much of the joint range the crossover limit removes, and whether those poses were reachable at all."""
import json, sys
from pathlib import Path
import numpy as np, manifold3d as mf
import a1_digit as A1, route as R, params as C
ROOT = Path(__file__).resolve().parents[1]


def man(shape, tol=.05):
    """Watertight solid for exact min_gap. Weld the per-face OpenCascade mesh; fall back to a union of its solids."""
    out = []
    for sol in shape.Solids():
        v, f = sol.tessellate(tol, .3); v = np.array([p.toTuple() for p in v]); f = np.array(f)
        _, i, inv = np.unique(np.round(v, 4), axis=0, return_index=True, return_inverse=True); v, f = v[i], inv.ravel()[f]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
        out.append(mf.Manifold(mf.Mesh(v.astype(np.float32), f.astype(np.uint32))))
    m = out[0] if len(out) == 1 else mf.Manifold.batch_boolean(out, mf.OpType.Add)
    vol = shape.Volume()
    if abs(m.volume()/vol - 1) > .02: raise ValueError(f'mesh volume {m.volume():.1f} against CAD {vol:.1f}')
    return m


if __name__ == '__main__':
    P = {p.name: p for p in A1.build('little') if p.name in ('carrier', 'mcp_motor', 'distal', 'middle_body')}
    M = {k: man(p.shape) for k, p in P.items()}; print({k: (m.status().name, round(m.volume())) for k, m in M.items()})
    at = lambda m, T: m.transform(T[:3].astype(np.float32))
    lim = C.LITTLE_WHEEL_MAX; out = dict(limit_deg=lim, removed=0, hit=0, tested=0, rows=[])
    for m in np.arange(-5, 87.1, 4.6):
        for p in np.arange(0, 110.1, 5.5):
            for t in np.arange(0, 80.1, 5):
                q = (0, m, p, t); out['tested'] += 1
                if R.wheel_turn('little', q)[0] <= lim: continue
                out['removed'] += 1; F = A1.frames('little', q)
                g = min(at(M[a], F['carrier']).min_gap(at(M['distal'], F['distal']), 2.) for a in ('carrier', 'mcp_motor'))
                out['hit'] += g < .3; out['rows'].append([round(float(x), 1) for x in q[1:]] + [round(g, 2)])
    out['removed_pct'] = round(100*out['removed']/out['tested'], 1); print({k: v for k, v in out.items() if k != 'rows'})
    (ROOT/'results'/'little_corner.json').write_text(json.dumps(out))
