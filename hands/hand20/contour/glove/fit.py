"""Find the softest digit sections that clear the real hardware, then freeze them in config/shape.json.

Each digit has a handful of control stations. The least-squares cost asks for low curvature along the digit,
a soft section exponent and a close fit; hinge terms keep every hard sample `margin` inside the surface.
    python -m contour.glove.fit <neutral.glb> [more poses .glb] [index|middle|ring|little|thumb|palm ...]
"""
from __future__ import annotations
import contextlib, io, json, os, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from contour.layout import frames as fr
from contour.glove import field as fd, hardware as hw, sections as sc

KEYS = ('x0', 'w', 'zm', 'h', 'nd', 'np', 'beta')
SPEC = {   # plan half-widths at sections.PLAN_Y, side limits (-X wire, +X gear) set by the 21.5 mm knuckle pitch
 'index':  dict(plan=[9.98, 9.84, 9.45, 8.80, 8.10, 7.08, 5.74, 3.67], cap=(10.75, 10.05), lean=-.4),
 'middle': dict(plan=[10.02, 9.90, 9.55, 8.98, 8.30, 7.28, 5.92, 3.79], cap=(10.75, 10.05), lean=0.),
 'ring':   dict(plan=[9.98, 9.82, 9.40, 8.70, 8.00, 6.98, 5.65, 3.61], cap=(10.75, 10.05), lean=.4),
 'little': dict(plan=[9.42, 9.24, 8.88, 8.18, 7.54, 6.80, 5.58, 3.52], cap=(10.75, 10.05), lean=.27, hug=2.2, hug_end=.68, dip=(-.6, .7)),      # squarer over the DIP wheel, so the pad can be slim
 'thumb':  dict(plan=[12.1, 12.0, 11.8, 11.4, 10.85, 9.7, 7.9, 5.0], cap=(12.8, 14.2), lean=0., tip_x=1.7, z_scale=1.12)}
JOBS = int(os.environ.get('GLOVE_JOBS', 1))      # one worker unless asked; each digit is an independent single-thread fit
EDGE = 110.                                    # weight that keeps each side line of a finger straight
RELIEF_U = [0., .2, .38, .52, .64, .76, .88, 1.]


def cloud(d, P, I, names, F):
    """Hard samples of one digit in its straight canonical frame, thinned to section extremes."""
    keep = np.array([hw.group(n) == d or (d != 'thumb' and f'_{d}_' in f'_{n}_') for n in names])[I]
    a, b, L = fr.lengths(d); out = []
    M = np.linalg.inv(F[f'{d}_{"cmc" if d == "thumb" else "mcp"}']); p = (P[keep]@M[:3, :3].T+M[:3, 3])@fr.embed(d)[:3, :3]
    if d == 'thumb':
        t = sc.thumb_twist(p[:, 1]); c, s = np.cos(t), np.sin(t)
        p = np.stack([c*p[:, 0]-s*p[:, 2], p[:, 1], s*p[:, 0]+c*p[:, 2]], 1)
    lo = -9 if d == 'thumb' else -16
    p = p[(np.abs(p[:, 0]) < 14) & (np.abs(p[:, 2]) < 17)]
    p = p[(p[:, 1] > lo) & (p[:, 1] < a+b+L+1)]
    ang = np.linspace(0, 2*np.pi, 48, endpoint=False); D = np.stack([np.cos(ang), np.sin(ang)], 1)
    for y in np.arange(lo, a+b+L+1, .5):
        q = p[np.abs(p[:, 1]-y) <= .3]
        if len(q): out.append(q[np.unique((q[:, [0, 2]]@D.T).argmax(0))])
    return np.concatenate(out)


def fit(d, P, I, names, F, margin=.66, tip_margin=.62):
    if d == 'thumb': margin, tip_margin = .85, .70
    a, b, L = fr.lengths(d); q = cloud(d, P, I, names, F); sp = SPEC[d]; dip = a+b; th = d == 'thumb'; rel = d in ('little', 'thumb')
    free = np.array([-28., -15, -5, 3, 12, 20, a, a+8, a+16, a+24, a+b-1, a+b+6] if th else [-34., -24, -14, -5, 3, a*.32, a*.62, a-3, a+4, a+b*.55]); m0 = len(free)
    s = np.concatenate([free, dip+np.array([17., 21.] if th else [0., 4., 8., 12.])]); n = len(s)
    um = np.clip((s-dip)/L, 0, 1); m, S = (sp.get('z_scale', 1.)*a for a in sc.panel_a(um)); H1 = S*np.sqrt(1-um); W1 = sc.plan(um, sp['plan'])*np.sqrt(1-um)
    e = np.array([2.45, 2.7, .7] if th else [2.15, 2.12, sp.get('hug', 1.4)]); he = .8 if th else sp.get('hug_end', .52); hug = e[2]*(1-sc.smoother(um/he))
    lead = np.interp(s, [0, a, dip], [10.15, 10.15, W1[m0]] if not th else [11.9, 11.7, 11.7])
    dx, de = (0., .45) if th else sp.get('dip', (-.35, .45)); x1 = sp.get('tip_x', 0.)+dx*(1-sc.smoother(um/de)); x0 = np.full(n, -.33) if not th else np.interp(s, [0, a+8, dip], [.8, .8, 1.7])
    aim = np.stack([x0, lead, np.full(n, .5), np.interp(s, [0, a, dip], [10.9, 10.3, 9.6]) if not th else np.full(n, 11.6), np.full(n, 2.7), np.full(n, 2.7), np.zeros(n)])
    aim[:, m0:] = np.stack([x1, W1, m, H1, e[0]+hug, e[1]+hug, np.zeros(n)])[:, m0:]
    scale = np.array([.5, .4, .5, .6, .35, .35, .03])[:, None]; lo = np.array([-1.2, 8.5, -2, 9.3, 2.05, 2.05, 0])[:, None]; hi = np.array([2.4, 14, 3, 15.5, *((3.7, 3.7) if th else (3.4, 3.8)), .13])[:, None]
    nf = 7*m0; nr = 2*(len(RELIEF_U)-1) if rel else 0
    L0 = ((lo-aim[:, :m0])/scale).ravel(); H0 = ((hi-aim[:, :m0])/scale).ravel(); v0 = np.clip(np.zeros(nf), L0+1e-3, H0-1e-3)
    v0 = np.r_[v0, np.full(nr, .3)]; top = np.array([([.001]*7 if not th else [6.]*7), ([.001, .001, .3, .3, .3, .3, .3] if not th else [6.]*7)]).ravel() if rel else []; bd = (np.r_[L0, np.zeros(nr)], np.r_[H0, top]); v0 = np.minimum(v0, bd[1]*.999)
    ang = np.linspace(0, 2*np.pi, 8, endpoint=False); mg = np.where(q[:, 1] > dip-8, tip_margin, margin); mg = np.where(th, np.where((np.abs(q[:, 1]-a) < 12) | (np.abs(q[:, 1]-dip-5) < 6), 1.1, np.maximum(mg, .85)), mg)      # room for the yoke once the thumb bends
    base = dict(s=[round(float(v), 3) for v in s], join=[4., 20.] if th else [.5, 7.], plan=sp['plan'], tip_n=e.tolist(), hug_end=he, dip_x=dx, dip_end=de, lean=sp['lean'], tip_x=sp.get('tip_x', 0.), z_scale=sp.get('z_scale', 1.))
    ds = np.diff(s); du = np.diff(RELIEF_U)*L

    def cfg(v):
        K = aim.copy(); K[:, :m0] += v[:nf].reshape(7, m0)*scale; c = {**base, **{k: K[i].tolist() for i, k in enumerate(KEYS)}}
        if rel:
            r = v[nf:].reshape(2, -1); c['relief'] = {'fitted': {'u': RELIEF_U, 'palmar': r[0].tolist()+[0.], 'lateral': r[1].tolist()+[0.]}}; c['relief_default'] = 'fitted'
        return c, K

    def violation(c):
        """Worst G over in-plane and forward-leaning offsets, scaled so a miss near the closing tip counts in full."""
        s0, T = sc.table(d, {'digits': {d: c}}); out = []
        for dy, k in ((0., 1.), (.7, .7)):
            r = T[np.clip(np.rint((q[:, 1]+dy*mg-s0)/sc.STEP).astype(int), 0, len(T)-1)]; f = np.sqrt(np.clip(1-r[:, 7], .04, 1))
            out.append(np.max([sc.implicit(r, q[:, 0]+k*mg*np.cos(t), q[:, 2]+k*mg*np.sin(t)) for t in ang], 0)/f)
        return np.max(out, 0)

    ys = np.arange(dip-14, dip+L-.8, .6)

    def bumps(c):                                                                  # no heel in the pulp, no flare in plan
        s0, T = sc.table(d, {'digits': {d: c}}); r = T[np.rint((ys-s0)/sc.STEP).astype(int)]; q = np.sqrt(np.maximum(1-r[:, 7], 0))
        return np.r_[np.maximum(-np.diff(r[:, 2]-r[:, 3]*q, 2), 0)*60, np.maximum(np.diff(r[:, 1]*q, 2), 0)*40]

    def cost(v):
        c, K = cfg(v); slope = np.diff(K, axis=1)/ds; curv = np.diff(slope, axis=1)/(.5*(ds[1:]+ds[:-1])); wt = np.array([30, 45, 60, 70, 70, 70, 1500])[:, None]
        cw = np.maximum(K[1]-K[0]-sp['cap'][0], 0)*25, np.maximum(K[1]+K[0]-sp['cap'][1], 0)*25; J = K[:, :m0]; A = aim[:, :m0]
        R = [np.maximum(violation(c), 0)*170, (curv*wt).ravel(), np.r_[cw], (J[4:6]-2.3).ravel()*(.55 if th else .3), (J[1]-A[1])*1.2, (J[3]-A[3])*(.3 if th else 1.6), (J[2]-A[2])*.3, (J[0]-A[0])*1.2, J[6]*8]
        E = np.array([K[0]-K[1], K[0]+K[1], K[2]-K[3], K[2]+K[3]]); R.append((np.diff(np.diff(E, axis=1)/ds, axis=1)/(.5*(ds[1:]+ds[:-1]))*np.array([[EDGE], [EDGE], [EDGE], [EDGE]])).ravel())
        if th: k = (free > -6) & (free < a+2); R += [(J[1]-J[3])[k]*2.5, (J[4:6, k]-2.1).ravel()*3., J[2, k]*1.5, (J[0, k]-.6)*1.]
        if rel:
            R.append(bumps(c)*(9. if th else 1.)); r = np.c_[v[nf:].reshape(2, -1), np.zeros(2)]; k = np.diff(np.diff(r, axis=1)/du, axis=1); R += [(r*np.array([[.5], [2. if th else .6]])).ravel(), (k*(22. if th else 5.)).ravel(), np.diff(r, axis=1).ravel()*.1, r[:, 0]*1.5]
        return np.concatenate(R)

    r = least_squares(cost, v0, bounds=bd, method='trf', max_nfev=50)
    c, K = cfg(r.x); g = violation(c); k = g.argmax(); np.set_printoptions(linewidth=170, suppress=True)
    print(d, len(q), 'cost %.1f' % r.cost, 'worst G %.3f at' % g[k], q[k].round(1), 'over', (g > .01).sum()); print(np.round(np.vstack([s, K]), 2))
    if rel: print(np.round(r.x[nf:].reshape(2, -1), 2)); o = np.argsort(-g)[:400:16]; print('tight', [(q[i].round(1).tolist(), round(float(g[i]), 3)) for i in o])
    rnd = lambda o: {k: rnd(v) for k, v in o.items()} if isinstance(o, dict) else [round(float(x), 4) for x in o] if isinstance(o, (list, np.ndarray)) else o
    return rnd(c)


PALM_S = np.array([-30., -14, 4, 24, 44, 60, 76, 106])


def palm_points(path, cfg, margin):
    """Hard samples near the palm in one pose that no digit already covers, with their fixed digit distances."""
    names, V, F, I = hw.load(Path(path)); P, J = hw.sample(V, F, I); pose = Path(path).stem.split('revision_')[-1]; b = fd.build(pose, cfg=cfg)
    ok = np.array(['thumb_ip' not in n and 'thumb_mcp' not in n for n in names])[J]; P = P[ok & (P[:, 1] < 92) & (P[:, 1] > -26.5) & (P[:, 2] > -34)]; D = np.empty((5, len(P)))
    for i in range(5): fd.digit(*b['digits'][i], np.ascontiguousarray(P), D[i])
    k = (D.min(0) > -margin) & (D.min(0) < 40); P, D = P[k], D[:, k]; o = np.argsort(-D.min(0), kind='stable'); P, D = P[o], D[:, o]; o = np.unique(np.floor(P/.8).astype(int), axis=0, return_index=True)[1]          # the most exposed sample of each cell
    P, D = P[o], D[:, o]
    return pose, np.ascontiguousarray(P), np.ascontiguousarray(D), np.linalg.inv(fr.frames(pose)['thumb_opposition'])


def fit_palm(paths, cfg, margin=.68):
    """Palm slab, web closing and thenar pad together, judged on the blended surface in every pose at once."""
    with ProcessPoolExecutor(JOBS) as ex: S = list(ex.map(palm_points, paths, [cfg]*len(paths), [margin]*len(paths)))
    s = PALM_S; n = len(s); k = cfg['blend']; ds = np.diff(s)
    aim = np.stack([np.interp(s, [-30, 0, 24, 45, 62, 106], [.2, .8, 2.8, 4.3, 4.6, 4.8]), np.interp(s, [-30, 0, 24, 45, 62, 106], [31.6, 34.2, 38.6, 41.8, 42.2, 42.]), np.full(n, .6), np.interp(s, [-30, 0, 44, 106], [19.4, 20.4, 19., 17.3]), *[np.interp(s, [-30, 4, 24, 60], [5., 5.4, 4., 3.4])]*2])      # squarer over the square palm lid
    scale = np.array([1., 1., .5, .8, .3, .3])[:, None]; lo = np.array([-4, 30, -2, 15, 2.2, 2.2])[:, None]; hi = np.array([9, 48, 4, 22, 6., 6.])[:, None]
    e0 = np.array([46., 101., 2.6, 0, 11.5, -5, 15, 27, 14.5]); es = np.array([4., 2., .3, 1., 1.5, 1., 1., 1.5, 1.]); el = np.array([36., 97, 2., -5, 2, -10, 12, 22, 12]); eh = np.array([64., 105, 3.6, 5, 18, 0, 20, 37, 19.])

    def unpack(v):
        K = aim+v[:6*n].reshape(6, n)*scale; e = e0+v[6*n:]*es
        return K, e, {**cfg, 'palm': {'s': s.tolist(), **{a: K[i].tolist() for i, a in enumerate(KEYS[:6])}}, 'web': {'close': [e[0], e[1]], 'power': e[2]}}

    def field(v):
        K, e, c = unpack(v); PT, arc = fd.palm_table(c); out = []
        for pose, P, D, M in S:
            V = np.empty((7, len(P))); V[:5] = D; fd.palm(PT, arc, P, V[5]); T = M.copy(); T[:3, 3] -= e[3:6]; fd.blob(T, np.ascontiguousarray(e[6:9]), 2.4, P, V[6])
            o = np.empty(len(P)); fd._join(V, k['finger'], k['palm'], k['thenar'], k['web'], k['heel'], k['air'], np.array(k['shift']), k['root'], P, o); out.append(o)
        return np.concatenate(out)

    def cost(v):
        K, e, _ = unpack(v); E = np.array([K[0]-K[1], K[0]+K[1], K[2]-K[3], K[2]+K[3], K[4]*9, K[5]*9]); curv = np.diff(np.diff(E, axis=1)/ds, axis=1)/(.5*(ds[1:]+ds[:-1]))
        bay = np.maximum(curv[:4, :-1]*np.array([[-1], [1], [-1], [1]]), 0)*[.12, .12, 1, 1, 1]          # past the wrist the outline bends one way only, even where the hard parts step in
        return np.concatenate([np.maximum(field(v)+margin, 0)*30, (curv*np.where(np.arange(n-2) < 2, 35., 90.)).ravel(), (bay*1500).ravel(), v[:6*n]*np.repeat([3.5, 5., .3, 1., .7, .7], n), v[6*n:]*.8])

    g = field(np.zeros(6*n+9)); near, at = [], 0                                  # samples far inside the first guess never bind
    for pose, P, D, M in S: k1 = g[at:at+len(P)] > -5.; at += len(P); near.append((pose, np.ascontiguousarray(P[k1]), np.ascontiguousarray(D[:, k1]), M))
    S = near; lo, hi = np.r_[((lo-aim)/scale).ravel(), (el-e0)/es], np.r_[((hi-aim)/scale).ravel(), (eh-e0)/es]
    r = least_squares(cost, np.clip(np.zeros(6*n+9), lo+1e-3, hi-1e-3), bounds=(lo, hi), max_nfev=16); K, e, c = unpack(r.x); g = field(r.x)+margin; P = np.concatenate([q[1] for q in S]); o = np.argsort(-g)[:400:40]
    print('palm', len(P), 'cost %.1f' % r.cost, 'short by', [(round(float(g[i]), 2), P[i].round(1).tolist()) for i in o]); print(np.round(np.vstack([s, K]), 2)); print(np.round(e, 2))
    cfg['palm'] = {a: np.round(b, 4).tolist() for a, b in c['palm'].items()}; cfg['web'] = {'close': np.round(e[:2], 3).tolist(), 'power': round(float(e[2]), 3)}
    cfg['thenar'] = {'centre': np.round(e[3:6], 3).tolist(), 'axes': np.round(e[6:9], 3).tolist(), 'n': 2.4, 'yaw': 0.}


def _one(job):
    d, *a = job; buf = io.StringIO()
    with contextlib.redirect_stdout(buf): c = fit(d, *a)
    return d, c, buf.getvalue()


def main(paths, digits):
    f = sc.HERE/'config'/'shape.json'; out = json.loads(f.read_text()) if f.exists() else {'schema': 'contour.glove.shape.v1', 'units': 'mm'}; todo = [d for d in digits if d != 'palm']
    if todo:
        names, V, F, I = hw.load(Path(paths[0])); P, J = hw.sample(V, F, I); fk = fr.frames()
        with ProcessPoolExecutor(JOBS) as ex:                        # digits are independent, one thread each
            for d, c, log in ex.map(_one, [(d, P, J, names, fk) for d in todo]): out.setdefault('digits', {})[d] = c; print(log)
    if 'palm' in digits: fit_palm(paths, out)                                     # covers what the digits leave out
    f.write_text(json.dumps(out, indent=1)+'\n')


if __name__ == '__main__': main([a for a in sys.argv[1:] if a.endswith('.glb')], [a for a in sys.argv[1:] if not a.endswith('.glb')] or (*fr.DIGITS, 'palm'))
