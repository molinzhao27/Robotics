"""Thumb opposition study: collision-screened fingertip pinches for several CMC drops.

Tips are 8.5 mm soft spheres. alpha = angle between contact direction and the pad
centre (45 deg between palmar and distal). Tip-to-tip hard pair is excluded because
the reviewer tip block is square; every other hard pair must clear 0.4 mm.
"""

import cadquery as cq
import numpy as np
from scipy.optimize import least_squares

import clash
import hand as h

R = 8.5


def palm():
    p = h.IN["palm_proxy"]
    b = clash.box((-p["half_x"], p["half_x"]), p["y"], p["z"])
    x, y, _ = h.IN["thumb"]["opposition"]
    c = cq.Workplane("XY", origin=(x, y, -60)).circle(p["thumb_pocket_r"])\
        .extrude(60 + p["thumb_pocket_z"])
    return b.cut(c).val()


def sphere(link, length):
    c = (link @ [0, length - R, 0, 1])[:3]
    n = link[:3, :3] @ np.array([0, 1, -1]) / np.sqrt(2)
    return c, n


def seg(p, q, a, b, n=7):
    t = np.linspace(0, 1, n)[:, None]
    A, B = p + t * (q - p), a + t * (b - a)
    return np.linalg.norm(A[:, None] - B[None], axis=2).min()


def points(L, S, tip):
    return [S[0][:3, 3], *(s[:3, 3] for s in S[1:]), tip]


def solve(args):
    f, z, n = args
    th = {"cmc_offset": [0, 24, z]}
    rng = np.random.default_rng(7)
    lf, lt = h.limits(f), h.limits("thumb")
    lo, hi = np.r_[lf[:, 0], lt[:, 0]], np.r_[lf[:, 1], lt[:, 1]]
    # Neighbours stay near zero spread, so only the outer fingers may splay away.
    lo[0], hi[0] = {"index": (-18, .3), "little": (-.3, 18)}.get(f, (-.3, .3))
    mid = np.array([0, 50, 45, 25, 35, 20, 30, 25])

    def geo(q):
        a, b = h.chain(f, q[:4]), h.chain("thumb", q[4:], th)
        ca, na = sphere(a[1][3], h.lengths(f)[2])
        cb, nb = sphere(b[1][3], h.lengths("thumb")[2])
        d = cb - ca
        u = d / (np.linalg.norm(d) + 1e-9)
        ang = [np.degrees(np.arccos(np.clip(v, -1, 1))) for v in (u @ na, -u @ nb)]
        return a, b, ca, cb, np.linalg.norm(d), ang

    def res(q):
        a, b, ca, cb, d, ang = geo(q)
        pa, pb = points(a[1], a[0], a[2]), points(b[1], b[0], b[2])
        soft = [max(0, 25 - seg(pa[i], pa[i + 1], pb[j], pb[j + 1]))
                for i in range(1, 4) for j in range(1, 4) if (i, j) != (3, 3)]
        return np.r_[3 * (d - 2 * R), np.array(ang) / 20, np.array(soft) / 3, (q - mid) / 60]

    P, sols, found = palm(), [], []
    for _ in range(n):
        s = least_squares(res, np.clip(mid + rng.normal(0, 25, 8), lo + 1e-3, hi - 1e-3),
                          bounds=(lo, hi), max_nfev=60)
        sols.append(s)
    for s in sorted(sols, key=lambda s: s.cost)[:7]:
        q = s.x
        *_, d, ang = geo(q)
        if abs(d - 2 * R) > .5:
            continue
        p = {k: np.array([0, 15, 20, 10.]) for k in h.FINGERS}
        p[f], p["thumb"] = q[:4], q[4:]
        c = [x for x in clash.check(p, th) if x[0] < .4 and x[2:] != (f + "_R3", "thumb_R3")]
        pc = min(clash.distance(o[3], P) for o in clash.solids("thumb", q[4:], th)[2:])
        found.append(dict(alpha=np.round(ang, 0).tolist(), q=np.round(q).astype(int).tolist(),
                          clashes=[list(x) for x in c[:3]], palm=round(pc, 2)))
    found.sort(key=lambda r: (len(r["clashes"]) + (r["palm"] < .4), max(r["alpha"])))
    return f, z, found[:1]


def run(zs=(-23, -19, -15), n=14):
    return [solve((f, z, n)) for z in zs for f in h.FINGERS]


if __name__ == "__main__":
    for r in run():
        print(*r)
