# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "scipy", "scikit-image"]
# ///
"""Outer sizes read back from the finished surface, not from the inputs.

uv run measure.py            both tiers, open pose, writes measured.json.
Little finger first bone is read at 72 %, clear of the web
"""
import json
import numpy as np
from shell import HERE, Hand


def edge(h, o, d, far=34.):
    """First exit along a ray, bisected."""
    t = np.arange(0, far, .25); e = h.eval(o + t[:, None] * d); i = int(np.argmax(e > 0))
    if not (e > 0).any(): return np.nan
    a, b = t[max(i - 1, 0)], t[i]
    for _ in range(12):
        m = (a + b) / 2
        a, b = (a, m) if h.eval((o + m * d)[None])[0] > 0 else (m, b)
    return b


out = {}
for tier in ("slim", "reference"):
    h = Hand("open", tier); R = out[tier] = {}
    for n in ("index", "middle", "ring", "little", "thumb"):
        d = h.d[n]; a, b, e = np.cumsum(d.L); row = {}
        S = {"first bone": (.72 if n == "little" else .5) * a, "PIP": a, "second bone": (a + b) / 2, "DIP": b, "pad": b + .6 * (e - b), "85 % of tip": b + .85 * (e - b)}
        for k, s in S.items():
            t = d.point(s + .3) - d.point(s - .3); t /= np.linalg.norm(t); up = np.cross(d.X, t); o = d.point(s)
            row[k] = [round(float(edge(h, o, x) + edge(h, o, -x)), 1) for x in (d.X, up)]
        R[n] = row
        R[n]["length / width"] = round(float(d.total / np.mean([row[k][0] for k in ("first bone", "PIP", "second bone", "DIP")])), 2)
    z = Hand("zero", tier); a, b = z.d["index"].root, z.d["little"].root      # contract datum: zero pose, knuckle axes
    R["knuckle breadth, zero pose"] = round(float(b[0] - a[0] + edge(z, b, np.array([1., 0, 0])) + edge(z, a, np.array([-1., 0, 0]))), 1)
    a, b = h.d["index"].root, h.d["little"].root
    R["knuckle breadth, fanned"] = round(float(b[0] - a[0] + edge(h, b, np.array([1., 0, 0])) + edge(h, a, np.array([-1., 0, 0]))), 1)
    R["crease"] = [round(float(edge(h, np.array([0, 0., 0]), x, 60) + edge(h, np.array([0, 0., 0]), -x, 60)), 1) for x in (np.array([1., 0, 0]), np.array([0, 0, 1.]))]
    R["palm depth at y 60"] = round(float(edge(h, np.array([5., 60, 0]), np.array([0, 0, 1.])) + edge(h, np.array([5., 60, 0]), np.array([0, 0, -1.]))), 1)
    P = np.array(np.meshgrid([h.d["middle"].point(h.d["middle"].total)[0]], np.arange(190, 202, .05), np.arange(-20, 6, .5))).reshape(3, -1).T
    R["wrist to middle tip"] = round(float(P[h.eval(P) < 0][:, 1].max()), 1)
(HERE / "measured.json").write_text(json.dumps(out, indent=1) + "\n")
for t, R in out.items():
    print(t); [print("  ", k.ljust(20), v) for k, v in R.items()]
