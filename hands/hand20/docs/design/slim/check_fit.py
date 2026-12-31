# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "scipy", "scikit-image"]
# ///
"""Distance from each bare J1506 stack to the concept skin. Honest, not a CAD check.

uv run check_fit.py [pose] [tier]. Envelopes from slim-contract s0.1: barrel, seat
flats, wire tail and metal root on the drive axis. Positive means inside.
"""
import sys
import numpy as np
from shell import CFG, RZ, Hand

pose = sys.argv[1] if len(sys.argv) > 1 else "open"
tier = sys.argv[2] if len(sys.argv) > 2 else "slim"
h = Hand(pose, tier); a = np.linspace(0, 2 * np.pi, 48, endpoint=False)
ring = lambda x, r: np.stack([np.full_like(a, x), r * np.cos(a), r * np.sin(a)], 1)
q = 8.9 / np.maximum(np.maximum(abs(np.cos(a)), abs(np.sin(a))), 8.9 / 11.2)
seat = lambda x: np.stack([np.full_like(a, x), q * np.cos(a), q * np.sin(a)], 1)
stack = {"barrel": np.vstack([ring(-9.55, 8), ring(9.55, 8)]), "seat": np.vstack([seat(-1.75), seat(.75)]),
         "tail": ring(-11.25, 6), "root": ring(11.2, 6.6)}


def frame(x, y, o): return np.stack([x, y, np.cross(x, y)]), o


F = {}
for n in ("index", "middle", "ring", "little"):
    d = h.d[n]; X = d.X
    for j, s in (("mcp", 0.), ("pip", d.L[0]), ("dip", d.L[0] + d.L[1])):
        t = d.point(s + .4) - d.point(s - .4); F[f"{n}_{j}"] = frame(X, t / np.linalg.norm(t), d.point(s))
    R = RZ(-CFG["tiers"][tier]["digits"][n]["fan"])
    F[f"{n}_spread"] = frame(np.array([0, 0, 1.]), R[:, 1], d.pivot)
print("pose", pose, tier, "| skin clearance in mm, minimum over each solid")
low = []
for k, (R, o) in F.items():
    c = {m: float(-h.eval(p @ R + o).max()) for m, p in stack.items()}; low.append((min(c.values()), k))
    print(k.ljust(14), "  ".join(f"{m} {v:5.2f}" for m, v in c.items()))
print("tightest", [(k, round(v, 2)) for v, k in sorted(low)[:5]])
