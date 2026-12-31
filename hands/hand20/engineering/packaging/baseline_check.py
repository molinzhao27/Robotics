"""Hard clearance of the real baseline CAD between parts that move relative to
each other. Uses the published solids directly, never the boxes in clash.py.

python baseline_check.py ../.. --jobs 2   named poses, pinches, limits; writes baseline.json
python baseline_check.py ../.. --only fist --only little_corner

Consecutive links are swept joint by joint, all other link pairs are tested in each
sample. Same-link pairs are assembly contacts and are not judged here. Nominal
wires are listed separately and covers are not included. Static samples only: no motion between them, tolerance, bend or load.
"""
import argparse
import hashlib
import json
import os
import sys
import time
from multiprocessing import get_context
from pathlib import Path

for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS",
          "TBB_NUM_THREADS", "VTK_SMP_MAX_THREADS"):
    os.environ[v] = "1"

import numpy as np                                             # noqa: E402
from OCP.Bnd import Bnd_Box                                    # noqa: E402
from OCP.BRepBndLib import BRepBndLib                          # noqa: E402
from OCP.BRepExtrema import BRepExtrema_DistShapeShape         # noqa: E402
from OCP.OSD import OSD_Parallel, OSD_ThreadPool               # noqa: E402

import hand as h                                               # noqa: E402

OSD_Parallel.SetUseOcctThreads_s(True)
OSD_ThreadPool.DefaultPool_s(1).SetNbDefaultThreadsToLaunch(1)     # one core per process
RIGID, NEAR = 0.4, 1.6
PINCH = {"index": ([0, 18, 49, 76], [33, 11, 0, 0]), "middle": ([0, 22, 55, 77], [48, 13, 0, 0]),
         "ring": ([0, 22, 55, 80], [64, 11, 0, 0]), "little": ([18, 29, 57, 69], [85, 9, 9, 0])}


def cases(sk):
    out = {n: dict(sk.pose(n)) for n in sk.CONFIG["poses"]}

    def q(**k):
        return {f"{d}_{s}": float(v) for d, a in k.items() for s, v in zip(h.SUFFIX[d], a)}
    for f, (a, b) in PINCH.items():
        out["pinch_" + f] = q(**{**{d: [0, 15, 20, 10] for d in h.FINGERS}, f: a, "thumb": b})
    fl, tl = sk.CONFIG["finger_limits"], sk.CONFIG["thumb_limits"]
    top = [fl[s][1] for s in ("mcp", "pip", "dip")]
    away = dict(thumb=[-20, 0, 0, 0])
    # All bends at their limit together, then one bend at a time.
    out["all_fingers_corner"] = q(**{d: [0, *top] for d in h.FINGERS}, **away)
    for i, s in enumerate(("mcp", "pip", "dip")):
        out[f"all_{s}_max"] = q(**{d: [0] + [top[i] if k == i else 0 for k in range(3)]
                                   for d in h.FINGERS}, **away)
    out["all_mcp_min"] = q(**{d: [0, fl["mcp"][0], 0, 0] for d in h.FINGERS}, **away)
    # Straight neighbours closing by the total angle in the name.
    for t in (0.4, 0.8, 1.6, 2.0, 2.4):
        for a, b in zip(h.FINGERS, h.FINGERS[1:]):
            out[f"close_{a}_{b}_{t}"] = q(**{a: [t / 2, 0, 0, 0], b: [-t / 2, 0, 0, 0]})
    # Thumb alone, fingers open: corners of its own range against palm and bases.
    for o in (tl["opposition"][0], 0, 30, 60, tl["opposition"][1]):
        for c in tl["cmc"]:
            out[f"thumb_{o}_{c}"] = q(thumb=[o, c, 0, 0])
            out[f"thumb_{o}_{c}_bent"] = q(thumb=[o, c, tl["mcp"][1], tl["ip"][1]])
    return out


def bounds(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape.wrapped, b, False)
    return b.Get()


def apart(A, B, M):
    """Lower bound on distance: box A against box B carried into A's frame by M."""
    corners = np.array([[B[i], B[j], B[k]] for i in (0, 3) for j in (1, 4) for k in (2, 5)])
    c = corners @ M[:3, :3].T + M[:3, 3]
    return max((A[:3] - c.max(0)).max(), (c.min(0) - A[3:]).max())


def touches(pairs, moving, fixed, D):
    """First pair closer than RIGID in this pose, or None."""
    for j in moving:
        for i in fixed:
            m = pairs.measure(i, j, D)
            if m and m[0] < RIGID:
                return [m[3], m[2]]
    return None


def coupled_fingers(parts, sk, pairs, log):
    """Largest PIP angle, 2.5 deg steps, that keeps the middle and distal links 0.4 clear
    of the spread motor, spread yoke, base seat and frame at every sampled DIP (10 deg
    steps) and spread (both limits and zero)."""
    fl, out = sk.CONFIG["finger_limits"], {}
    for f in h.FINGERS:
        fixed = [i for i, p in enumerate(parts) if p.name == "palm_frame" or p.link == f"{f}_spread"
                 or f"{f}_spread" in p.name and p.link == "palm"]
        move = [i for i, p in enumerate(parts) if p.link in (f"{f}_pip", f"{f}_dip")]

        def blocked(mcp, pip):
            for dip in np.arange(fl["dip"][1], -1, -10):
                for spread in (0, *fl["spread"]):
                    hit = touches(pairs, move, fixed, sk.delta({
                        f"{f}_spread": spread, f"{f}_mcp": mcp, f"{f}_pip": pip, f"{f}_dip": float(dip)}))
                    if hit:
                        return [int(dip), int(spread), *hit]
        out[f] = {}
        for mcp in np.arange(60., 96., 5.):
            pip, why = float(fl["pip"][1]), None
            while (hit := blocked(mcp, pip)) and pip > 60:
                pip, why = pip - 2.5, hit
            out[f][f"mcp_{mcp:.0f}"] = dict(max_pip=pip, blocker_dip_spread_parts=why)
        log("coupled", f, json.dumps(out[f]), flush=True)
    return out


def coupled_thumb(parts, sk, pairs, log):
    """Smallest CMC angle, 2.5 deg steps, that keeps the whole thumb beyond CMC 0.4 clear of
    the palm and four open fingers, for every sampled MCP and IP bend."""
    tl, out = sk.CONFIG["thumb_limits"], {}
    fixed = [i for i, p in enumerate(parts) if not p.link.startswith("thumb_")]
    move = [i for i, p in enumerate(parts) if p.link in ("thumb_cmc", "thumb_mcp", "thumb_ip")]
    for o in (0., 15., 30., 45., 60., 75., 85.):
        def blocked(c):
            for m in (0., 25., 50., 75.):
                for ip in (0., 40., 80.):
                    hit = touches(pairs, move, fixed, sk.delta(dict(
                        thumb_opposition=o, thumb_cmc=c, thumb_mcp=m, thumb_ip=ip)))
                    if hit:
                        return [int(m), int(ip), *hit]
        c, why = float(tl["cmc"][0]), None
        while (hit := blocked(c)) and c < tl["cmc"][1]:
            c, why = c + 2.5, hit
        out[f"opposition_{o:.0f}"] = dict(min_cmc=c, blocker_mcp_ip_parts=why)
    log("coupled thumb", json.dumps(out), flush=True)
    return out


def wire(p):
    return p.group == "electronics" and p.name.startswith(("loom_", "tap_", "wrist_loom"))


def load(root):
    sys.path.insert(0, str(root))
    from handcad import assembly, skeleton as sk
    # Rigid parts first, then the nominal wire envelopes.
    parts = sorted(assembly.collect(), key=wire)
    digest = hashlib.sha256()
    cad = [f for f in Path(root, "handcad").glob("*.py") if not f.name.startswith("organic")]   # skins only
    for f in sorted([*cad, Path(root, "config/skeleton.json")]):
        digest.update(f.name.encode() + f.read_bytes())
    return parts, sum(map(wire, parts)), sk, digest.hexdigest()


class Pairs:
    """Exact distances with box rejection and reuse of unchanged relative poses."""

    def __init__(self, parts):
        self.parts, self.cache = parts, {}
        self.box = [np.array(bounds(p.shape)) for p in parts]

    def measure(self, i, j, D):
        from handcad.core import place
        a, b = self.parts[i], self.parts[j]
        rel = np.linalg.inv(D[a.link]) @ D[b.link]
        key = i, j, (np.round(rel, 9) + 0.).tobytes()
        if key not in self.cache:
            A, B = self.box[i], self.box[j]
            if max(apart(A, B, rel), apart(B, A, np.linalg.inv(rel))) > NEAR:
                self.cache[key] = None
            else:
                S = place(b.shape, rel)
                query = BRepExtrema_DistShapeShape(a.shape.wrapped, S.wrapped)
                if not query.IsDone():
                    raise RuntimeError(f"no distance for {a.name} / {b.name}")
                d = query.Value()
                self.cache[key] = d, a.shape.intersect(S).Volume() if d < 1e-5 else 0.0
        hit = self.cache[key]
        return None if hit is None else [round(hit[0], 3), round(hit[1], 3), a.name, b.name]


def summary(rows, n=3):
    rows = sorted((r for r in rows if r and r[0] < NEAR), key=lambda r: (-r[1], r[0]))
    return dict(overlaps=[r for r in rows if r[1] > 1e-3], under_0p4=sum(r[0] < RIGID for r in rows),
                closest=rows[:n])


def hinges(parts, sk, pairs, log):
    """Each joint alone at five angles across its range, against its parent link."""
    out = {}
    for joint in sk.joints():
        own = [i for i, p in enumerate(parts) if p.link == joint.name]
        base = [i for i, p in enumerate(parts) if p.link == joint.parent]
        rows, rim = [], []
        for a in np.linspace(*joint.limits, 5):
            D = sk.delta({joint.name: float(a)})
            for i in base:
                for j in own:
                    m = pairs.measure(i, j, D)
                    # The motor's fixed rim beside its own output stack runs by design.
                    fixed = m and m[2] in (f"drive_{joint.name}_stator", f"drive_{joint.name}_contacts")
                    turning = m and (m[3] == f"drive_{joint.name}_rotor"
                                     or m[3].startswith(f"{joint.name}_rotor_"))
                    (rim if fixed and turning else rows).append(m)
        out[joint.name] = {**summary(rows), "own_rim_min": min(m[0] for m in rim if m)}
        log("hinge", joint.name, json.dumps(out[joint.name]), flush=True)
    return out


def run(root, only=(), shard=(0, 1), log=print):
    everything, wires, sk, digest = load(root)
    pairs, report = Pairs(everything), {}
    parts = everything[:len(everything) - wires]
    parent = {j.name: j.parent for j in sk.joints()}
    digit = [p.link.split("_")[0] for p in everything]
    todo = []
    for i, a in enumerate(parts):
        for j in range(i + 1, len(parts)):
            b = parts[j]
            if a.link != b.link and parent.get(a.link) != b.link and parent.get(b.link) != a.link:
                where = "own_digit" if digit[i] == digit[j] else \
                    "palm" if "palm" in (digit[i], digit[j]) else "between_digits"
                soft = a.name.endswith("_grip") or b.name.endswith("_grip")
                todo.append((i, j, "soft_grip" if soft else where))
        # Nominal wires, only against another moving digit. Real wires will shift.
        for j in range(len(parts), len(everything)):
            if len({digit[i], digit[j], "palm"}) == 3:
                todo.append((i, j, "wires"))
    chosen = [c for c in cases(sk).items() if not only or any(o in c[0] for o in only)]
    for name, q in chosen[shard[0]::shard[1]]:
        t0, D = time.time(), sk.delta(q)
        rows = {"between_digits": [], "palm": [], "own_digit": [], "soft_grip": [], "wires": []}
        for i, j, where in todo:
            rows[where].append(pairs.measure(i, j, D))
        report[name] = {k: summary(v) for k, v in rows.items()}
        log(f"{name} {time.time() - t0:.0f}s", json.dumps(report[name]), flush=True)
    out = dict(source_sha256=digest, parts=len(everything), wire_parts=wires,
               rigid_target_mm=RIGID, samples=report)
    if not only and shard[0] == shard[1] - 1:
        out["hinges"] = hinges(parts, sk, pairs, log)
        out["coupled_thumb"] = coupled_thumb(parts, sk, pairs, log)
    if not only and shard[0] == 0:
        out["coupled_fingers"] = coupled_fingers(parts, sk, pairs, log)
    return out


def hard_overlaps(out):
    found = [n for n, s in out["samples"].items()
             if any(s[k]["overlaps"] for k in ("between_digits", "palm", "own_digit"))]
    return found + [n for n, s in out.get("hinges", {}).items() if s["overlaps"]]


def _shard(job):
    root, i, n = job
    return run(root, shard=(i, n))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("root", type=Path)
    ap.add_argument("--only", action="append", default=[], help="Print matching samples, write nothing.")
    ap.add_argument("--jobs", type=int, choices=(1, 2), default=1)
    a = ap.parse_args()
    if a.only or a.jobs == 1:
        out = run(a.root, a.only)
    else:
        with get_context("spawn").Pool(a.jobs) as pool:
            out, *rest = pool.map(_shard, [(a.root, i, a.jobs) for i in range(a.jobs)], chunksize=1)
        for r in rest:
            if r["source_sha256"] != out["source_sha256"]:
                sys.exit("CAD source changed during the run")
            out["samples"].update(r.pop("samples"))
            out.update(r)
        out["samples"] = dict(sorted(out["samples"].items()))
    if not a.only:
        h.HERE.joinpath("baseline.json").write_text(json.dumps(out, indent=1) + "\n")
    print(out["source_sha256"][:12], out["parts"], "parts, overlapping:",
          hard_overlaps(out) or "none")
