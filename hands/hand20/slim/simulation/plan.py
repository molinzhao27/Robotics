"""Solve pickups for one geometry, then keep only what the free simulation holds.

Statics first: put named pads on the object with inward normals that balance,
everything else clear. The grip command is the contact pose plus J'F/kp, so a
stated pad force sets the squeeze through the capped servos. Dynamics second:
`refine` perturbs that answer and scores it under setup error and low friction.

    python -m slim.simulation.plan --trial sphere --out .work/plan
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import json
from pathlib import Path
from time import monotonic

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares, lsq_linear

from simulation.model import xml
from .grasp import APPROACH, Dropped, Trial, check, compiled, load as load_trials, scene, shifted, simulate, stage_rotation
from .rig import MM, SERVO
from .score import score

REST = ((0, 9, 14, 6), (0, 9, 14, 6), (0, 9, 14, 6), (0, 9, 14, 6), (0, 0, 0, 0))
# Contacts map a link to (nominal share of the squeeze, wanted local normal, free half-angle deg).
# The thumb pad wraps from its sole onto the +X flank, so its whole rounded corner may carry.
SOLE, FLANK, CORNER = ((0., 0., -1.), 20.), ((-1., 0., 0.), 20.), ((.64, 0., -.77), 42.)
PLANS = {
    "sphere": dict(
        shape="sphere", size_mm=(20,), mass_g=32, stand_mm=95, across=True, digits=("index", "middle", "thumb"),
        contacts={"index_dip": (.5, *SOLE), "middle_dip": (.5, *SOLE), "thumb_ip": (1., *CORNER)}, squeeze_N=3.0,
        center=(-20, 114, -62), rows=((0, 30, 38, 25), (0, 30, 40, 28), REST[2], REST[3], (46, 15, 12, 8)), open_mm=dict(index_dip=10, middle_dip=10, thumb_ip=10)),
    "sphere_side": dict(
        shape="sphere", size_mm=(18,), mass_g=32, stand_mm=95, across=True, digits=("index", "thumb"),
        contacts={"index_dip": (1., *SOLE), "thumb_ip": (1., *CORNER)}, squeeze_N=2.5,
        center=(-42, 112, -66), rows=((-6, 30, 45, 30), REST[1], REST[2], REST[3], (38, 18, 15, 10)), open_mm=dict(index_dip=9, thumb_ip=9)),
    "lateral": dict(
        shape="box", size_mm=(5, 12, 45), mass_g=32, stand_mm=0, across=False, digits=("index", "thumb"),
        contacts={"index_pip": (.5, *FLANK), "index_dip": (.5, *FLANK), "thumb_ip": (1., *CORNER)}, squeeze_N=2.0,
        center=(-50, 118, -56), rows=((0, 65, 52, 24), (3, 54, 42, 30), (4, 55, 45, 32), (6, 53, 49, 34), (18, 18, 28, 4)),
        open_mm=dict(index_pip=3, index_dip=3, thumb_ip=9)),
    # A power wrap has more contacts than unknowns. Skip the statics and refine a hand-set wrap.
    "cylinder": dict(
        shape="cylinder", size_mm=(20, 72), mass_g=95, stand_mm=0, across=True,
        digits=("index", "middle", "ring", "little", "thumb"), center=(4, 95, -41),
        contacts=dict.fromkeys(("index_dip", "middle_dip", "ring_dip", "little_dip", "thumb_ip")),
        rows=((0, 44, 53, 50), (0, 48, 63, 48), (0, 41, 55, 55), (0, 22, 13, 53), (55, 25, 40, 20)),
        pre=((0, 4, 6, 3), (0, 4, 6, 3), (0, 4, 6, 3), (0, 4, 6, 3), (62, 38, 50, 20))),
}


class Statics:
    """Distances and contact normals in the arrived pose, without integrating."""

    def __init__(self, rig, inertials, trial, cad=None):
        self.rig, self.trial = rig, trial
        self.m = m = mj.MjModel.from_xml_string(xml(scene(rig, inertials, trial, cad=cad)))
        self.d = mj.MjData(m)
        self.R, self.obj = stage_rotation(trial), m.geom("object").id
        self.stage, self.palm = m.body("carriage").id, m.body("palm").id
        self.world = np.array(m.body("object").pos)
        self.q = np.array([m.joint(j).qposadr[0] for j in rig.sk.JOINTS])
        self.supports = [i for i in range(m.ngeom) if m.geom_bodyid[i] == 0]
        self.outer = []
        for i in range(m.ngeom):
            if m.geom_bodyid[i] and i != self.obj:
                hits = m.geom_contype[i] & m.geom_conaffinity[self.obj] or m.geom_contype[self.obj] & m.geom_conaffinity[i]
                if hits:
                    self.outer.append(i)
        self.ids = np.array(self.outer)
        self.link = {i: m.body(m.geom_bodyid[i]).name for i in self.outer}
        self.fromto = np.zeros(6)

    def place(self, center, q, slide=-APPROACH):
        m, d = self.m, self.d
        m.body_pos[self.stage] = self.world - self.R @ (np.asarray(center) * MM) + APPROACH * self.R[:, 2]
        d.qpos[self.q] = q
        d.joint("approach").qpos = slide
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)

    def near(self, geom, limit=30.):
        """Signed distance in mm, or `limit` for far shapes."""
        m, d, o = self.m, self.d, self.obj
        if np.linalg.norm(d.geom_xpos[geom] - d.geom_xpos[o]) - m.geom_rbound[geom] - m.geom_rbound[o] > limit * MM:
            return limit
        return mj.mj_geomDistance(m, d, geom, o, limit * MM, self.fromto) / MM

    def closest(self, link):
        """(distance, world point, outward unit normal of the hand surface)."""
        best = (1e9, None, None)
        for i in self.outer:
            if self.link[i] == link:
                gap = mj.mj_geomDistance(self.m, self.d, i, self.obj, 0.4, self.fromto) / MM
                if gap < best[0]:
                    a, b = self.fromto[:3].copy(), self.fromto[3:].copy()
                    v = (b - a) * (1 if gap >= 0 else -1)
                    size = np.linalg.norm(v)
                    n = v / size if size > 1e-9 else self.d.geom_xpos[self.obj] - a
                    best = gap, a, n / np.linalg.norm(n)
        return best

    def crowding(self, skip=(), want=2.):
        """Positive shortfalls against `want` mm: other links, supports and self."""
        m, d = self.m, self.d
        out, x, reach = np.zeros(3), d.geom_xpos[self.ids], m.geom_rbound[self.ids] + (want + 3.) * MM
        close = np.linalg.norm(x - d.geom_xpos[self.obj], axis=1) < reach + m.geom_rbound[self.obj]
        for i in self.ids[close]:
            if self.link[i] not in skip:
                out[0] += max(0., want - self.near(i, want + 1.))
        for s in self.supports:
            plane = m.geom_type[s] == mj.mjtGeom.mjGEOM_PLANE
            close = x[:, 2] < reach if plane else np.linalg.norm(x[:, :2], axis=1) < reach + 0.016
            for i in self.ids[close]:
                out[1] += max(0., want + 2. - mj.mj_geomDistance(m, d, i, s, 0.02, None) / MM)
        # Let MuJoCo's own broadphase and pivot masks decide what counts as self-contact.
        mj.mj_collision(m, d)
        out[2] = sum(max(0., -c.dist / MM) + .3 for c in d.contact
                     if self.obj not in (c.geom1, c.geom2) and m.geom_bodyid[c.geom1] and m.geom_bodyid[c.geom2])
        return out


def _movable(rig, contacts):
    digits = dict.fromkeys(link.split("_")[0] for link in contacts)
    return [i for i, n in enumerate(rig.sk.JOINTS) if n.split("_")[0] in digits]


def shares(normals):
    """Frictionless split of unit thumb force over the other contacts, each kept above 0.15."""
    n = np.array(normals)
    others = lsq_linear(n[:-1].T, -n[-1], bounds=(.15, 1.)).x if len(n) > 2 else np.ones(1)
    return np.r_[others, 1.]


def solve(rig, inertials, trial, spec, cad=None):
    """Contact pose, then an open pose that clears the approach. Returns a Trial and its residuals."""
    if "pre" in spec:
        return replace(trial, pre=spec["pre"]), dict(contact_cost=0., hand_set=True)
    st = Statics(rig, inertials, trial, cad)
    contacts = spec["contacts"]
    active = _movable(rig, contacts)
    q0, lim = np.deg2rad(np.ravel(spec["rows"])), rig.limits
    full = q0.copy()
    lo, hi = np.r_[np.array(spec["center"]) / 50 - .4, lim[active, 0]], np.r_[np.array(spec["center"]) / 50 + .4, lim[active, 1]]
    x0 = np.r_[np.array(spec["center"]) / 50, q0[active]]
    x0 = np.clip(x0, lo + 1e-3, hi - 1e-3)

    def contact(x):
        full[active] = x[3:]
        st.place(x[:3] * 50, full)
        out, normals, arms, heights = [], [], [], []
        for link, (_, local, cone) in contacts.items():
            gap, p, n = st.closest(link)
            rot = st.d.body(link).xmat.reshape(3, 3)
            out.append(gap)
            out.append(6 * max(0., np.cos(np.deg2rad(cone)) - (rot.T @ n) @ local))
            x_pad, y, _ = rot.T @ (p - st.d.body(link).xpos) / MM
            # One finger alone must take the object near mid pad. A pair straddles it on inner edges.
            if len(contacts) == 2 and link != "thumb_ip":
                out.append(.6 * max(0., abs(x_pad) - 2.))
            end = rig.endpoint(next(j for j in rig.joints if j.child == link))[1]
            out.append(.4 * max(0., .62 * end - y) if rig.sk.lengths(link.split("_")[0])[2] == end else 0.)
            normals.append(n)
            heights.append((p - st.d.geom_xpos[st.obj])[2] / MM)
            arms.append(np.cross((p - st.d.geom_xpos[st.obj]) / MM, n))
        share = shares(normals)
        total, torque, heights = share @ normals, share @ arms, np.array(heights)
        spread = rig.crowding(np.rad2deg(full))
        uneven = share - [c[0] for c in contacts.values()]   # A preference. The thumb leans toward the middle finger.
        # Two opposed pads leave the object free to swing. Pinch just above its centre so it hangs.
        hang = min(0., heights @ share / share.sum() - 1.5) if len(contacts) == 2 else 0.
        return np.r_[out, hang, 5 * total, .3 * torque, uneven, 2 * st.crowding(contacts), 3 * spread,
                     .15 * (x[3:] - q0[active]), .3 * (x[:3] - x0[:3])]

    a = least_squares(contact, x0, bounds=(lo, hi), diff_step=1e-4, max_nfev=40, x_scale=.1)
    center, q = a.x[:3] * 50, q0.copy()
    q[active] = a.x[3:]
    st.place(center, q)
    push, jac, jacp = np.zeros(20), np.zeros((3, st.m.nv)), None
    dofs = np.array([st.m.joint(j).dofadr[0] for j in rig.sk.JOINTS])
    residual = {}
    found = {link: st.closest(link) for link in contacts}
    share = dict(zip(contacts, shares([n for _, _, n in found.values()])))
    for link, (gap, p, n) in found.items():
        mj.mj_jac(st.m, st.d, jac, jacp, p, st.d.body(link).id)
        push += jac[:, dofs].T @ (n * share[link] * spec["squeeze_N"])
        residual[link] = [round(float(gap), 3), round(float(share[link]), 3)]
    grip = rig.allowed(q + push / SERVO["kp_Nm_rad"])

    def opened(x):
        full[:] = q
        full[active] = x
        st.place(center, full)
        out = [min(0., st.closest(link)[0] - spec["open_mm"][link]) for link in contacts]
        crowd = 2 * st.crowding(want=4.)
        for s in (.25, .5, .75):
            st.place(center, full, slide=-APPROACH * (1 - s))
            crowd += 2 * st.crowding(want=4.)
        return np.r_[out, crowd, 3 * rig.crowding(np.rad2deg(full)), 1.5 * (x - q[active])]

    nudge = np.array([.015 * max(v for k, v in spec["open_mm"].items() if k.startswith(rig.sk.JOINTS[i].split("_")[0]))
                      for i in active])
    b = least_squares(opened, np.clip(q[active] - np.sign(push[active]) * nudge, lim[active, 0] + 1e-3, lim[active, 1] - 1e-3),
                      bounds=lim[active].T, diff_step=1e-4, max_nfev=25, x_scale=.1)
    pre = q.copy()
    pre[active] = b.x
    pre = rig.allowed(pre)
    rows = lambda v: tuple(map(tuple, np.rad2deg(v).reshape(5, 4).round(3).tolist()))
    made = replace(trial, center_mm=tuple(center.round(3).tolist()), pre=rows(pre), grip=rows(grip))
    return made, dict(contact_cost=round(float(a.cost), 4), open_cost=round(float(b.cost), 4), gap_mm_and_share=residual,
                      peak_static_Nm=round(float(abs(push).max()), 4))


def blank(rig, name):
    s = PLANS[name]
    return Trial(name, s["shape"], tuple(s["size_mm"]), s["mass_g"], tuple(s["center"]), s["rows"], s["rows"],
                 s["digits"], s["across"], s["stand_mm"], rig.geometry_id())


def _non_pad_share(v):
    """Fraction of held contact normal force landing on non-pad hardware (stators, cheeks, screws, braces)."""
    bad = ("screw", "bolt", "fastener", "nut", "insert", "washer", "brace", "stator", "rotor", "cheek", "guard", "board", "palm")
    total = bad_f = 0.0
    for t, geom, _, f, *_ in v["touches"]:
        if t >= 1.80:
            total += f
            if any(tok in geom.lower() for tok in bad):
                bad_f += f
    return bad_f / total if total > 1e-6 else 0.0


def loss(rig, trial, v):
    """Smooth-ish cost: keep it up, still, unrotated, on real pads, and inside the screening gates."""
    r = score(rig, trial, "plan", v)
    bad = max(0., 57 - max(r["min_hold_clearance_mm"], -20.))
    non_pad = _non_pad_share(v)
    # Creep during the hold is a slow drop, so it counts well above a one-off settling shift.
    return (bad + 4 * min(r["hold_slip_mm"], 20.) + min(r["max_slip_mm"], 40.) + min(r["max_rotation_deg"], 90.) / 5 + 20 * (1 - r["opposed_fraction"])
            + 15 * (not r["retained"]) + 20 * max(0., r["object_overlap_mm"] - .6) + 10 * r["at_cap_s"] + 30 * non_pad
            + 5 * min(r["preclose_motion_mm"], 3.) + (15 + 20 * min(1., r["hand_support_touch_s"])) * bool(r["hand_support_touch_s"])), r


# Judge the worst of these, not the nominal alone.
STRESS = (dict(), dict(up=2.), dict(up=-2.), dict(along=2.), dict(along=-2.), dict(depth=2.), dict(depth=-2.))


def evaluate(rig, inertials, trial, cad, stress=STRESS, stop=np.inf):
    """Worst cost over small misplacements. Failed lifts end early, still graded."""
    # A compiled model contains the actual object, inertials and contact set.
    # Reuse it over offsets only, never across independently loaded scenes.
    model = compiled(rig, inertials, trial, cad=cad)
    worst, rows = 0., []
    for s in stress:
        try:
            cost, row = loss(rig, trial, simulate(rig, inertials, shifted(trial, **s), model=model, give_up=True))
        except Dropped as drop:
            cost, row = 180. - min(60., drop.args[0]), None
        except (ValueError, RuntimeError):
            cost, row = 220., None
        rows.append(row)
        worst = max(worst, cost)
        if worst > stop:
            break
    return worst, rows


def _context(args):
    from .inertia import read_manifest, resolve
    from .replay import contacts, pieces
    from .rig import load

    rig = load(args["rig"])
    data = read_manifest(rig, args["manifest"], provisional=True) if args["manifest"] else None
    # Screws and links behind the first bend cannot meet these objects. The full check still includes them.
    digits = dict.fromkeys(k.split("_")[0] for k in PLANS[args["trial"]]["contacts"])
    near = lambda p: (p["body"].split("_")[0] in digits and "screw" not in p["name"]
                      and not p["body"].endswith(("_spread", "_opposition")))
    cad = contacts(rig, pieces(data, keep=near)) if data else None
    return rig, resolve(rig, data), cad


def _scatter(spec, rng, wide=1.):
    """Another start: object within the reachable pocket, thumb and bends varied."""
    center = np.array(spec["center"]) + wide * rng.uniform((-8, -10, -6), (8, 10, 6))
    rows = np.array(spec["rows"], float) + rng.normal(0, 5 * wide, (5, 4))
    rows[4] += wide * rng.uniform((-12, -8, -8, -8), (12, 12, 8, 8))
    rows = np.column_stack((rows[:, 0], rows[:, 1:].clip(0, 90)))
    if len(spec["digits"]) == 2:
        rows[0, 0] = rng.uniform(-10, 0)
    return {**spec, "center": tuple(center), "rows": rows}


def checked_start(rig, name, trial):
    """A previous solve is a warm start only for the same rig and object."""
    check(rig, trial)
    target = blank(rig, name)
    for field in ("name", "shape", "size_mm", "mass_g", "digits", "across", "stand_mm"):
        if getattr(trial, field) != getattr(target, field):
            raise ValueError(f"{name}: start has a different {field}")
    return trial


def worker(args):
    """Scan statics with one nominal pickup each, then refine the best under misplacement."""
    begin, rng = monotonic(), np.random.default_rng(args["seed"])
    rig, inertials, cad = _context(args)
    spec, pool, k = PLANS[args["trial"]], [], 0
    if args.get("start"):
        # Old commands on changed surfaces lose their squeeze. Re-solve the contacts from there as well.
        old = checked_start(rig, args["trial"], args["start"])
        pool.append((evaluate(rig, inertials, old, cad, stress=STRESS[:1])[0], old, {}))
        if "pre" not in spec:
            spec = {**spec, "center": old.center_mm, "rows": old.grip}
    # Refine a start that already holds. Scan again only when it does not, or when there is none.
    ready = pool and (pool[0][0] < 5 or "pre" in spec)
    while not ready and (monotonic() < begin + .45 * args["seconds"] or not (k or pool)):
        trial, info = solve(rig, inertials, blank(rig, args["trial"]), spec if k == args["seed"] == 0 else _scatter(spec, rng, .5 if args.get("start") else 1.), cad)
        k += 1
        if info["contact_cost"] < 4:
            pool.append((evaluate(rig, inertials, trial, cad, stress=STRESS[:1])[0], trial, info))
        if "pre" in spec:
            break
    best = (np.inf, None, None)
    for _, trial, info in sorted(pool, key=lambda r: r[0])[:2]:
        cost, _ = evaluate(rig, inertials, trial, cad)
        if cost < best[0]:
            best = cost, trial, info
    if best[1] is not None:
        best = _local(rig, inertials, cad, best, *best, rng, begin + args["seconds"], args["trial"])
    return best


def _local(rig, inertials, cad, best, cost, trial, info, rng, end, name):
    active, fails = _movable(rig, PLANS[name]["contacts"]), 0
    sigma = 2.5 if cost > 120 else .7
    base = trial
    for close in (.7, .8, .87, .92, .96, 1.04, 1.1):     # Squeeze first. It is one number.
        grip = np.ravel(base.pre) + close * (np.ravel(base.grip) - np.ravel(base.pre))
        new = replace(base, grip=tuple(map(tuple, np.rad2deg(rig.allowed(np.deg2rad(grip))).reshape(5, 4).round(3).tolist())))
        c, _ = evaluate(rig, inertials, new, cad, stop=cost)
        if c < cost:
            cost, trial = c, new
    while monotonic() < end and fails < 40:
        pre, grip = np.ravel(trial.pre).astype(float), np.ravel(trial.grip).astype(float)
        both, own = rng.normal(0, 2. * sigma, len(active)), rng.normal(0, 2. * sigma, len(active))
        if rng.random() < .35:      # Only the way in. The grasp itself stays.
            pre[active] += 2 * both
        else:
            pre[active] += both
            grip[active] += both + own
        rows = lambda v: tuple(map(tuple, np.rad2deg(rig.allowed(np.deg2rad(v))).reshape(5, 4).round(3).tolist()))
        new = replace(trial, pre=rows(pre), grip=rows(grip),
                      center_mm=tuple((np.array(trial.center_mm) + rng.normal(0, .6 * sigma, 3)).round(3).tolist()))
        c, _ = evaluate(rig, inertials, new, cad, stop=cost)
        if c < cost:
            cost, trial, fails, sigma = c, new, 0, min(2.5, sigma * 1.3)
        else:
            fails, sigma = fails + 1, max(.15, sigma * .88)
    return (cost, trial, info) if cost < best[0] else best


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--rig", choices=("slim", "baseline"), default="slim")
    parser.add_argument("--manifest", type=Path, help="plan on CAD pieces instead of rounded proxies")
    parser.add_argument("--trial", choices=tuple(PLANS), required=True)
    starts = parser.add_mutually_exclusive_group()
    starts.add_argument("--start", type=Path, help="refine the matching trial of an earlier plan file")
    starts.add_argument("--from-preset", action="store_true", help="refine the active horizontal trial")
    parser.add_argument("--replay-seed", action="store_true",
                        help="score the horizontal start unchanged at nominal and all six setup errors")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    job = dict(rig=args.rig, manifest=args.manifest, trial=args.trial, seconds=args.seconds)
    if args.workers < 1 or args.seconds < 0:
        parser.error("workers must be positive and seconds nonnegative")
    if args.start or args.from_preset or args.replay_seed:
        from .grasp import _tuple
        from .rig import load
        rig = load(args.rig)
        if args.start:
            row = json.loads(args.start.read_text())["trial"]
            trial = Trial(**{k: _tuple(v) for k, v in row.items()})
        else:
            trial = next(t for t in load_trials(rig) if t.name == args.trial)
        job["start"] = checked_start(rig, args.trial, trial)
    if args.replay_seed:
        rig, inertials, cad = _context(job)
        trial, info = job["start"], {}
        cost, rows = evaluate(rig, inertials, trial, cad)
    else:
        jobs = [dict(job, seed=args.seed + i) for i in range(args.workers)]
        if args.workers == 1:
            results = [worker(jobs[0])]
        else:
            with ProcessPoolExecutor(args.workers) as pool:
                results = list(pool.map(worker, jobs))
        cost, trial, info = min(results, key=lambda r: r[0])
        if trial is None:
            raise SystemExit("No contact solution found")
        rig, inertials, cad = _context(job)
        check(rig, trial)
        cost, rows = evaluate(rig, inertials, trial, cad)
    # Early-out losses are useful for ranking. The output must expose the
    # actual complete trajectories, including dropped objects and bad spins.
    for i, row in enumerate(rows):
        if row is None:
            obj = shifted(trial, **STRESS[i])
            rows[i] = score(rig, obj, "plan", simulate(rig, inertials, obj, cad=cad))
    retained = sum(row["retained"] for row in rows)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / f"{args.trial}.json").write_text(json.dumps(
        dict(rig=args.rig, surface="cad" if args.manifest else "proxy", cost=round(cost, 4), statics=info,
             trial=asdict(trial), replay_seed=args.replay_seed, publishable=False,
             placements=[dict(offset_mm=s, score=r) for s, r in zip(STRESS, rows)]),
        indent=1) + "\n")
    print(f"{args.rig} {args.trial}: worst-case cost {cost:.2f}, retained {retained}/{len(rows)}")
    if not rows[0]["retained"]:
        raise SystemExit("Nominal pickup failed: " + rows[0]["failed"])


if __name__ == "__main__":
    main()
