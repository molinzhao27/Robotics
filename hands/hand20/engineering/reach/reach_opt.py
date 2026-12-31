"""Deterministic, bounded inverse kinematics for the reach study."""
from __future__ import annotations

import numpy as np
from scipy.optimize import minimize

from reach_model import closest, dot, norm, normal, unit

# A 0.25 mm reserve above the 0.4 rigid screen, plus separate proxy allowance.
DRIVE = .65
SOFT = .85


def col(x):
    return np.asarray(x)[..., None]


def sumsq(x):
    return np.sum(x*x, axis=tuple(range(1, x.ndim)))


def sequence(start, end, n):
    return np.linspace(start, end, n)


def subset(hand, contact=None):
    """Only the requested pair of distal soft surfaces may make contact."""
    pairs = hand.seg_pairs
    if contact is not None:
        pairs = pairs[~((pairs[:, 0] == 4*contact+3) & (pairs[:, 1] == 19))]
    return pairs


def clearances(hand, q, contact=None, active=None):
    st = hand.fk(q)
    pairs = subset(hand, contact)
    if active is None:
        return (hand.gaps(st), *hand.soft(st, pairs))
    i, j, k, l = active
    g = hand.gaps(st, (hand.ij[0][i], hand.ij[1][i]))
    sc, sg, sp = hand.soft(st, pairs[j], hand.guard_pairs[k])
    return g, sc, sg, sp[..., l]


class Problem:
    """SLSQP with a vectorized forward-difference Jacobian and cached values.

    The degree scales keep changes to fan and flexion comparably conditioned.
    Bounds with equal endpoints lock DOFs exactly. Inequalities are >= 0.
    """
    def __init__(self, value, limits, seed, scale=None):
        self.seed = np.clip(seed, *np.moveaxis(limits, -1, 0))
        self.free = limits[..., 1] > limits[..., 0]
        lo, hi = limits[self.free].T
        if scale is None:
            scale = np.array([[8., 30., 32., 28.]] * 4 + [[30., 30., 30., 30.]])
        self.scale = scale[self.free]
        self.base = self.seed[self.free]
        self.bounds = np.column_stack([(lo - self.base)/self.scale, (hi - self.base)/self.scale])
        self.value = value
        self.x = self.val = self.deriv = None

    def eval(self, x, jac=False):
        if self.x is None or not np.array_equal(x, self.x):
            self.x = x.copy()
            self.val = self.deriv = None
        if self.val is None or (jac and self.deriv is None):
            step = 3.e-7
            points = x[None, :]
            if jac:
                points = np.vstack([points, points + step*np.eye(len(x))])
            q = np.tile(self.seed, (len(points), 1, 1))
            q[:, self.free] = self.base + points*self.scale
            f = self.value(q)
            self.val = [a[0] for a in f]
            if jac:
                self.deriv = [((a[1:] - a[0])/step).T for a in f]
        return self.deriv if jac else self.val

    def solve(self, iters=130):
        x0 = np.zeros_like(self.base)
        f0 = self.eval(x0)
        constraints = []
        for k, kind in [(1, "eq"), (2, "ineq")]:
            if f0[k].size:
                constraints.append(dict(type=kind, fun=lambda x, k=k: self.eval(x)[k],
                                        jac=lambda x, k=k: self.eval(x, True)[k]))
        result = minimize(lambda x: self.eval(x)[0], x0, jac=lambda x: self.eval(x, True)[0],
                          method="SLSQP", bounds=self.bounds, constraints=constraints,
                          options={"maxiter": iters, "ftol": 2.e-10})
        final = self.seed.copy()
        final[self.free] = self.base + self.scale*result.x
        cost, eq, ineq = self.eval(result.x)
        violation = max(np.max(abs(eq), initial=0.), -np.min(ineq, initial=0.))
        return final, float(cost), float(violation), result


def constrained(hand, target, limits, seed, contact=None, start=None, iters=100,
                rounds=6, drive=DRIVE, soft=SOFT, debug=False, scale=None):
    """Solve against nearby pairs, then add any missed constraints and repeat.

    Re-test the full pair set on a 41-point path after *each* fit. Full path
    verification and continuous drive certification are separate from fitting.
    """
    if start is None:
        start = hand.named["neutral"]
    thresholds = (drive, soft, soft, soft)
    active = {}
    initial = clearances(hand, seed[None, :5], contact)
    active[40] = [np.where(a[0] < b + 1.8)[0] for a, b in zip(initial, thresholds)]
    for _ in range(rounds):
        def value(q):
            f, eq, ineq = target(q)
            terms = [ineq]
            for step, ids in active.items():
                part = q[:, :5] if step == 40 else start + (q[:, :5]-start)*(step/40)
                data = clearances(hand, part, contact, ids)
                terms.extend((a-b) for a, b in zip(data, thresholds))
            return f, eq, np.column_stack(terms)

        result = Problem(value, limits, seed, scale).solve(iters)
        q, cost, violation, status = result
        q = np.clip(q, limits[..., 0], limits[..., 1])
        path = sequence(start, q[:5], 41)
        checked = clearances(hand, path, contact)
        if debug:
            print("fit", status.nit, status.message, round(cost, 6), round(violation, 6),
                  [round(float(a.min()), 5) for a in checked], list(active))
        more = False
        for k, (a, b) in enumerate(zip(checked, thresholds)):
            worst = a.argmin(axis=0)
            for j in np.flatnonzero(a.min(axis=0) < b-1.e-5):
                step = int(worst[j])
                if step == 0:
                    continue
                ids = active.setdefault(step, [np.array([], int) for _ in thresholds])
                if j not in ids[k]:
                    ids[k] = np.union1d(ids[k], [j])
                    more = True
        if not more:
            break
        seed = q
    residual = max(violation, *(b-a.min() for a, b in zip(checked, thresholds)))
    return q, cost, float(residual), status


def fit_reference(hand, pose):
    """Open poses keep all long bends straight. Curled poses track flexion too."""
    target = hand.ref[pose]
    limits = hand.limits.copy()
    ref = hand.named[dict(straight="rest", curl="rest").get(pose, pose)].copy()
    if pose in ("straight", "spread"):
        limits[:4, 1:, :] = 0.
        ref[:4, 1:] = 0.
        offsets = target[:4]-hand.origins[:4, 0, :3, 3]
        ref[:4, 0] = np.rad2deg(np.arctan2(offsets[:, 0], offsets[:, 1]))

        def straight(q):
            cost = sumsq(hand.fk(q).tip-target) + .0004*sumsq(q-ref)
            return cost, q[:, :0, 0], q[:, :0, 0]
        return constrained(hand, straight, limits, ref)

    if pose == "curl":
        ref[:, 1:] = hand.targets["curl_flex_deg"]
        ref[4] = [22., 5., 45., 47.]
    limits[:4, 0] = [-8., 8.]
    limits[:4, 1:, 0] = np.maximum(limits[:4, 1:, 0], ref[:4, 1:]-12.)
    limits[:4, 1:, 1] = np.minimum(limits[:4, 1:, 1], ref[:4, 1:]+12.)
    limits[4, :, 0] = np.maximum(limits[4, :, 0], ref[4]-23.)
    limits[4, :, 1] = np.minimum(limits[4, :, 1], ref[4]+23.)

    def curled(q):
        delta = hand.fk(q).tip-target
        e = dot(delta, delta)
        # At rest balance the little finger error against the other three.
        cost = (np.sum(e*(1. + (.04 if pose == "rest" else 0.)*e), axis=1)
                + .02*sumsq(q-ref))/100.
        pip, dip = q[:, :4, 2], q[:, :4, 3]
        return cost, q[:, :0, 0], np.column_stack((dip-.30*pip, .85*pip+2.-dip))

    return constrained(hand, curled, limits, ref, drive=.68, soft=1.)


def fit_pair(hand, i, mode, seed_id):
    """Round fingertip opposition, precision pinch or an exact-tip diagnostic."""
    limits = hand.limits.copy()
    rest = hand.named["rest"]
    seed = rest.copy()
    seed[:, 0] = [-2., 0., 2., 4., 15.]
    limits[:4, 0, :] = [-12., 12.]
    for j in range(4):
        if j != i:  # Other digits can fan but keep their relaxed bends.
            limits[j, 1:, :] = rest[j, 1:, None]

    aim = np.array([0., 35., 70., 45., 15.+15*i, 23.+2*i, 35., 15.])
    limits[i, 1:] = [[10., 80.], [24., 102.], [10., 72.]]
    limits[4, 1:] = [[-8., 60.], [2., 72.], [2., 72.]]
    if mode in ("pinch", "bevel"):
        limits[i, 1:] = [[12., 80.], [24., 102.], [10., 70.]]
        limits[4, 1:] = [[0., 60.], [3., 72.], [3., 72.]]
        aim = np.array([0., 32., 62., 39., 15., 23., 35., 15.])
    if mode == "pinch":
        limits[:4, 0] = [-8., 8.]
        limits[4, 0, 0] = 0.
    seeds = [aim, [0., 18., 70., 55., 27.+15*i, 9., 10., 8.],
             [0., 50., 65., 45., -8.+14*i, 40., 65., 17.],
             [0., 27., 57., 54., 12.+17*i, 18., 41., 4.]]
    seed[[i, 4]] = np.array(seeds[seed_id]).reshape(2, 4)
    limits[..., 0] = np.maximum(limits[..., 0], hand.limits[..., 0])
    limits[..., 1] = np.minimum(limits[..., 1], hand.limits[..., 1])
    seed = np.clip(seed, limits[..., 0], limits[..., 1])

    def value(q):
        st = hand.fk(q)
        v = st.pad[:, 4]-st.pad[:, i]
        d, gap = unit(v), norm(v)-hand.rad[4]-hand.rad[i]
        ni, nt = dot(d, st.palmar[:, i]), dot(-d, st.palmar[:, 4])
        ui, ut = dot(d, st.distal[:, i]), dot(-d, st.distal[:, 4])
        a = normal(st, 45. if mode == "pad" else 30.)
        facing = 2. - dot(d, a[:, i]) - dot(-d, a[:, 4])
        change = (q[:, [i, 4]].reshape(-1, 8)-aim)/[12., 42., 45., 40., 45., 40., 42., 38.]
        pip, dip = q[:, i, 2], q[:, i, 3]
        posture = (sumsq(change) + sumsq((q[:, :4, 0]-[-2., 0., 2., 4.])/10.)
                   + ((dip-.63*pip)/(20. if mode in ("pinch", "bevel") else 22.))**2)
        equality = col(gap)
        slack = [dip-.35*pip, .85*pip+5.-dip]
        if mode == "pad":
            f = facing + .25*(nt-ni)**2 + .025*posture
            floor, forward = .30, .15
        elif mode == "pinch":
            f = sumsq(st.tip[:, i]-st.tip[:, 4])/23. + .06*posture + facing
            floor, forward = .12, .40
            slack.append(-dot(st.palmar[:, i], st.palmar[:, 4]))
        elif mode == "closest":
            f = sumsq(st.tip[:, i]-st.tip[:, 4])/8. + .015*posture
            floor, forward = .04, .15
        elif mode == "bevel":
            equality = st.tip[:, 4]-st.tip[:, i]
            f = -gap + .04*posture + .5*facing
            floor, forward = .12, .40
        else:
            raise ValueError(mode)
        slack.extend([ni-floor, nt-floor, ui-forward, ut-forward])
        return f, equality, np.column_stack(slack)

    return constrained(hand, value, limits, seed, contact=i)


def sphere_terms(hand, q, center, radius, ids):
    """Spherical test object vs all segments, drive envelopes and palm box."""
    st = hand.fk(q)
    dirs = unit(center[:, None, :]-st.pad[:, ids])
    gap = norm(center[:, None, :]-st.pad[:, ids])-hand.rad[ids]-radius[:, None]
    ni, ui = dot(dirs, st.palmar[:, ids]), dot(dirs, st.distal[:, ids])
    p, b, radii = hand.segments(st)
    other = ~np.isin(np.arange(20), np.array(ids)*4+3)
    body = norm(closest(p-center[:, None, :], b-center[:, None, :]))-radii-radius[:, None]
    v = center[:, None, :]-st.centres
    x = st.motors[..., 0]
    dx = dot(v, x)[..., None]
    u = unit(np.stack((v, np.where(dx >= 0., 1., -1.)*x, v-x*dx), axis=-2))
    proj = dot(v[..., None, :], u)-hand.support(u, st.motors[..., None, :, :])
    drive = proj.max(axis=-1)-radius[:, None]
    offset = abs(center-hand.contact["palm_center_mm"])-hand.contact["palm_half_extents_mm"]
    palm = norm(np.maximum(offset, 0.))-radius
    opposition = dot(unit(dirs[:, :-1].sum(axis=1)), dirs[:, -1])
    return gap, ni, ui, np.column_stack((body[:, other], drive, palm)), body, opposition


def fit_sphere(hand, ids):
    """Solve joint angles and object XYZ for a fixed diameter test sphere."""
    tripod = len(ids) == 3
    center = [-28., 105., -59., 12.5] if tripod else [0., 90., -65., 40.]
    limit = 175. if tripod else 165.
    lim = hand.limits.copy()
    lim[:4, 0] = [-12., 12.]
    lim[:4, 1:, 0], lim[:4, 1:, 1] = [5., 10., 5.], [76., 95., 65.]
    lim[4, 1:, 0], lim[4, 1, 1] = [0., 3., 3.], 62.
    lim[..., 0] = np.maximum(lim[..., 0], hand.limits[..., 0])
    lim[..., 1] = np.minimum(lim[..., 1], hand.limits[..., 1])
    seed = hand.named["rest"].copy()
    ref = np.array([[0., 32., 54., 26.], [0., 37., 57., 29.], [0., 39., 60., 30.],
                    [0., 38., 62., 31.], [20., 42., 35., 20.]])
    seed[ids] = ref[ids]
    seed[:4, 0] = [-2., 0., 2., 4.]
    r = center[3]
    lim = np.concatenate([lim, np.array([[[-58., 20.], [48., 141.], [-99., -24.], [r, r]]])])
    scales = np.array([[8., 30., 32., 28.]]*4 + [[30.]*4, [35., 40., 35., 20.]])

    def value(z):
        q = z[:, :5]
        gap, n, u, ext, _, opposed = sphere_terms(hand, q, z[:, 5, :3], z[:, 5, 3], ids)
        pip, dip = q[:, :4, 2], q[:, :4, 3]
        f = (.5*(1.+opposed)+np.sum(1.-.85*n-.5268*u, axis=1)
             + .04*sumsq((q-seed)/scales[:5]) + .05*sumsq((dip-.60*pip)/18.))
        slack = np.column_stack((np.cos(np.deg2rad(limit))-opposed, n-.30, u-.18,
                                 ext-.9, dip-.25*pip, .9*pip+3.-dip))
        return f, gap, slack

    return constrained(hand, value, lim, np.vstack([seed, center]), scale=scales,
                       iters=140, drive=.68, soft=1.)
