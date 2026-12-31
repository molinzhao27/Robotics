"""Independent path checks, clearance bounds and geometric contact metrics."""
from __future__ import annotations

import numpy as np

from reach_model import angle, dot, norm, normal, segment_distance, unit
from reach_opt import clearances, sequence

TOL = 1.e-5


def certify(hand, start, end, floor=.4, max_depth=14):
    """Conservative continuous lower bound for all 190 inter-station distances.

    A separating direction at a midpoint remains a valid test direction on
    its interval. Every point of a station is within bound_r of its centre.
    Its speed is at most the sum of upstream absolute angular speeds times
    the remaining chain lengths plus bound_r. The output's own rotation
    leaves the coaxial cylinder invariant. Recursively halve intervals only
    where this speed bound has not established the requested clearance.
    """
    delta = end-start
    v = hand.speeds(delta)
    speed = v[hand.ij[0]] + v[hand.ij[1]]
    intervals = np.array([.5])
    lower, count = np.inf, 0
    for depth in range(max_depth+1):
        half = .5**(depth+1)
        more = []
        for i in range(0, len(intervals), 100):
            t = intervals[i:i+100]
            gaps = hand.gaps(hand.fk(start + t[:, None, None]*delta))
            count += len(t)
            bounds = (gaps-speed*half).min(axis=1)
            ok = bounds >= floor + 1.e-7
            if ok.any():
                lower = min(lower, bounds[ok].min())
            if np.any(gaps.min(axis=1) < floor) or (depth == max_depth and not ok.all()):
                return dict(certified=False, midpoints=count, max_depth=depth)
            if not ok.all():
                more.extend([t[~ok]-half/2, t[~ok]+half/2])
        if not more:
            return dict(certified=True, bound_mm=lower, midpoints=count, max_depth=depth)
        intervals = np.concatenate(more)
    raise AssertionError("Unreachable")


def pair_metrics(hand, q, i, beta):
    st = hand.fk(q)
    d = unit(st.pad[4]-st.pad[i])
    p = st.pad[i]+d*hand.rad[i]
    t = st.pad[4]-d*hand.rad[4]
    dirs = np.array([d, -d])
    ix = [i, 4]
    return dict(tip_mm=norm(st.tip[i]-st.tip[4]),
                pad_gap_mm=norm(st.pad[4]-st.pad[i])-hand.rad[i]-hand.rad[4],
                patch_midpoint_mm=(p+t)/2, palmar_angle_deg=angle(*st.palmar[ix]),
                distal_angle_deg=angle(*st.distal[ix]),
                from_palmar_deg=angle(dirs, st.palmar[ix]),
                from_distal_deg=angle(dirs, st.distal[ix]),
                patch_beta_deg=beta, patch_error_deg=angle(dirs, normal(st, beta)[ix]),
                local_contact_dirs=np.einsum("nij,ni->nj", st.links[ix, 3], dirs))


def bevel(hand, end, path):
    """Smallest summed flat cuts for THIS exact skin-tip coincidence.

    Truncate each terminal capsule by the common plane through that point.
    d = centre line maximizes their combined retained support. For an
    intermediate pose, h_intersection(u) <= h_capsule(u-lambda*d) + lambda*b
    for any lambda >= 0 and half-space d.x <= b. Include 0 and 1 explicitly.
    """
    st = hand.fk(end)
    ph = hand.fk(path)
    v = ph.pad[:, 4]-ph.pad[:, 0]
    k = unit(v)
    d = unit(st.pad[4]-st.pad[0])
    gap = norm(v)
    lam = np.linspace(0., 1., 51)[None, :, None]
    cuts, local = [], []
    for i, sign in ((0, 1.), (4, -1.)):
        r = hand.rad[i]
        cut = st.links[i, 3].T @ (d*sign)
        b = r * cut[1]
        local.append(cut)
        cuts.append(r-b)
        axis = ph.links[:, i, 3] @ cut
        u = sign*k[:, None, :]-lam*axis[:, None, :]
        v0 = ph.C[:, i, 3]-ph.pad[:, i]
        h = r*norm(u)+np.maximum(0., dot(v0[:, None, :], u))+b*lam[..., 0]
        gap -= h.min(axis=1)
    return dict(tip_mm=norm(st.tip[0]-st.tip[-1]), cut_mm=cuts, local_cut_normals=local,
                round_overlap_mm=hand.rad[0]+hand.rad[-1]-norm(st.pad[0]-st.pad[-1]),
                sampled_cut_lower_mm=gap.min(), precontact_lower_mm=gap[:-1].min(),
                contact_mm=st.tip[0])


def path_check(hand, start, end, contact=None, samples=201):
    """Sample all guards and prove a separate continuous drive bound."""
    hand.qmap(start)
    hand.qmap(end)
    q = sequence(start, end, samples)
    data = [clearances(hand, part, contact) for part in np.array_split(q, (samples+63)//64)]
    g, soft, off, palm = [np.concatenate(parts) for parts in zip(*data)]
    it, k = np.unravel_index(g.argmin(), g.shape)
    out = dict(t=it/(samples-1), drive_pair=[hand.names[p[k]] for p in hand.ij],
               drive_mm=g.min(), segments_mm=soft.min(), segment_drive_mm=off.min(),
               palm_mm=palm.min(), continuous=certify(hand, start, end))
    if contact is not None:
        i = contact*4+3
        a, b, r = hand.segments(hand.fk(q))
        clearance = segment_distance(a[:, i], b[:, i], a[:, 19], b[:, 19])-r[i]-r[19]
        out.update(target_pair_min_mm=clearance.min(), before_end_mm=clearance[:-1].min())
    out["guards_pass"] = bool(out["continuous"]["certified"] and
                              min(soft.min(), off.min(), palm.min()) >= .4-TOL and
                              out.get("target_pair_min_mm", 0.) >= -TOL)
    return out


def sphere_check(hand, start, end, spec, samples, waypoints=()):
    """Dynamic obstacle check for a stationary sphere on each joint-space leg."""
    from reach_opt import sphere_terms
    ids = spec["digits"]
    center = np.array(spec["center_mm"])
    r = spec["radius_mm"]
    keys = [start, *waypoints, end]
    path = np.vstack([sequence(a, b, samples) for a, b in zip(keys, keys[1:])])
    gap, n, u, other, body, opp = sphere_terms(
        hand, path, np.tile(center, (len(path), 1)), np.full(len(path), r), ids)
    return dict(gaps_mm=gap[-1], from_palmar_deg=np.rad2deg(np.arccos(n[-1])),
                from_distal_deg=np.rad2deg(np.arccos(u[-1])),
                thumb_vs_finger_sum_deg=np.rad2deg(np.arccos(np.clip(opp[-1], -1., 1.))),
                sampled_min_mm=body.min(), other_min_mm=other.min(),
                precontact_mm=body[:-1].min(),
                passed=bool(body.min() >= -TOL and other.min() >= .4-TOL and
                            np.max(abs(gap[-1])) < TOL and min(n[-1]) > 0. and min(u[-1]) > 0.))


def fan_lower_bound(hand, target):
    """Long fingertips stay in a plane through the spread joint at every bend."""
    x, y, _ = (target[:4]-hand.origins[:4, 0, :3, 3]).T
    angles = np.deg2rad(hand.limits[:4, 0, :])
    offset = abs(x[:, None]*np.cos(angles)-y[:, None]*np.sin(angles)).min(axis=1)
    az = np.arctan2(x, y)[:, None] + np.arange(-2, 3)*np.pi
    fit = np.any((az >= angles[:, :1]) & (az <= angles[:, 1:]), axis=1)
    return np.where(fit, 0., offset)


def straight_study(hand, q, cad, samples):
    """Compare the pure-fan optimum with a shallower rear cable reservation."""
    from copy import copy
    from scipy.optimize import brentq
    target = hand.ref["straight"]
    q = q.copy()
    v = target[:4]-hand.origins[:4, 0, :3, 3]
    q[:4, 0] = np.clip(np.rad2deg(np.arctan2(v[:, 0], v[:, 1])), *hand.limits[:4, 0].T)
    st = hand.fk(q)
    result = dict(fan_deg=q[:4, 0], error_mm=norm(st.tip-target), original_tail_mm=hand.tail)
    probe = copy(hand)
    proposed = hand.half+1.2  # Nominal rear shoe depth in electronics.py.
    if proposed >= hand.tail:
        return result
    start = hand.named["neutral"]
    path = hand.fk(sequence(start, q, samples))
    gaps = hand.gaps(path)
    probe.tail = proposed
    rows = []
    for k in np.where(gaps.min(axis=0) < .4)[0]:
        ia, ib = (np.array([p[k]]) for p in hand.ij)
        a, b = hand.names[ia[0]], hand.names[ib[0]]
        def gap(tail):
            probe.tail = tail
            return probe.gaps(path, (ia, ib)).min()-.4
        row = dict(pair=[a, b], lower_mm=gaps[:, k].min(), at=gaps[:, k].argmin()/(samples-1))
        if gap(proposed) >= 0.:
            row["max_tail_at_0p4_mm"] = brentq(gap, proposed, hand.tail)
        if cad:
            row["end_head_vs_rear"] = cad.reserve(q, [a, b], hand.tail)
            row["end_shallow"] = cad.reserve(q, [a, b], proposed)
        rows.append(row)
    probe.tail = proposed
    result.update(reserve_flags=rows, shallow_tail_mm=proposed,
                  shallow_lower_mm=probe.gaps(path).min(), shallow_bound=certify(probe, start, q))
    if cad:
        result["actual"] = cad.scan(q)
    return result
