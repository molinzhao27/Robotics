"""Nominal and ±10% timing stresses for native HAND20 guard legs."""
from __future__ import annotations
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G
from .common import fingerprint, require

SIGNS = (-1, 1)
PERCENT = 10


def vector(q):
    require(set(q) == set(P.JOINTS) and all(type(x) in (int,float) for x in q.values()), "incomplete angle vector")
    return np.array(list(P.pose(q,check_limits=True).values()))


def mix(a, b, n):
    # Fixed evaluation order at a reversed knot makes corresponding floats identical.
    if n == 0:
        return a
    if n == 10:
        return b
    # Do not introduce a floating-point step on a stationary digit or dwell.
    return np.where(a==b,a,((10-n)*a + n*b)/10.)


def ramp(a, b, sign):
    """Equivalent to reach_paths.lagged with lag = sign/11. Positive means fingers lag."""
    require(sign in SIGNS, "expected -1 or +1")
    def at(f, t):
        if sign<0:
            f,t=t,f
        return np.concatenate((mix(a[:16],b[:16],f),mix(a[16:],b[16:],t)))
    return [a,at(0,1),at(9,10),b]


def pair_schedule(h):
    # The union over both rigid ancestors and flex coordinates is conservative.
    # A pair whose entire motion is a function of one clock traverses the same
    # set of poses under lag. Every pair coupling both clocks is swept again.
    thumb = set(P.JOINTS[16:])
    out = []
    for x,y in h.pairs:
        deps = h._depends(x) | h._depends(y)
        if deps & thumb and deps-thumb:
            out.append((x,y))
    require(len(out) == 1296 and sum(bool(a.loom or b.loom) for a,b in out) == 396, "mixed pairs")
    return out


class Sweep:
    def __init__(self, hand):
        self.h = hand
        self.mixed = pair_schedule(hand)
        self.inside = {}
        self.seen = {}

    def free_inside(self, q):
        key = fingerprint(q)
        if key not in self.inside:
            self.inside[key] = self.h._swallowed(q)
        require(self.inside[key] is None, "start or reverse start embedded in a solid")

    def groups(self, meet):
        kinds, thresholds, hard = [], [], []
        for a,b in self.mixed:
            kind = self.h._kind(a,b,{meet} if meet else set())
            target = G.NEED[kind]
            if meet and kind == "rigid" and {a.link,b.link} == {"thumb_ip",meet+"_dip"}:
                hard.append((a,b))
                target = .5
            kinds.append(kind)
            thresholds.append(target)
        require(kinds.count("pads")==int(bool(meet)), "wrong pad scope")
        return kinds,np.array(thresholds),hard

    def leg(self, qa, qb, meet=None):
        a,b = vector(qa),vector(qb)
        require(not np.array_equal(a,b), "empty leg")
        key = fingerprint([qa,qb,meet])
        if key in self.seen:
            return self.seen[key]
        row = dict(q0=qa, q1=qb, identifier=key, pad=meet, signed={}, passed=False)
        native = self.h.check([qa,qb],goal_meets=meet)
        row["synchronized"] = native.as_dict()
        if not native.accepted:
            return row
        self.free_inside(qb)
        reason = G._screen_leg(b,a)
        require(not reason, "reverse "+reason)
        kinds, thresholds, hard = self.groups(meet)
        if hard:
            strict = self.h._leg(a,b,hard,np.full(len(hard),.5),["target"]*len(hard))
            row.update(hard_target_pairs=len(hard), hard_target_mm=.5, hard_target=strict)
            if strict["state"] != "clear":
                return row
        for sign in SIGNS:
            way = ramp(a,b,sign)
            reverse = ramp(b,a,-sign)
            require(np.array_equal(way,reverse[::-1]), "reverse stress geometry")
            signed = row["signed"][str(sign)] = dict(
                q=[t.tolist() for t in way], reverse_sign=-sign, same_geometry_in_reverse=True,
                mixed_pair_count=len(self.mixed), mixed_wire_pairs=396, stages=[])
            single = np.array_equal(a[:16],b[:16]) or np.array_equal(a[16:],b[16:])
            for x,y in zip(way,way[1:]):
                msg = G._screen_leg(x,y) or G._screen_leg(y,x)
                if msg:
                    signed["stages"].append(dict(state="blocked",cause="screen",reason=msg))
                    return row
                # A terminal pad permission remains on exactly this parent leg. The
                # artificial knots do not introduce new legs, exemptions or contacts.
                if single:
                    result = dict(state="clear",source="same one-clock image",samples=0,
                                  dwell=bool(np.array_equal(x,y)))
                else:
                    result = self.h._leg(x,y,self.mixed,thresholds,kinds)
                signed["stages"].append(result)
                if result["state"] != "clear":
                    return row
        row["passed"] = True
        self.seen[key] = row
        return row
