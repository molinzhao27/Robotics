"""Dorsal strand where a wheel cannot hold it: at small bends it would lift, so a fixed curved lip presses it down.

Taut-string lengths here use only circles placed by the joint frames, never the wire law.
"""
from math import atan2, cos, degrees, hypot, radians, sin
import a1_digit as A1, params as C, route as R


def _pair(d, i):
    K = R.circles(d); k0, k1 = (('carrier', 'proximal'), ('proximal', 'middle'))[i]; w = K[k0][-1][0]
    return K[k0][-2], (w, C.radii(d)[i]), K[k1][1], w                # previous circle, wheel, next circle in child frame, hinge


def lip(d, i):
    """Lip circle centre in the parent link and wire-centre radius. It touches the incoming run just before the wheel."""
    prev, wheel, _, _ = _pair(d, i); f, a, b = R.tangent(*prev, *wheel); rho = C.LIP_R + C.WIRE/2; n = (-sin(f), cos(f)); u = (cos(f), sin(f))
    return tuple(b[k] - C.LIP_BACK*u[k] + (rho + C.LIP_GAP)*n[k] for k in (0, 1)), rho


def child(p, hinge, deg):
    """Child-link y,z to parent, flexed deg."""
    a = radians(deg); y, z = p; return hinge[0] + y*cos(a) + z*sin(a), hinge[1] - y*sin(a) + z*cos(a)


def run(d, i, bend, use_lip=True):
    """Dorsal run from the previous circle to the next, wheel lifted. Returns length and (heading,start,end) of each straight."""
    prev, wheel, nxt, h = _pair(d, i); c1 = child(nxt[0], h, bend)
    if not use_lip: s = R.tangent(*prev, c1, nxt[1]); return hypot(s[2][0]-s[1][0], s[2][1]-s[1][1]) + prev[1]*(-s[0]) + nxt[1]*(s[0]), [s]
    c, rho = lip(d, i); a = R.tangent(*prev, c, -rho); b = R.tangent(c, -rho, c1, nxt[1])
    L = sum(hypot(s[2][0]-s[1][0], s[2][1]-s[1][1]) for s in (a, b)) + rho*(b[0]-a[0]) + prev[1]*(-a[0]) + nxt[1]*b[0]
    return L, [a, b]


def law(d, i, bend):
    """Same run by the wire law: tangents to the wheel plus wheel radius times (possibly negative) wrap."""
    prev, wheel, nxt, h = _pair(d, i); a = R.tangent(*prev, *wheel); w0 = ((0., 0.), wheel[1]); b = R.tangent(*w0, *nxt); t = radians(bend)
    return sum(hypot(s[2][0]-s[1][0], s[2][1]-s[1][1]) for s in (a, b)) + wheel[1]*(a[0]-b[0]+t) + prev[1]*(-a[0]) + nxt[1]*(b[0]-t)


def lift_range(d, i):
    """Joint angles from the lower limit to where the wheel takes over."""
    lo = C.limits(d)[('mcp', 'pip')[i]][0]; q = [0, 0, 0, 0]; t = R.turns(d, q)[f'D{i+1}']; return lo, max(lo, -t)
