"""Contour skeleton. World: wrist crease Y=0, +X little, +Y distal, +Z dorsal, mm and degrees, column vectors.

Joint names, signs and link names match HAND20. Two differences from Slim s0.2: long-finger spread pivots stand
6.5 mm beside the bone centre in the wire lane, and `side` = -1 builds a mirror-image digit (ring).
Digit geometry is drawn in link-local frames with the wire on local -X. `embed(digit)` mirrors it when side = -1.
"""
from __future__ import annotations
import json
from dataclasses import dataclass
from math import cos, isfinite, radians, sin
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
CONFIG = json.loads((ROOT/'config'/'profile.json').read_text())
FINGERS = ('index', 'middle', 'ring', 'little'); DIGITS = (*FINGERS, 'thumb')
SUFFIX = {d: ('spread', 'mcp', 'pip', 'dip') for d in FINGERS} | {'thumb': ('opposition', 'cmc', 'mcp', 'ip')}
JOINTS = tuple(f'{d}_{s}' for d in DIGITS for s in SUFFIX[d]); LINKS = ('palm', *JOINTS)


def T(offset=(0, 0, 0), axis=(1, 0, 0), angle=0.):
    M = np.eye(4); a = radians(angle); x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0.]]); M[:3, :3] += sin(a)*K + (1-cos(a))*K@K; M[:3, 3] = offset
    return M


@dataclass(frozen=True, eq=False)
class Joint:
    name: str; digit: str; parent: str; origin: np.ndarray; axis: tuple; limits: tuple


def _joints():
    P, L = CONFIG['spread_pivot_local'], CONFIG['limits']
    for d in DIGITS:
        c = CONFIG['digits'][d]; a, b, _ = c['lengths']
        if d == 'thumb':
            org = [T(c['opposition'], (0, 0, 1), c['yaw'])@T(axis=(0, 1, 0), angle=c['tilt']), T(c['cmc_offset']), T((0, a, 0), (0, 1, 0), c['roll']), T((0, b, 0))]
            lim = [L['thumb'][s] for s in SUFFIX[d]]
        else:
            x, y = c['side']*P['x'], P['y']
            org = [T((c['mcp'][0]+x, c['mcp'][1]+y, c['mcp'][2])), T((-x, -y, 0)), T((0, a, 0)), T((0, b, 0))]
            lim = [L['spread'][d], L['mcp'][d], L['pip'], L['dip']]
        parent = 'palm'
        for i, s in enumerate(SUFFIX[d]):
            yield Joint(f'{d}_{s}', d, parent, org[i], (0, 0, -1) if i == 0 else (-1, 0, 0), tuple(lim[i])); parent = f'{d}_{s}'


_BY = {j.name: j for j in _joints()}
def joints(): return tuple(_BY.values())
def lengths(d): return tuple(CONFIG['digits'][d]['lengths'])


def pose(p=None, check=False):
    q = {n: 0. for n in JOINTS}
    if isinstance(p, str): p = json.loads((ROOT/'config'/'poses.json').read_text())['poses'][p]
    for k, v in (p or {}).items():
        if k in DIGITS: q.update(zip((f'{k}_{s}' for s in SUFFIX[k]), map(float, v)))
        elif k in q: q[k] = float(v)
        else: raise KeyError(k)
    for n, v in q.items():
        lo, hi = _BY[n].limits
        if not isfinite(v) or (check and not lo-1e-6 <= v <= hi+1e-6): raise ValueError(f'{n}={v} outside {lo}..{hi}')
    return q


def frames(p=None):
    """link -> 4x4 link-to-world. Joint frame origin is on its axis; +Y runs to the next joint at zero."""
    q = pose(p); F = {'palm': np.eye(4)}
    for j in joints(): F[j.name] = F[j.parent]@j.origin@T(axis=j.axis, angle=q[j.name])
    return F


_N = {k: np.linalg.inv(v) for k, v in frames().items()}
def delta(p=None): return {k: v@_N[k] for k, v in frames(p).items()}
def tips(p=None):
    F = frames(p); return {d: (F[f'{d}_{SUFFIX[d][3]}']@[0, lengths(d)[2], 0, 1])[:3] for d in DIGITS}


def motor_mount(joint):
    """(carrying link, 4x4 motor frame in that link). Motor frame: +X output, origin 9.55 behind the output face.

    Fingers: spread and DIP motors ride the palm, their places come from config/layout.json. MCP rides the
    spread link, PIP rides the MCP link, both lengthwise. Thumb motors stay direct drive as in s0.2.
    """
    d, s = joint.split('_'); X2Y = T(axis=(0, 0, 1), angle=90)       # motor +X onto link +Y
    if d == 'thumb': return _BY[joint].parent, _BY[joint].origin@T(axis=(0, 1, 0), angle=90. if s == 'opposition' else 0.)
    c = CONFIG['digits'][d]
    if s == 'mcp': return f'{d}_spread', T((-c['side']*CONFIG['spread_pivot_local']['x'], -CONFIG['spread_pivot_local']['y'] - c['d_mcp'] - 9.55, 0))@X2Y
    if s == 'pip': return f'{d}_mcp', T((0, c['lengths'][0] - c['d_pip'] - 9.55, 0))@X2Y
    M = json.loads((ROOT/'config'/'layout.json').read_text())['motors'][joint]
    return 'palm', np.array(M['T_palm_motor'])


def embed(d):
    """Local digit drawing to link frame: identity, or X mirror for a side = -1 digit."""
    return np.diag([float(CONFIG['digits'][d].get('side', 1)), 1., 1., 1.])


def drum_angle(d, q):
    """DIP drum turn in degrees from joint angles, zero at zero pose. Positive pulls the palmar (flexor) wire."""
    r = CONFIG['digits'][d]['r_wire']; s = CONFIG['digits'][d]['side']
    return (r[0]*q[f'{d}_mcp'] + r[1]*q[f'{d}_pip'] + r[2]*q[f'{d}_dip'] - s*.3*np.degrees(sin(radians(q[f'{d}_spread']))))/CONFIG['drum_radius']


LITTLE_BEND_MAX = 1588.      # cable owner, c0.1: palmar wire wrap on the little finger, mm x deg
def rule_breaks(p):
    """Every pose rule this pose breaks, as text. Empty means allowed. A path between two allowed poses is not checked."""
    q = pose(p); out = [f'{j.name} {q[j.name]:.1f} outside {j.limits}' for j in joints() if not j.limits[0]-1e-6 <= q[j.name] <= j.limits[1]+1e-6]
    for a, b in zip(FINGERS, FINGERS[1:]):
        c = q[f'{a}_spread']-q[f'{b}_spread']
        if c > CONFIG['limits']['spread_closing_max']+.02: out.append(f'{a} closes on {b} by {c:.1f} deg, max 1')
    if q['thumb_opposition'] > 83.5: out.append('thumb opposition above 83.5')
    if q['thumb_opposition'] >= 40 and q['thumb_cmc'] < -5: out.append('thumb CMC below -5 with opposition 40 or more')
    w = 5.4*q['little_mcp']+7.7*q['little_pip']+7.2*q['little_dip']
    if w > LITTLE_BEND_MAX: out.append(f'little bend sum {w:.0f} above {LITTLE_BEND_MAX:.0f}')
    for d in ('index', 'ring'):                       # fingertip meets its own knuckle housing only when every bend is near its end
        if q[f'{d}_mcp'] > 85 and q[f'{d}_pip'] > 100 and q[f'{d}_dip'] > 60: out.append(f'{d} tip meets its own housing')
    return out
