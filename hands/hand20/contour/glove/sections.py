"""Digit and palm cross-sections as smooth functions of arc station.

Digit frame: canonical link frame (wire on -X), +Y distal, +Z dorsal, mm. Station s = 0 at MCP (CMC for the
thumb); bones lie end to end. A section is an asymmetric superellipse
    R^2 = ((|x-x0|/w)^n + (|z-zm|/h)^n)^(2/n),   surface: R^2 = 1 - u
where u runs 0..1 from the last joint to the fingertip, so the closing end keeps finite curvature.
On the last bone the medial curve is the approved Panel A curve, scaled to the bone length.
"""
from __future__ import annotations
import json
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator, UnivariateSpline, make_interp_spline
from contour.layout import frames as fr
from contour.tip import curves as tip

HERE = Path(__file__).resolve().parent
STEP = .05                                   # table pitch, mm
COLS = ('x0', 'w', 'zm', 'h', 'nd', 'np', 'beta', 'u', 'twist')
BUMP_ANGLE, BUMP_WIDTH = 132., 34.           # keeper-pin shoulder, degrees from +X towards +Z
PA_L3 = 26.187
ROOT = (-13., -5.)                           # station where a finger, or the thumb, starts to taper into the palm
# Plan half-width on the middle fingertip. Slimmer than the Slim guide near the joint: Contour knuckle pitch is 21.5.
PLAN_Y = np.array([0., 5., 10.5, 14.5, 17.5, 20.6, 23., 25., PA_L3])


def smoother(t):
    t = np.clip(t, 0, 1); return t**3*(10-15*t+6*t*t)


def thumb_twist(s):
    """Radians. The metacarpal section turns into the rolled MCP hinge frame along its length."""
    return np.radians(fr.CONFIG['digits']['thumb']['roll'])*smoother((np.asarray(s)+6)/(fr.lengths('thumb')[0]+4))


def shape():
    return json.loads((HERE/'config'/'shape.json').read_text())


@lru_cache
def _medial():
    """Panel A as C2 mid(u) and closing half-depth S(u): z = mid +- S*sqrt(1-u). Refit error is reported by verify."""
    y = np.linspace(0, PA_L3, 1200)[:-1]; zd, zp = tip._smooth_pair(y, tip._OUTER_Y, tip._OUTER_ZD, tip._OUTER_ZP, .92)
    u = y/PA_L3; S = .5*(zd-zp)/np.sqrt(1-u); m = .5*(zd+zp)
    w = np.sqrt(1-u)
    return UnivariateSpline(u, m, s=len(u)*.009**2, k=5), UnivariateSpline(u, S, w=w, s=len(u)*.009**2, k=5)


def panel_a(u):
    """(mid, S) on u in 0..1, held beyond the tip."""
    m, S = _medial(); u = np.clip(u, 0, 1); return m(u), S(u)


def plan(u, controls):
    y = PLAN_Y/PA_L3; ws = np.empty(len(y)); ws[:-1] = np.asarray(controls)/np.sqrt(1-y[:-1]); ws[-1] = ws[-2]*.93
    return make_interp_spline(y, ws, k=3)(np.clip(u, 0, 1))


def spline(s, v, q):
    q = np.clip(q, s[0], s[-1]); return make_interp_spline(s, v, k=3, bc_type='natural')(q)


def table(digit, cfg=None, tip_profile=None):
    """(s0, array[len, 9]) sampled every STEP. `tip_profile` picks the little-finger pulp allowance."""
    c = (cfg or shape())['digits'][digit]; a, b, L = fr.lengths(digit); dip = a+b
    s0 = c['s'][0]; s = np.arange(s0, dip+L+6, STEP); u = np.clip((s-dip)/L, 0, 1.25); close = np.sqrt(np.maximum(1-np.minimum(u, 1), 0))
    cs = np.array(c['s']); g = {k: spline(cs, c[k], s) for k in ('x0', 'w', 'zm', 'h', 'nd', 'np', 'beta')}
    f = smoother((s-dip-c['join'][0])/(c['join'][1]-c['join'][0]))            # shaft controls -> fingertip law
    um = np.minimum(u, 1); m, S = panel_a(um); W = plan(um, c['plan'])
    m = m*c.get('z_scale', 1.); S = S*c.get('z_scale', 1.)
    r = c.get('relief', {}).get(tip_profile if tip_profile in c.get('relief', {}) else c.get('relief_default', ''), None)
    if r:                                                                      # extra pulp only, dorsal line and lip unchanged
        k = np.array(r['u'])
        p = PchipInterpolator(k, r['palmar'])(um); W = W+PchipInterpolator(k, r['lateral'])(um)
        # palmar drop p*sqrt(1-u) shared by mid and depth keeps z_dorsal exact
        m = m-.5*p*close; S = S+.5*p
    sh = np.maximum(close, 1e-6)
    out = np.zeros((len(s), 9))
    lean = np.array(c.get('lean', 0.))*smoother(um)
    out[:, 0] = (1-f)*g['x0']+f*(c.get('tip_x', 0.)+lean+c.get('dip_x', 0.)*(1-smoother(um/c.get('dip_end', .45))))
    out[:, 1] = (1-f)*g['w']/np.maximum(sh, .3)+f*W
    out[:, 2] = (1-f)*g['zm']+f*m
    out[:, 3] = (1-f)*g['h']/np.maximum(sh, .3)+f*S
    e0, e1, eb = c['tip_n']; hug = eb*(1-smoother(um/c.get('hug_end', .42))); out[:, 4] = (1-f)*g['nd']+f*(e0+hug); out[:, 5] = (1-f)*g['np']+f*(e1+hug)
    out[:, 6] = (1-f)*g['beta']; out[:, 7] = u+.8*smoother((ROOT[digit == 'thumb']-s)/(ROOT[digit == 'thumb']-s0))      # the root tapers away inside the palm
    if digit == 'thumb': out[:, 8] = thumb_twist(s)
    return float(s0), out


def implicit(T, x, z):
    """G = R^2 - (1-u), rows of T matched to x, z. Negative inside."""
    dx, dz = x-T[:, 0], z-T[:, 2]; q = np.clip(dz/T[:, 3]+.5, 0, 1); q = q*q*(3-2*q); n = T[:, 5]+q*(T[:, 4]-T[:, 5])
    R = ((np.abs(dx)/T[:, 1])**n+(np.abs(dz)/T[:, 3])**n)**(1/n)
    t = np.degrees(np.arctan2(np.abs(dz), dx))-BUMP_ANGLE
    R = R/(1+T[:, 6]*q*np.exp(-(t/BUMP_WIDTH)**2))
    return R*R-(1-T[:, 7])
