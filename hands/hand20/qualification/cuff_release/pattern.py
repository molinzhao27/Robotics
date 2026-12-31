"""Where the skirt's openings meet the collar, drawn full size as one flat strip. Units are mm. A reference, not a cutting pattern:
as a closed loop this skirt and cord cannot pass the powered hand (see check.passing)."""
from __future__ import annotations
import numpy as np
from slim import palm as SP
from . import collar as C

EASE, WRAP, RUN, BOND = .95, 5., 11.5, 5.    # cut shorter than the wrist, fold round the cord, free length, bond to the glove
LOOP = dict(target=300.)                    # mm a closed line must pass: relaxed `rest` hand from beyond all tips, 284.49 from donning159 plus 3 %, rounded up
GUARD = 2.5                                 # mm of each wrist opening lost to the bar tack at its end
OPENINGS = dict(screw=(4.5, .8, 10.2), key=(3.6, .8, 6.))       # half width, start and end above the cord


def around(n=4001):
    """Skirt middle line round the neck from the little-finger side over the back. Position along it and x, z."""
    i = C.NECK_IN - C.SKIRT / 2; a, b, r = C.W / 2 - i, C.H / 2 - i, C.R - i; P = [(a, 0.)]
    for cx, cz, t0 in ((a - r, b - r, 0), (r - a, b - r, 90), (r - a, r - b, 180), (a - r, r - b, 270)): P += [(cx + r * np.cos(np.radians(t)), cz + r * np.sin(np.radians(t))) for t in np.linspace(t0, t0 + 90, 200)]
    P = np.array(P + [(a, 0.)]); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; u = np.linspace(0, s[-1], n)
    return u, np.c_[np.interp(u, s, P[:, 0]), np.interp(u, s, P[:, 1])]


def strip():
    """Length, height and openings as (x0, x1, y0, y1), measured from the lower left corner."""
    s, P = around(); k = lambda x, z: float(s[np.argmin(np.hypot(P[:, 0] - x, P[:, 1] - z))]); low = P[:, 1].min(); holes = []
    for at, w in [(k(P[:, 0].min(), .3), 'key'), *((k(x, low), 'screw') for x, _ in sorted(SP.CUFF_XY))]:
        h, y0, y1 = OPENINGS[w]; holes.append((w, (at - h) * EASE, (at + h) * EASE, WRAP + y0, WRAP + y1))
    return dict(length=float(s[-1]) * EASE, height=WRAP + RUN + BOND, holes=holes, cord=float(2 * (C.W + C.H) - 8 * _cord_in() - (8 - 2 * np.pi) * (C.R - _cord_in())) * EASE)


def _cord_in(): return C.FLOOR_IN - (C.CORD + 2 * C.SKIRT) / 2


def svg():
    q = strip(); L, H, m = q['length'], q['height'], 12.; y = lambda v: m + H - v
    line = lambda v, d, c: f'<path d="M{m:.2f} {y(v):.2f}h{L:.2f}" stroke="{c}" stroke-dasharray="{d}"/>'
    holes = ''.join(f'<rect x="{m + a:.2f}" y="{y(d):.2f}" width="{b - a:.2f}" height="{d - c:.2f}" rx="1.5"/>' for _, a, b, c, d in q['holes'])
    text = lambda x, v, t: f'<text x="{x:.2f}" y="{v:.2f}">{t}</text>'; W, T = L + 2 * m, H + 2 * m + 22
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.2f}mm" height="{T:.2f}mm" viewBox="0 0 {W:.2f} {T:.2f}"><rect width="100%" height="100%" fill="#fff"/><g fill="none" stroke="#111" stroke-width=".25">'
            f'<rect x="{m:.2f}" y="{m:.2f}" width="{L:.2f}" height="{H:.2f}"/>{holes}{line(WRAP, "2 1", "#2F7FB5")}{line(WRAP + RUN, "2 1", "#C4561F")}<path d="M{m:.2f} {T - 12:.2f}h50m0 -2v4m-50 -4v4"/></g>'
            f'<g font-family="Helvetica,Arial,sans-serif" font-size="3" fill="#111">{text(m, m - 3, "REFERENCE, DO NOT CUT. Openings for the collar key and two screws.")}{text(m, m + H + 5, "Closed, this skirt and its cord cannot pass the hand. Use the current sewing pattern.")}'
            f'{text(m + 53, T - 11, "This line must measure 50 mm")}</g></svg>\n')
