"""What the flat film has to do on the finger, and how hard that pulls at the glue.

`placed`  flat film pressed on the straight finger.
`curled`  the same film if it followed the skin the CAD draws for a bent finger.
          The CAD skin is a drawn shape, not a stress solution, so this is an upper
          guide to the movement, not a forecast.
"""
from __future__ import annotations

import numpy as np
from shapely.geometry import Polygon

from qualification.seam_nails.flatten import cut_line, flat_nail, resample
from qualification.seam_nails.tools import centre

# Stiffness in MPa, thickness in mm, Poisson. TPU: Covestro lists 5 to 7 MPa at 50 % strain
# for white Platilon U 4251, so 10 to 14 on average up to there. Small strains are stiffer:
# 25 is our assumption. Polycarbonate 2300 is a usual handbook value. Neither is measured.
FILMS = {"TPU 0.10": (25., .10, .45), "polycarbonate 0.10": (2300., .10, .37)}
SUPPLIER_PEEL = 9.7             # N per 25 mm, 3M 91022 on silicone, 90 degrees, 24 h, aluminium backing


def _strain(uv, xyz, f):
    """Two stretches minus 1 for every triangle, flat -> finger, large first."""
    a, b, c = (uv[f[:, k]] for k in range(3))
    flat = np.stack([b - a, c - a], 2)
    a, b, c = (xyz[f[:, k]] for k in range(3))
    s = np.linalg.svd(np.stack([b - a, c - a], 2) @ np.linalg.inv(flat), compute_uv=False)
    return s - 1


def _peak(values, area, share=.95):
    """Value not exceeded over `share` of the area. Single slivers at the rim do not count."""
    k = np.argsort(values)
    return float(values[k][np.searchsorted(np.cumsum(area[k]) / area.sum(), share)])


def _pull(e, film):
    """Elastic energy per area read as a peel force, N per 25 mm of edge."""
    E, t, nu = film
    return 25 * .5 * E * t / (1 - nu**2) * (e[:, 0]**2 + e[:, 1]**2 + 2 * nu * e[:, 0] * e[:, 1])


def fine(rim):
    """The same outline with many more points. `centre` averages the points near each end, and the
    180 of `flat_nail` can put one more on one side, which moved the notches by .1 mm."""
    return resample(rim, 20 * len(rim))


def pattern(nail) -> dict:
    r = flat_nail(nail)
    r["cut"], r["shift"] = cut_line(r["flat"])
    # The gauge notches point at these two places on the rim. Same places on the flat film.
    move = np.array(Polygon(r["cut"]).centroid.coords[0]) - Polygon(r["flat"]).centroid.coords[0]
    r["marks"] = centre(fine(r["rim"]))
    r["flat_marks"] = []
    for m in r["marks"]:
        near = np.linalg.norm(r["rim"] - m, axis=1)
        k = np.argsort(near)[:2]                        # the mark lies on the rim between two points
        w = 1 / np.maximum(near[k], 1e-6)
        r["flat_marks"].append((w[:, None] * r["flat"][k]).sum(0) / w.sum() + move)
    return r


def _height(at, of):
    """Smooth height of a bent nail at new places. One polynomial over the rippled CAD edge."""
    def terms(u):
        x, y = 2 * u.T - 1
        return np.stack([x**i * y**j for i in range(9) for j in range(9 - i)], 1)
    k = np.linalg.lstsq(terms(of[0]), of[1], rcond=None)[0]
    miss = np.abs(terms(of[0]) @ k - of[1])
    if np.sqrt((miss**2).mean()) > .015 or miss.max() > .1:
        raise ValueError(f"bent nail is not smooth, fit misses by {miss.max():.3f} mm")
    return terms(at) @ k


def study(rest: dict, bent: dict) -> dict:
    """Strain and pull of the straight-finger pattern, on the straight and the bent finger."""
    f, w, q = rest["faces"], rest["area"], rest["xyz"]

    def unit(r):
        lo, hi = r["rim"][:, :2].min(0), r["rim"][:, :2].max(0)
        return (r["xyz"][:, :2] - lo) / (hi - lo), lo, hi
    # Same place on the nail in both poses: same share of its outline box seen from above.
    (u, *_), (v, lo, hi) = unit(rest), unit(bent)
    curled = np.c_[lo + u * (hi - lo), _height(u, (v, bent["xyz"][:, 2]))]
    out = {}
    for name, xyz in (("placed", q), ("curled", curled)):
        e = _strain(rest["uv"], xyz, f)
        out[name] = {"stretch_peak_pct": round(100 * _peak(e[:, 0], w), 1),
                     "squeeze_peak_pct": round(100 * _peak(-e[:, 1], w), 1),
                     "stretch_worst_spot_pct": round(100 * _peak(e[:, 0], w, .995), 1),
                     "squeeze_worst_spot_pct": round(100 * _peak(-e[:, 1], w, .995), 1),
                     "pull_N_per_25mm": {n: round(_peak(_pull(e, m), w, .99), 2) for n, m in FILMS.items()}}
    out["pattern_longer_when_curled_mm"] = round(float(np.ptp(bent["cut"][:, 1]) - np.ptp(rest["cut"][:, 1])), 2)
    return out
