"""Portable path resolution, A1 reference import, and solid helpers. Never writes outside its cache/output dirs.

Contour root resolution order:
  1. $CONTOUR_ROOT
  2. Nearest ancestor containing config/profile.json (when integrated as hand20/contour/metal/)
  3. Sibling contour/ directory relative to any ancestor
"""
from __future__ import annotations
import json, os, sys
from pathlib import Path
sys.dont_write_bytecode = True

HERE = Path(__file__).resolve().parent


def _find_contour() -> Path:
    candidates = []
    if os.environ.get('CONTOUR_ROOT'):
        candidates.append(Path(os.environ['CONTOUR_ROOT']))
    for p in HERE.parents:
        candidates.append(p)
        candidates.append(p / 'contour')
    for p in candidates:
        if (p / 'config' / 'profile.json').exists():
            return p
    raise FileNotFoundError('Could not locate Contour root (set CONTOUR_ROOT)')


CONTOUR = _find_contour()
for _p in (str(CONTOUR / 'digit' / 'src'), str(CONTOUR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import cadquery as cq
import numpy as np
from shapely import affinity
from shapely.geometry import Point, Polygon, box as rect
from shapely.ops import unary_union
import digit as A1

PROFILE = json.loads((CONTOUR / 'config' / 'profile.json').read_text())
LAYOUT = json.loads((CONTOUR / 'config' / 'layout.json').read_text())
FINGERS = ('index', 'middle', 'ring', 'little')
cyl, box = A1.cyl, A1.box


def rod(p, d, r, L):
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, L, cq.Vector(*map(float, p)), cq.Vector(*map(float, d))))


def cone(p, d, r0, r1, L):
    return cq.Workplane(obj=cq.Solid.makeCone(r0, r1, L, cq.Vector(*map(float, p)), cq.Vector(*map(float, d))))


def add(*s):
    out = None
    for k in s:
        if k is not None:
            out = k if out is None else out.union(k)
    return out


def rrect(y0, y1, hx=8.8, hz=8.6, r=2.2):
    """Rounded A1 sleeve section, extruded along Y."""
    return box(-hx, hx, y0, y1, -hz, hz).edges('|Y').fillet(r)


def prism_x(poly, x0, x1):
    """Extrude a shapely (y, z) polygon along X."""
    out = None
    for g in (poly.geoms if hasattr(poly, 'geoms') else [poly]):
        g = g.simplify(.004)
        k = cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(list(g.exterior.coords)[:-1]).close().extrude(x1 - x0)
        out = k if out is None else out.union(k)
    return out


def swept(poly, lo, hi, grow, step=1.5):
    """Area a parent outline (y, z) covers in the child frame while the child flexes lo..hi."""
    n = int(np.ceil((hi - lo) / step)) + 1
    return unary_union([affinity.rotate(poly, a, origin=(0, 0)) for a in np.linspace(lo, hi, n)]).buffer(grow, quad_segs=6)
