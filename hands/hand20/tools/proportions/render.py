"""True-scale orthographic pictures and outlines straight from triangles. No perspective, no smoothing."""
from __future__ import annotations

import numba as nb
import numpy as np

# Picture right, picture up, toward the viewer
VIEWS = {'back': np.array([[1., 0, 0], [0, 1, 0], [0, 0, 1]]),      # thumb on the left
         'side': np.array([[0., 0, 1], [0, 1, 0], [-1, 0, 0]])}     # from the thumb side, back of the hand on the right
LIGHT = np.array([-.42, .50, .76])


@nb.njit(cache=False)
def _fill(t, w, h, light):
    z = np.full((h, w), -np.inf, np.float32)
    s = np.zeros((h, w), np.float32)
    for k in range(len(t)):
        x0, y0, z0, x1, y1, z1, x2, y2, z2 = t[k].ravel()
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if area == 0:
            continue
        ax, ay, az, bx, by, bz = x1 - x0, y1 - y0, z1 - z0, x2 - x0, y2 - y0, z2 - z0
        nx, ny, nz = ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx
        g = (nx * light[0] + ny * light[1] + nz * light[2]) / np.sqrt(nx * nx + ny * ny + nz * nz)
        if nz < 0:
            g = -g
        lo, hi = max(0, int(np.ceil(min(x0, x1, x2) - .5))), min(w - 1, int(np.floor(max(x0, x1, x2) - .5)))
        for j in range(max(0, int(np.ceil(min(y0, y1, y2) - .5))), min(h - 1, int(np.floor(max(y0, y1, y2) - .5))) + 1):
            for i in range(lo, hi + 1):
                x, y = i + .5, j + .5
                a = ((x1 - x) * (y2 - y) - (x2 - x) * (y1 - y)) / area
                b = ((x2 - x) * (y0 - y) - (x0 - x) * (y2 - y)) / area
                c = 1 - a - b
                if a >= -1e-9 and b >= -1e-9 and c >= -1e-9:
                    d = a * z0 + b * z1 + c * z2
                    if d > z[j, i]:
                        z[j, i] = d
                        s[j, i] = g
    return z, s


def raster(tri, view, box, px=.1):
    """Depth and light per pixel. box is (left, right, low, high) in mm, row 0 is the lowest."""
    x0, x1, y0, y1 = box
    q = tri.reshape(-1, 3) @ VIEWS[view].T
    q[:, 0] = (q[:, 0] - x0) / px
    q[:, 1] = (q[:, 1] - y0) / px
    return _fill(q.reshape(-1, 3, 3), round((x1 - x0) / px), round((y1 - y0) / px), LIGHT / np.linalg.norm(LIGHT))


def outline(mask, box, px=.1, least=2.):
    """Outer and inner edges of a mask as mm paths. Specks under `least` mm2 are dropped."""
    from contourpy import contour_generator
    from shapely.geometry import LineString, Polygon
    m = np.pad(mask, 1).astype(float)
    out = []
    for line in contour_generator(z=m).lines(.5):
        if len(line) > 3 and Polygon(line).area * px * px >= least:
            p = np.array(LineString(line).simplify(.6).coords)
            out.append(np.column_stack([(p[:, 0] - .5) * px + box[0], (p[:, 1] - .5) * px + box[2]]))
    return out


def shade(z, s, base=(1., 1., 1.), px=.1):
    """Soft white picture with alpha. Creases read from depth steps."""
    from scipy.ndimage import gaussian_filter
    on = np.isfinite(z)
    f = np.where(on, z, np.nanmin(np.where(on, z, np.nan)) if on.any() else 0.)
    dip = np.clip(gaussian_filter(f, 1.2 / px) - f, 0, 4)               # hollows go darker
    g = np.clip(.60 + .40 * np.clip(s, 0, 1) - .055 * dip, .3, 1)
    return np.dstack([*(g * b for b in base), on.astype(float)]).astype(np.float32)
