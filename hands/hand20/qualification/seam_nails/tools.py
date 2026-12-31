"""Printed finger forms and placement gauges, cut directly from the locked glove mesh.

Form   the space inside one glove fingertip, as a solid plug on a dowel.
Gauge  a block that drops onto the back of that fingertip. The nail shows through
       its window. It has no undercut, so it lifts straight off.
"""
from __future__ import annotations

import manifold3d as md
import numpy as np
import trimesh
from shapely import affinity
from shapely.geometry import LineString, Polygon, box
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

BACK = -6.          # rear end of the form, mm behind the last finger joint
DOWEL, DOWEL_DEEP = 6.4, 16.
GAP = .25           # air between gauge and knit all round
WINDOW = .30        # air between nail edge and window
WALL = 3.2          # gauge wall outside the finger
BAR = 5.            # gauge bar behind the cuticle
ROOF = 1.6          # least gauge height above the highest point it covers
STEP = .16          # layer height, also the size of every stepped edge

LETTERS = {
    "T": [[(-1, 1), (1, 1)], [(0, 1), (0, -1)]],
    "I": [[(0, 1), (0, -1)], [(-.55, 1), (.55, 1)], [(-.55, -1), (.55, -1)]],
    "M": [[(-1, -1), (-1, 1), (0, -.1), (1, 1), (1, -1)]],
    "R": [[(-.8, -1), (-.8, 1), (.3, 1), (.8, .75), (.8, .25), (.3, 0), (-.8, 0)], [(.1, 0), (.85, -1)]],
    "L": [[(-.75, 1), (-.75, -1), (.85, -1)]],
}


def letter(ch, high, at):
    """Letter in the plane as the reader sees it, strokes .9 wide for a .4 nozzle."""
    k = high / 2 - .45
    g = unary_union([LineString(np.array(s) * [k * .8, k]).buffer(.45) for s in LETTERS[ch]])
    return affinity.translate(g, *at)


def solid(mesh) -> md.Manifold:
    m = md.Manifold(md.Mesh(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32)))
    if m.status() != md.Error.NoError:
        raise ValueError(f"not a closed solid: {m.status()}")
    return m


def mesh(m: md.Manifold) -> trimesh.Trimesh:
    q = m.to_mesh()
    return trimesh.Trimesh(np.asarray(q.vert_properties)[:, :3], np.asarray(q.tri_verts), process=False)


def prism(shape, lo, hi) -> md.Manifold:
    """Straight solid between two heights, from any shapely area."""
    rings = []
    for g in getattr(shape, "geoms", [shape]):
        g = orient(g)               # outside counterclockwise, holes clockwise
        rings += [np.array(r.coords)[:-1] for r in (g.exterior, *g.interiors)]
    cs = md.CrossSection(rings)
    return md.Manifold.extrude(cs, hi - lo).translate([0, 0, lo])


def area(cs: md.CrossSection):
    """The filled outline of a section or projection."""
    return max((Polygon(r) for r in cs.to_polygons() if len(r) > 2), key=lambda g: g.area).buffer(0)


UPRIGHT = np.array([[1., 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]])      # finger y becomes up
FLIP = np.array([[1., 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0]])        # back of the finger faces the bed


class Tip:
    """One fingertip of the glove: the knit, the space inside and the filled outside."""

    def __init__(self, glove):
        g = solid(glove)
        crop = md.Manifold.cube([30, 40, 30]).translate([-15, BACK, -15])
        inside = [c for c in (crop - g).decompose() if self._holds_centre(c)]
        if len(inside) != 1:
            raise ValueError("no single closed space inside the fingertip")
        self.inside = inside[0]
        knit = [c for c in (crop ^ g).decompose()]
        self.knit = max(knit, key=lambda c: c.volume())       # a neighbour may graze the crop
        self.outside = self.inside + self.knit
        self.apex = float(self.outside.bounding_box()[4])

    @staticmethod
    def _holds_centre(c):
        probe = md.Manifold.cube([1, 1, 1], True).translate([0, 12, 0])
        return (c ^ probe).volume() > .99

    def grown(self, gap):
        m = mesh(self.outside)
        m.merge_vertices()
        return solid(trimesh.Trimesh(m.vertices + gap * m.vertex_normals, m.faces, process=False))


def form(tip: Tip, ch: str) -> md.Manifold:
    """Plug in print position: rear face down, fingertip up."""
    up = tip.inside.transform(UPRIGHT).translate([0, 0, -BACK])
    foot = area(up.slice(.02))
    n = 5
    ease = [prism(foot.buffer(-STEP * (n - k)), k * STEP, (k + 1) * STEP) for k in range(n)]
    body = up.trim_by_plane([0, 0, 1], n * STEP)
    for s in ease:
        body += s ^ up
    cx, cy = foot.centroid.x, foot.centroid.y
    r = DOWEL / 2                  # the socket ends in a cone, so its roof needs no support
    body -= (md.Manifold.cylinder(DOWEL_DEEP, r, quality=64)
             + md.Manifold.cylinder(r - .4, r, .4, quality=64).translate([0, 0, DOWEL_DEEP])).translate([cx, cy, 0])
    # Rear face as seen from behind: x right, back of the finger up. On the bed the
    # back of the finger is at -y, so the same letter is flipped top to bottom.
    seen = letter(ch, 4.6, (cx, -cy + DOWEL / 2 + 3.2))
    return body - prism(affinity.scale(seen, 1, -1, origin=(0, 0)), 0, .48)


def seat(grown: md.Manifold, y0) -> tuple[float, md.Manifold]:
    """Lowest height from which the fingertip only narrows upward, plus .3 mm."""
    part = grown.trim_by_plane([0, 1, 0], y0)
    for z in np.arange(-2., 6., .1):
        above = part.trim_by_plane([0, 0, 1], z)
        if above.project().area() - part.slice(z + 1e-3).area() < .1:
            return round(float(z) + .3, 2), part
    raise ValueError("no undercut free height")


def gauge(tip: Tip, rim, ch: str) -> tuple[md.Manifold, dict]:
    """Gauge in finger position. `gauge_print` turns it over for the bed."""
    nail = Polygon(rim[:, :2])
    y0 = nail.bounds[1] - WINDOW - BAR
    grown = tip.grown(GAP)
    z0, part = seat(grown, y0 - .5)
    z1 = float(part.trim_by_plane([0, 0, 1], z0).bounding_box()[5]) + ROOF
    foot = area(part.slice(z0 + 1e-3))
    plan = foot.buffer(WALL).buffer(-1.).buffer(1.)
    plan = plan.intersection(box(-50, y0, 50, 50))
    plan = plan.buffer(-1.2).buffer(1.2)
    body = prism(plan, z0, z1 - 3 * STEP)
    for k in range(3):
        body += prism(plan.buffer(-STEP * (k + 1)), z1 - (3 - k) * STEP, z1 - (2 - k) * STEP)
    # Pushed home the gauge touches the fingertip, GAP further back than drawn here.
    opening = affinity.translate(nail.buffer(WINDOW), 0, GAP)
    body = body - grown - prism(opening, z0 - 1, z1 + 1)
    # Centre marks: the nail's own centre line, cut through both bars.
    c = centre(rim)               # notch tips on the window edge
    for x, y, s in ((c[0][0], opening.bounds[1], -1), (c[1][0], opening.bounds[3], 1)):
        body -= prism(Polygon([(x - .6, y - s * .3), (x + .6, y - s * .3), (x, y + s * 1.1)]), z0 - 1, z1 + 1)
    # On the rear bar beside the notch, read from above with the fingertip pointing away.
    body -= prism(letter(ch, 3.6, (c[0][0] + 4.6, y0 + 2.5)), z1 - .48, z1 + 1)
    parts = body.decompose()
    body = max(parts, key=lambda q: q.volume())
    return body, {"seat_z": z0, "top_z": round(z1, 2), "crumbs_mm3": round(sum(q.volume() for q in parts) - body.volume(), 4)}


def centre(rim):
    """Cuticle and tip points on the nail's middle line."""
    y = rim[:, 1]
    out = []
    for end in (y.min(), y.max()):
        near = rim[np.abs(y - end) < .25]
        out.append(near.mean(0))
    return out


def gauge_print(g: md.Manifold) -> tuple[md.Manifold, np.ndarray]:
    """Gauge upside down on the bed, and the matrix that puts it back on the finger."""
    t = g.transform(FLIP)
    b = t.bounding_box()
    move = np.array([-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2]])
    return t.translate(move), np.linalg.inv(np.vstack([np.c_[FLIP[:, :3], move], [0, 0, 0, 1]]))


FORM_BACK = np.linalg.inv(np.vstack([np.c_[UPRIGHT[:, :3], [0, 0, -BACK]], [0, 0, 0, 1]]))
