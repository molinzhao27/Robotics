"""One printed bridge over the index wires, in index_mcp bone-local mm.

-X faces the thumb, +Y runs MCP to PIP, +Z is the back of the hand. The stock
cheek, metal bone and wires stay as they are. Only the palm-side cheek screw
changes, from M1.6x4 to M1.6x10.
"""
from __future__ import annotations

from functools import lru_cache

import cadquery as cq
import numpy as np

from slim import links
from slim.architecture import stack
from slim.profile import frames
from slim.wiring import routes, shapes

JOINT, TARGET = 'index_mcp', 'index_pip'
GAP = .40                                   # designed air to every swept wire
WIRE_OUT = routes.WIRE_X - routes.OD / 2    # -10.68, constant through the sweep
INNER = WIRE_OUT - GAP                      # -11.08
WALL = 1.00
OUTER = INNER - WALL                        # -12.08
FLOOR = links.SPLIT - links.FLOOR           # -3.55, the cheek screw floor
SCREW_Y, SCREW_Z = links._cheek_fixings(JOINT, TARGET)
FIT = .10                                   # to the throat wall, and over the relieved lands
TAB = links.CHEEK_THROAT_R - FIT            # half width of both feet
SCREW = 10.
SEAT = links.SPLIT + 2.20 - SCREW           # under head; keeps the stock 2.20 engagement
RIB_X = WIRE_OUT + routes.OD + GAP          # -9.65, nearest the inner side of the wires
TOP = 9.37
PALM = -8.5                                 # palm face, inside the 8.9 joint seat
HOOK_X = -7.4                               # how far both long edges wrap the cheek
RIB_Z = 6.1                                 # rib foot on the rounded cheek shoulder
Y0, Y1 = 12.5, 37.2


def _yz(points, x0, x1) -> cq.Shape:
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0).val()


def cheek_form(offset: float = FIT) -> cq.Shape:
    """The cheek's own rounded outer section, grown by the fit gap."""
    ring = links._section(5., links.REAR - offset, 5., -links.BOTTOM - offset, links.TOP + offset, 3.2 + offset)
    return cq.Solid.extrudeLinear(ring, [], cq.Vector(0, 40., 0))


@lru_cache(maxsize=1)
def guard() -> cq.Shape:
    y, z, back = SCREW_Y, SCREW_Z, INNER - .2
    outline = [(Y0, -6.6), (Y0 + 1.2, PALM), (30.5, PALM), (Y1, -5.2), (Y1, 5.6), (Y1 - 1., 6.4),
               (31.5, TOP), (Y0 + 1., TOP), (Y0, TOP - 1.)]
    plate = cq.Workplane(obj=_yz(outline, OUTER, INNER)).faces('<X').edges().chamfer(.4).val()
    # Every edge below clears the swept wires and then follows the cheek.
    palm = _yz([(Y0 + .4, -6.8), (Y0 + 1.2, PALM), (30.5, PALM), (35., -6.2), (35., -4.4), (33., -4.15),
                (29., -3.4), (Y0 + .4, -3.4)], back, HOOK_X)
    post = _yz([(34.3, 4.1), (Y1, 4.1), (Y1, 5.6), (Y1 - 1., 6.4), (34.3, 7.6)], back, HOOK_X)
    roof = _yz([(Y0 + 1., 8.57), (31.5, 8.57), (31.5, TOP), (Y0 + 1., TOP)], back, HOOK_X)
    rib = _yz([(Y0 + 1., RIB_Z), (31.5, RIB_Z), (31.5, 8.7), (Y0 + 1., 8.7)], RIB_X, HOOK_X)
    edges = palm.fuse(post, roof, rib).cut(cheek_form())
    # Two feet reach the cheek screw floors. They are the seating datums.
    foot = stack.axial(back, FLOOR, TAB, y, -z).fuse(links._box(back, FLOOR, y - TAB, y + TAB, PALM, -z))
    tab = links._box(RIB_X, FLOOR, y - TAB, y + TAB, z + 1.45, TOP)
    body = plate.fuse(edges, foot, tab)
    body = body.cut(stack.axial(OUTER - 1., SEAT, 1.50, y, -z), stack.axial(SEAT - 1., 0., .90, y, -z))
    return links._solid(body)


def screw() -> cq.Shape:
    return stack._screw(SCREW, SEAT, False).translate((0, SCREW_Y, -SCREW_Z))


def world(shape: cq.Shape, p='neutral') -> cq.Shape:
    return links.place(shape, frames(p)[JOINT])


def dense(lines, step=.2):
    """Centreline points at an even pitch."""
    out = []
    for w in lines:
        d = np.r_[0., np.cumsum(np.linalg.norm(np.diff(w, axis=0), axis=1))]
        t = np.arange(0., d[-1], step)
        out.append(np.stack([np.interp(t, d, w[:, i]) for i in range(3)], 1))
    return np.concatenate(out)


def wires(name: str, p) -> np.ndarray:
    """Solved wire centres of one loom, in this bone's frame."""
    T = np.linalg.inv(frames(p)[JOINT])
    return dense(shapes.world(p)[name]) @ T[:3, :3].T + T[:3, 3]


def sweep(mcp=None, pip=None):
    """(pose, loom, points) for both looms beside this bone over their full travel."""
    for q in np.arange(-5., 95.1, 2.5) if mcp is None else mcp:
        yield {JOINT: float(q)}, 'loom_index_pip', wires('loom_index_pip', {JOINT: float(q)})
    for q in np.arange(0., 110.1, 5.) if pip is None else pip:
        yield {TARGET: float(q)}, 'loom_index_dip', wires('loom_index_dip', {TARGET: float(q)})
