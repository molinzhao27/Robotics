"""Removable 8d TPU cap only. Inputs and tools are in thumb_ip coordinates, mm."""
from dataclasses import dataclass
from math import comb

import cadquery as cq
from slim import mechanical_digits as md
from slim.mechanical_shell import box as slab

from audit8d import check, one

CX = 1.0
ROOT = 11.05
END = 27.42
STEP = 24.39


@dataclass(frozen=True)
class Relief:
    # Keep the centre of the pocket, which already reaches Y 27.500.
    tip_y_mm: float = 27.488
    quadratic_per_mm: float = .039
    quartic_per_mm3: float = .0105
    # Offset only the internal vertical drop. Leave the stock base below Z 4.15.
    shoulder_back_mm: float = .060
    shoulder_base_z_mm: float = 4.150


def thumb_half():
    width = md._THUMB_X[1] - md._THUMB_X[0]
    check(abs(width-15.70) < 1e-9 and md.NAIL_GAP == .08 and md.TAPE == .14
          and md.THUMB_FLOOR_MIN_MM == .55 and md.THUMB_L == 28.39, 'different thumb')
    def side(y, t):
        return width/2 * md._thumb_plan(min(md.THUMB_L, y+(md.THUMB_L-END)*t**3))
    return md.nail_half(ROOT, END, .925*width/2, side)


def tip_tool(p):
    """Quartic Y = tip_y - a u² - b u⁴, u = X - 1, no faceting or splines fitted to a mesh."""
    r = 2.25
    a, b = p.quadratic_per_mm*r**2, p.quartic_per_mm3*r**4
    # Substitute u = r (2 t - 1) and convert power to degree-4 Bernstein coefficients.
    power = [p.tip_y_mm-a-b, 4*a+8*b, -4*a-24*b, 32*b, -16*b]
    poles = [(CX-r+2*r*j/4, sum(power[i]*comb(j, i)/comb(4, i) for i in range(j+1)))
             for j in range(5)]
    return (cq.Workplane('XY', origin=(0, 0, 4.09)).moveTo(*poles[0])
            .bezier(poles[1:], includeCurrent=True).lineTo(CX+r, 26.80)
            .lineTo(CX-r, 26.80).close().extrude(2.).val())


def shoulder_tool(p):
    """Continue the native pocket across its coincident step, respecting its wrap and inner arch."""
    half = thumb_half()
    g = md.NAIL_GAP
    def outer(y):
        return half(min(END-.001, max(ROOT+.001, y)))+g if ROOT-g < y < END+g else 0.
    def inner(y):
        w = half(y)
        return max(0., w-(md.NAIL_EDGE_BLUNT_MM+g)*min(1., w/3.))
    wide = md.nail_outline(CX, ROOT-g, END+g, outer, 2., 14.)
    core = md.nail_outline(CX, ROOT, END, inner, 2., 14.)
    # The nail proudness and the seat drop cancel here. Use the same crown and recess.
    check(md._NAIL_PROUD == md.TAPE, 'unexpected proudness')
    arch = md._thumb_cap().translate((0., -md.NAIL_RECESS_Y_MM, -md.THUMB_NAIL_RECESS_Z_MM))
    window = slab(-5., 7., STEP-p.shoulder_back_mm, STEP+.14, p.shoulder_base_z_mm, 5.22)
    return one(wide.intersect(window).cut(arch.intersect(core)), 'invalid shoulder tool')


def relieved(local_cap, params=Relief()):
    """Subtraction only. Return the cap and both tools, including the diagnostic intermediate."""
    a = tip_tool(params)
    b = shoulder_tool(params)
    first = one(local_cap.cut(a), 'tip cut')
    final = one(first.cut(b), 'shoulder cut')
    return final, first, a, b


def nail_plan():
    return md.nail_outline(CX, ROOT, END, thumb_half(), 2., 14.)


def insertion_envelope():
    """Rebuild the OEM lower cut surface and carry its free space straight up to Z 14."""
    half = thumb_half()
    inner = md.nail_outline(CX, ROOT, END, lambda y: max(
        0., half(y)-md.NAIL_EDGE_BLUNT_MM*min(1., half(y)/3.)), 2., 14.)
    underside = md._thumb_cap().translate((0., -md.NAIL_RECESS_Y_MM,
                                            md._NAIL_PROUD-md.THUMB_NAIL_RECESS_Z_MM))
    fm = md.THUMB_FLOOR_MIN_MM+md.TAPE
    check(abs(STEP-(23.70+fm)) < 1e-9, 'unexpected shoulder datum')
    # These are the original guard surfaces. The outer crown is the only omitted clip.
    return one(md.carve(nail_plan(), underside.intersect(inner),
                        slab(-6.10-fm, 6.95+fm, 0., STEP, -8., 4.02+md.CLEAR+fm, .6),
                        slab(-20., 20., 0., 30., -10., md._THUMB_Z0+.14+fm),
                        md.cyl_x(0., md.CHILD_R+fm),
                        slab(-20., 20., 0., ROOT+md.CUTICLE_FLAT_MM, -10., 15.)),
               'lift envelope')
