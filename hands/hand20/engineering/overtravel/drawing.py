"""Two A3 trial sheets, dimensioned from the solids with the project's draft kernel.

python -m engineering.overtravel.drawing RELEASE/assembly.step --results results.json --out DIR
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from drawings.draft import GREY, INK, STEEL, TEAL, Projector, Sheet, View, fmt, section, write_pdf
from engineering.overtravel import limiter as L
from engineering.overtravel import release as R
from handcad.core import place
from slim import profile as S

X, Y, Z = np.eye(3)
LIMIT = '#C8402F'
STATUS = 'TRIAL ONLY, NOT RELEASED'
NOTE = 'Nominal CAD sizes, drive-local axes. Not made, not tested. Holds no release status.'


def local(solids, joint, names, q=None, child=()):
    """Parts in the joint's own frame, the child side turned to q."""
    I = np.linalg.inv(S.drive_frame(joint))
    D = S.delta({joint: q or 0.})[joint]
    return {n: place(solids[n], I @ D if n in child else I) for n in names}


def sheet(no, title, scale, page):
    return Sheet(no, title, scale, STATUS, page, 2, 'T1', NOTE)


def moved(view, x):
    """The same view, cut at station x."""
    return View(view.right, view.up, view.scale, view.at, X * x)


def cuts(s, view, x, parts, window=(-19, -13, 19, 12)):
    v = moved(view, x)
    for shape, color, fill, hatch in parts:
        s.cut(v, section(shape, v, window), hatch, 45, fill, .25, color)


def arches(solids, res, page=1):
    s = sheet('H20S-OT01', 'Straightening stop, middle finger trial', '5:1 AND 2.5:1', page)
    hlr = Projector('trial', None)
    for i, (j, name) in enumerate(zip(R.MIDDLE, ('MCP', 'PIP', 'DIP'))):
        x0 = 14 + 133 * i
        a, k = L.arch(j), L.kind(j)
        b = a.BoundingBox()
        s.heading(x0, 268, f'{i + 1:02}', f'{name} arch', f'one off, 17-4PH H900, {a.Volume():.0f} mm³')
        side = View(Y, Z, 5, (x0 + 58, 205))
        s.geometry(side, hlr('side', {'a': a}, side), lambda _: (.3, INK))
        s.centre(side((0, 0, 4.2)), side((0, 0, 9.4)))
        o, nrm, u = L.far_face(j)
        x_land = L.LAND_X[k]
        top = L.land_top(j, x_land)
        tip = np.array([0, o[0] + top * u[0], o[1] + top * u[1]])
        back = np.array([0, L.PARENT_Y + L.SEAT, b.zmin])
        s.dim(side, back, tip, 'x', side((0, 0, 8.95))[1] + 7, source=f'{j} arch length at the land top')
        s.dim(side, (0, 0, 0), back, 'x', side((0, 0, 1.4))[1], source=f'{j} rear face to joint axis')
        s.dim(side, (0, b.ymin, 0), (0, b.ymin, b.zmax), 'y', side(back)[0] - 7, source=f'{j} joint axis to crown')
        s.leader(side((0, -6.2, np.sqrt(L.INNER**2 - 6.2**2))), side((0, -2.5, 2.2)), [f'R{L.INNER:.2f} +0.04/0'], 1)
        ey, ez = L.ear(j)
        s.leader(side((0, ey, ez)), side((0, ey + 1.5, 11.6)), ['M1.6x0.35 through'], 1)
        s.text(*side((0, 1.2, .2)), f'Land face {abs(L.stop_angle(j, -1)):g}° off square', 2.5, TEAL)
        end = View(-X, Z, 5, (x0 + 45, 137))
        s.geometry(end, hlr('end', {'a': a}, end), lambda _: (.3, INK))
        s.dim(end, (b.xmin, 0, b.zmin), (b.xmax, 0, b.zmin), 'x', end((0, 0, b.zmin))[1] - 6, source=f'{j} arch width')
        s.dim(end, (x_land, 0, 7), (b.xmax, 0, 7), 'x', end((0, 0, b.zmax))[1] + 5, source=f'{j} land width')
        s.text(x0 + 55, 158, 'Seen from the fingertip.', 2.5, GREY)
        s.text(x0 + 55, 154, f'Land {L.LAND_TALL:g} high, rest of', 2.5, GREY)
        s.text(x0 + 55, 150, f'the end cut back {L.RELIEF:g}.', 2.5, GREY)
        s.text(x0 + 55, 143, 'Rear face and land ±0.05.', 2.5, TEAL)
        s.text(x0 + 55, 139, 'Outer surface from the STEP.', 2.5, TEAL)
        q = L.stop_angle(j, -1)
        parent, child = S._BY_NAME[j].parent, j
        body = 'middle_spread_yoke' if k == 'mcp' else f'{parent}_link'
        P = local(solids, j, (body, f'{child}_link'), q, (f'{child}_link',))
        v = View(Y, Z, 2.5, (x0 + 58, 95))
        xs = x_land + .25
        s.heading(x0, 124, f'{i + 4:02}', f'At the stop, {fmt(q)}°', f'section X {xs:g}, 2.5:1')
        cuts(s, v, xs, [(P[body], STEEL, '#E3E8EC', 1.6), (P[f'{child}_link'], INK, '#C9D6E4', 1.6), (a, LIMIT, '#F2B8AC', None)], (-16, -13, 19, 9.9))
        s.circle(v((0, 0, 0)), L.BARREL * 2.5, .18, GREY)
        s.text(v((0, 0, 0))[0], v((0, 0, 0))[1] - 1, 'motor', 2.5, GREY, 'middle')
        st, bo, be = res['strength'][j], res['bounds'][j], res['bench'][j]
        rows = [('Travel limit, back', f"{L.LIMITS[j][0]:g}°"),
                ('Touches first at', f"{be['as_drawn']['back']['angle_deg']:.2f}°"),
                ('Stops at, gaps closed', f"{be['seated']['back']['angle_deg']:.2f}°"),
                ('Worst case after machining', f"{bo['worst_case_deg']:.2f}° each way"),
                ('Extra turn at 0.90 N·m', f"{st['turn_deg']:.2f}°"),
                ('Arch first yield', f"{st['first_yield_Nm']['arch_H900']:.2f} N·m"),
                ('Finger link first yield', f"{st['first_yield_Nm']['child_neck']:.2f} N·m")]
        s.table(x0, 55, [('MIDDLE ' + name, 0, 'l'), ('', 82, 'r')], rows, 4.3)
    return s


def folding(solids, res, page=2):
    s = sheet('H20S-OT02', 'PIP folding stop and changed MCP cheek', '5:1 AND 2.5:1', page)
    j, hlr = 'middle_pip', Projector('trial', None)
    b = L.bar(j)
    bb = b.BoundingBox()
    s.heading(14, 268, '01', 'Bar', f'one off, printed PETG, {b.Volume():.0f} mm³')
    side = View(Y, Z, 6, (112, 278))
    s.geometry(side, hlr('side', {'a': b}, side), lambda _: (.3, INK))
    s.dim(side, (0, bb.ymin, bb.zmin), (0, bb.ymax, bb.zmin), 'x', side((0, 0, bb.zmin))[1] - 7, source='bar length in Y')
    s.dim(side, (0, bb.ymin, bb.zmin), (0, bb.ymin, bb.zmax), 'y', side((0, bb.ymin, 0))[0] - 7, source='bar height')
    p, c = L.facets(j)
    s.text(14, 196, f'Wedge {c - L.PAST - p:.1f}°, dovetail {L.FOOT_DEEP:g} deep', 2.5, TEAL)
    s.text(14, 191.5, f'neck {L.FOOT_NECK:g}, root {L.FOOT_WIDE:g}, {L.SLOT:g} print gap round it', 2.5, TEAL)
    low = View(X, Y, 6, (150, 287))
    s.geometry(low, hlr('low', {'a': b}, low), lambda _: (.3, INK))
    s.dim(low, (bb.xmin, bb.ymin, 0), (bb.xmax, bb.ymin, 0), 'x', low((0, bb.ymin, 0))[1] - 6, source='bar width in X')
    s.dim(low, (L.BAR_LAND, bb.ymin, 0), (bb.xmax, bb.ymin, 0), 'x', low((0, bb.ymin, 0))[1] - 13, source='bar land width')
    s.text(116, 186, 'Print with X upright. Seen from the back of the hand.', 2.5, GREY)
    ch = L.trial_cheek(j, place(solids['middle_mcp_cheek'], np.linalg.inv(S.drive_frame(j))))
    s.heading(222, 268, '02', 'Changed MCP cheek', 'released print plus one blind slot, 2.5:1')
    face = View(Y, Z, 2.5, (345, 235))
    s.geometry(face, hlr('face', {'a': ch}, face), lambda _: (.25, INK))
    f = L._foot(j, L.SLOT).BoundingBox()
    s.leader(face((0, f.center.y, f.center.z)), (300, 206), ['Dovetail slot, open at the metal face,', f'{-1.75 - f.xmin:.2f} deep. Removes 16.7 mm³.'], -1)
    s.text(222, 194, 'Print on its flat metal-facing side, like the release.', 2.5, GREY)
    s.heading(14, 160, '03', 'How it is held', 'sections through the joint, 2.5:1')
    names = ('middle_mcp_link', 'middle_pip_link', 'middle_pip_cheek')
    for i, (q, x, label) in enumerate(((110., -4., 'X –4, dovetail in the cheek'), (110., 5., 'X 5, at the 110° limit'), (113., 5., 'X 5, at the 113° stop'))):
        P = local(solids, j, names, q, names[1:])
        v = View(Y, Z, 2.5, (66 + 132 * i, 122))
        cuts(s, v, x, [(P[names[0]], STEEL, '#E3E8EC', 1.6), (ch, STEEL, '#EADFC8', 1.6), (P[names[1]], INK, '#C9D6E4', 1.6),
                       (P[names[2]], INK, '#EBCFA8', 1.6), (b, LIMIT, '#F2B8AC', None)], (-19, -16, 12, 10))
        s.circle(v((0, 0, 0)), L.BARREL * 2.5, .18, GREY)
        s.text(v((0, 0, 0))[0], 152, label, 2.7, INK, 'middle')
    w, be = res['bounds'][j]['bar'], res['bench'][j]
    rows = [('Travel limit, folding', '110°'), ('Touches first at', f"{be['as_drawn']['bend']['angle_deg']:.2f}°"),
            ('Stops at, gaps closed', f"{be['seated']['bend']['angle_deg']:.2f}°"),
            ('Metal stop without the bar', f"{be['without']['bend']['angle_deg']:.2f}°"),
            ('Worst case, print and metal', f"{w['worst_case_deg']:.2f}° each way"),
            ('Force at 0.90 N·m', f"{w['force_N']:.0f} N on {w['land_mm2']:.1f} mm²"),
            ('Mean pressure', f"{w['mean_pressure_MPa']:.1f} MPa")]
    s.table(14, 62, [('PIP FOLDING', 0, 'l'), ('', 92, 'r')], rows, 4.3)
    s.heading(140, 62, '04', 'Fit order')
    s.paragraph(148, 56, [
        '1  Take out the MCP cheek and the near dorsal ear screw at each joint.',
        '2  Slide the bar foot into the new cheek from its metal face, then screw the cheek back on.',
        '3  Set each arch on the barrel top against the parent face. Hold it with one M1.6x6 in place of the M1.6x4.',
        '4  Turn the finger by hand to both ends of travel. Nothing may touch before the limit.',
        'Neither the screw nor the dovetail carries stop load. Do not run a joint into a stop under power.'], 2.6)
    return s


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', type=Path)
    p.add_argument('--results', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    solids, res = R.read_step(a.step), json.loads(a.results.read_text())
    sheets = [arches(solids, res), folding(solids, res)]
    a.out.mkdir(parents=True, exist_ok=True)
    for q in sheets:
        q.svg(a.out / f'{q.number}.svg')
        print(q.number, 'faults:', q.faults())
    write_pdf(a.out / 'H20S-overtravel-trial.pdf', sheets)
    (a.out / 'dimensions.json').write_text(json.dumps({q.number: q.measured for q in sheets}, indent=1) + '\n')


if __name__ == '__main__':
    main()
