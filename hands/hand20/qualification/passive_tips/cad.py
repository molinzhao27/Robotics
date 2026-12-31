"""Parametric CAD for the optional 5-tip swept companion kit (passive fit hand).

Drops directly onto the passive fit hand (slim/mockup) using the exact M3 hinge
tongue, stops, Ø3.4 axle bore, and Slim distal reach:
  - On live Option C (`L3_middle >= 28.0 mm`): lofts the verified independent
    `verification/fingertips/option_c.py` outer silhouette (matching `slim/mockup/cad.py`
    `_tip_option_c` station-for-station, supporting both `full` and `short` roles)
    and pairs it with the sculpted thumb tip (`passive_thumb_tip`, L3 = 28.396 mm).
  - On historic s0.2 (`L3_middle < 28.0 mm`): preserves the historic Panel A loft.

Note: `slim/mockup/cad.py` imports `_apply_tongue` from this module; therefore this
module MUST NOT import `slim.mockup` at module scope (zero circular imports).
"""
from __future__ import annotations

import hashlib
import json
import sys
from dataclasses import dataclass
from math import cos, pi, radians, sin, sqrt
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf
from OCP.OSD import OSD_Parallel, OSD_ThreadPool

OSD_Parallel.SetUseOcctThreads_s(True)
OSD_ThreadPool.DefaultPool_s().Init(1)

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'

if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from slim import mechanical_digits as MD
from slim import profile as P
from slim.mechanical_shell import nail_plan_prism, soft_ellipse_wire

FIT = json.loads((MOCKUP / 'fit.json').read_text())
RI, RC, RP = FIT['inradius'], FIT['circumradius'], FIT['pocket_radius']
TH = FIT['tongue'] / 2.0        # 3.2 mm half-tongue (fits 6.8 mm fork slot)
B = 70.0
UPRIGHT = np.array([[1., 0., 0., 0.], [0., 0., -1., 0.], [0., 1., 0., 0.], [0., 0., 0., 1.]])
# Flat bed cut at y = -6.05 mm: touches both the r=6.9 hub and the chamfered 134-deg
# stop foot so both start directly on z_bed = 0 with zero air-starts and >= 4.35 mm wall
# below the Ø3.4 axle bore.
BED_Y = -6.05
FLARE_SLOPE = 1.15              # ~49 deg overhang from vertical (self-supporting in 0.20 mm PETG)

DIGITS = ('index', 'middle', 'ring', 'little', 'thumb')
DISTAL_JOINTS = {d: ('thumb_ip' if d == 'thumb' else f'{d}_dip') for d in DIGITS}
PART_NAMES = {d: f'passive_{d}_tip' for d in DIGITS}


@dataclass
class TipPiece:
    name: str
    digit: str
    link: str
    shape: cq.Shape
    down: np.ndarray            # 4x4 rotation placing print face on bed (z_bed=0)
    mark: str


def _place(s: cq.Shape, T: np.ndarray) -> cq.Shape:
    t = gp_Trsf()
    t.SetValues(*np.asarray(T, float)[:3].ravel().tolist())
    return s.moved(cq.Location(t))


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def _cx(r, x0, x1, y=0., z=0.):
    return cq.Solid.makeCylinder(r, x1 - x0, cq.Vector(x0, y, z), cq.Vector(1, 0, 0))


def _prism_yz(pts, x0, x1):
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0).val()


def _sector(a0, a1, x0, x1, r=12.):
    n = max(2, int((a1 - a0) / 30) + 1)
    a = np.radians(np.linspace(a0, a1, n + 1))
    k = r / cos((a[1] - a[0]) / 2)
    return _prism_yz([(0, 0), *((k * cos(t), k * sin(t)) for t in a)], x0, x1)


def _one(s: cq.Shape, name: str) -> cq.Shape:
    solids = [x for x in s.clean().Solids()]
    if len(solids) != 1:
        raise ValueError(f'{name}: expected 1 solid, got {len(solids)} ({[round(x.Volume(), 2) for x in solids]})')
    return solids[0]


def _lobe(x0, x1, facets):
    s = _cx(RC, x0, x1).intersect(_box(x0, x1, -RC, RC, -RI, RI))
    for sy, sz in facets:
        k = RI + sqrt(RC ** 2 - RI ** 2)
        s = s.cut(_prism_yz([(sy * k, 0), (sy * B, 0), (sy * B, sz * B), (0, sz * B), (0, sz * k)], x0 - 1, x1 + 1))
    return s


def _wedge(side, alpha, x0, x1):
    a = radians(alpha)
    return _prism_yz([(0, 0), (side * B * cos(a), -B * sin(a)), (side * B, -B * 1.2), (0, -B * 1.2)], x0, x1)


def _split_tongue_alpha(limits):
    room = 180.0 - limits[1] - FIT['stop_past_limit_deg'] - 4.0
    f = min(room / 2.0, 90.0)
    return min(room - f, 60.0)


def _apply_tongue(body: cq.Shape, joint: str) -> cq.Shape:
    """Cut exact passive fit-hand tongue, fork-pocket clearance, stops, and Ø3.4 bore."""
    lo, hi = P._BY_NAME[joint].limits
    alpha = _split_tongue_alpha((lo, hi))
    a0, a1 = FIT['stop_sector_deg']
    m = FIT['stop_past_limit_deg']

    # Ensure full tongue hub material inside |x| <= TH so stops and axle wall are never starved,
    # stopping cleanly at y = 10.6 mm (inside the fork pocket) so the distal dorsal contour is seamless.
    tongue_blank = _lobe(-TH, TH, [(-1, 1)]).fuse(_box(-TH, TH, 0.0, 10.6, -RI + 0.5, RI - 1.2))
    s = body.fuse(tongue_blank)

    keep = _box(-TH, TH, -B, B, -B, B)
    end = _box(-B, B, -B, 0.0, -B, B).fuse(_wedge(1.0, alpha, -B, B))
    s = s.cut(end.fuse(_cx(RP, -B, B)).cut(keep))

    # Self-supporting ~49-deg proximal shoulder flare outside |x| <= TH so upright
    # printing (+Y = UP) widens smoothly from the 6.4 mm tongue to full tip width
    # with zero floating shelves while leaving x=0 (Panel A medial curve) untouched.
    y_base = RP - 0.05
    pts_pos = [(TH, y_base), (TH, -B), (B, -B), (B, y_base + (B - TH) / FLARE_SLOPE)]
    pts_neg = [(-TH, y_base), (-TH, -B), (-B, -B), (-B, y_base + (B - TH) / FLARE_SLOPE)]
    flare_pos = cq.Workplane('XY', origin=(0, 0, -B)).polyline(pts_pos).close().extrude(2 * B).val()
    flare_neg = cq.Workplane('XY', origin=(0, 0, -B)).polyline(pts_neg).close().extrude(2 * B).val()
    s = s.cut(flare_pos).cut(flare_neg)

    # Stop notch and Ø3.4 axle bore (exact slim/mockup/cad.py spec).
    notch = _sector(a0 + lo - m, a1 + hi + m, -TH, TH).cut(_cx(FIT['stop_inner'], -TH - 1, TH + 1))
    mid = end.intersect(keep).cut(_lobe(-B, B, [(-1, 1)])).fuse(notch)
    s = s.cut(mid).cut(_cx(FIT['hole'] / 2.0, -B, B))

    # Flat bed land at y = BED_Y (-6.65 mm) so hub and 134-deg stop start on z_bed = 0.
    s = s.cut(_box(-B, B, -B, BED_Y, -B, B))
    return s


def _finger_outer(digit: str, z_shift: float = 0.0) -> cq.Shape:
    """Exact approved Panel A outer fingertip loft from y=8.5 to exact L3."""
    L = P.lengths(digit)[2]
    y0 = 8.5
    y_nose = L - min(8.2, 0.72 * (L - 12.10))
    ys = [
        *np.linspace(y0, 12.30, 4)[:-1],
        *np.linspace(12.30, y_nose, 5)[:-1],
        *[y_nose + (L - y_nose) * sin(radians(a)) for a in (0, 12, 24, 35, 46, 56, 65, 73, 80, 85, 88.5, 90.0)],
    ]
    wires = []
    for i, y in enumerate(ys):
        yf = float(y)
        if i == len(ys) - 1:
            # Close cleanly at exact y = L with tiny rounded rollover lip at z_apex.
            x0, x1, zd, zu, nd, np_ = MD._tip_outer_section(digit, L, L - 0.03, inset=0.0)
            cx = 0.5 * (x0 + x1)
            zm = 0.5 * (zd + zu)
            wires.append(soft_ellipse_wire(L, cx - 0.35, cx + 0.35, zm - 0.14 + z_shift, zm + 0.14 + z_shift, nd, np_, samples=28))
        else:
            x0, x1, zd, zu, nd, np_ = MD._tip_outer_section(digit, L, yf, inset=0.0)
            wires.append(soft_ellipse_wire(yf, x0, x1, zd + z_shift, zu + z_shift, nd, np_, samples=28))
    return cq.Solid.makeLoft(wires, ruled=True)


def _finger_nail_relief(digit: str) -> cq.Shape:
    """One-piece +0.14 mm proud nail67 dorsal crown relief (no separate glued insert)."""
    L = P.lengths(digit)[2]
    w_frac, y_cuticle, y_reveal, _, w_sc, _ = MD._NAIL_SPEC[digit]
    y_tip = L - y_reveal
    y_mid = 0.5 * (y_cuticle + y_tip)
    x0_vis, x1_vis, _, _, _, _ = MD._tip_outer_section(digit, L, y_mid, inset=0.0)
    cx_nail = 0.5 * (x0_vis + x1_vis)
    nail_w = w_frac * (x1_vis - x0_vis)

    def _max_hw(y_val: float) -> float:
        return 0.86 * MD._pchip_hw(MD._PLAN_Y_MID, MD._PLAN_HW_MID, MD._map_y_to_middle(min(y_val, L), L), 0.92) * w_sc

    prism = nail_plan_prism(cx_nail, nail_w / 2.0, y_cuticle, y_tip, z0=2.5, z1=14.0, max_hw_fn=_max_hw)
    nail_outer = _finger_outer(digit, z_shift=MD._NAIL_PROUD)
    return nail_outer.intersect(prism)


def _is_option_c() -> bool:
    return float(P.lengths('middle')[2]) >= 28.0


def _option_c_finger_outer(digit: str, short: float = 0.0) -> cq.Shape:
    """Option C outer fingertip loft matching slim/mockup/cad.py:_tip_option_c station-for-station."""
    from verification.fingertips.option_c import load_option_c_reference

    ref = load_option_c_reference(digit, verify_digests=True)
    L_ref = float(ref.L3_mm)
    L = float(P.lengths(digit)[2]) - float(short)
    apex_z = float(ref.apex_z_mm)
    y_root = 11.0
    scale_y = (L - y_root) / max(1.0, L_ref - y_root)

    ys = np.array([
        11.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0,
        *(y for y in (26.0, 27.0, 28.0) if y < L_ref - 1.2),
        L_ref - 1.2, L_ref - 0.5, L_ref - 0.12,
    ], dtype=float)
    ys = np.unique(np.clip(ys, 11.0, L_ref - 0.08))
    zd, zp = ref.eval_envelope_z(ys)
    nz, _ = ref.eval_nail(ys)
    zd_out = np.where(np.isfinite(nz), np.maximum(zd, nz), zd)
    hw = ref.eval_plan_half_width(ys)
    stations = [
        (round(float(y), 3), round(float(a), 3), round(float(b), 3), round(float(w), 3))
        for y, a, b, w in zip(ys, zd_out, zp, hw)
        if np.isfinite(a) and np.isfinite(b) and np.isfinite(w)
    ]

    first_st = stations[0]
    wires = [
        soft_ellipse_wire(8.5, -first_st[3], first_st[3], first_st[2], first_st[1],
                          n_dorsal=2.2, n_palmar=2.1, samples=28),
    ]
    for y_s, zd_s, zp_s, hw_s in stations:
        y_mapped = y_root + (y_s - y_root) * scale_y
        if y_mapped >= L - 0.05:
            continue
        wires.append(soft_ellipse_wire(y_mapped, -hw_s, hw_s, zp_s, zd_s,
                                       n_dorsal=2.2, n_palmar=2.1, samples=28))
    wires.append(soft_ellipse_wire(L, -0.35, 0.35, apex_z - 0.14, apex_z + 0.14,
                                   n_dorsal=2.2, n_palmar=2.1, samples=28))
    return cq.Solid.makeLoft(wires, ruled=True)


def build_finger_tip(digit: str, short: float = 0.0) -> TipPiece:
    joint = DISTAL_JOINTS[digit]
    if _is_option_c():
        body = _option_c_finger_outer(digit, short=short)
        mark = f'{digit[0].upper()}4C' if short == 0.0 else f'{digit[0].upper()}4CS'
    else:
        body = _finger_outer(digit, z_shift=0.0).fuse(_finger_nail_relief(digit))
        mark = f'{digit[0].upper()}4S'
    s = _apply_tongue(body, joint)
    name = PART_NAMES[digit] if short == 0.0 else f'passive_{digit}_tip_short'
    return TipPiece(name, digit, joint, _one(s, name), UPRIGHT, mark)


def _thumb_section(y: float, L: float, z_shift: float = 0.0):
    """Approved thumb distal outer cross-section combining dorsal cap and sculpted palmar sweep.

    Matches Slim thumb_ip_pad sole (z = -6.6 mm through y = 18.0 mm, sweeping up
    smoothly to dorsal-biased apex at (L = 28.396, z = +3.25 mm)) and Plate
    thumb dorsal shell (z_up = 6.35 -> 3.25 mm, cx = 1.0 -> 0.5 mm, w = 8.6 -> 0).
    """
    y0, y_nose = 8.5, 20.4
    v = float(np.clip((y - 12.6) / max(1.0, L - 12.6), 0.0, 1.0))
    u = float(np.clip((y - y_nose) / max(1.0, L - y_nose), 0.0, 1.0))
    cx = 1.0 - 0.5 * v if y >= 12.6 else 1.0 * max(0.0, (y - y0) / (12.6 - y0))
    w_base = 8.6 - 0.5 * v
    w = max(0.35, w_base * ((1.0 - u ** 2.35) ** (1.0 / 2.35)))
    z_apex = 3.25
    z_up = z_apex + (6.35 - 0.85 * (v ** 1.35) - z_apex) * ((1.0 - u ** 2.4) ** (1.0 / 2.4))
    # Palmar sweep: full sole -6.6 through y = 17.5, smooth convex peel-up to z_apex at y = L.
    if y <= 17.5:
        z_dn = -6.60
    else:
        t = float(np.clip((y - 17.5) / max(1.0, L - 17.5), 0.0, 1.0))
        # Smooth convex curve (matches thumb_pad_sculpt: (-6.6 at 18) -> (-2.9 at 23.8) -> (+3.25 at L))
        z_dn = -6.60 + (z_apex + 6.60) * (1.0 - (1.0 - t ** 1.65) ** 0.72)
    if z_up <= z_dn + 0.28:
        mid = 0.5 * (z_up + z_dn)
        z_up, z_dn = mid + 0.14, mid - 0.14
    return cx - w, cx + w, z_dn + z_shift, z_up + z_shift


def _thumb_outer(z_shift: float = 0.0, short: float = 0.0) -> cq.Shape:
    L = float(P.lengths('thumb')[2]) - float(short)   # 28.396 mm full, 26.396 mm short
    y0, y_nose = 8.5, 20.4 - 0.5 * float(short)
    ys = [
        *np.linspace(y0, 12.6, 4)[:-1],
        *np.linspace(12.6, y_nose, 5)[:-1],
        *[y_nose + (L - y_nose) * sin(radians(a)) for a in (0, 14, 28, 41, 53, 64, 73, 81, 86, 88.5, 90.0)],
    ]
    wires = []
    for i, y in enumerate(ys):
        yf = float(y)
        if i == len(ys) - 1:
            wires.append(soft_ellipse_wire(L, 0.15, 0.85, 3.10 + z_shift, 3.40 + z_shift, n_dorsal=2.20, n_palmar=2.15, samples=28))
        else:
            x0, x1, zd, zu = _thumb_section(yf, L, z_shift=z_shift)
            wires.append(soft_ellipse_wire(yf, x0, x1, zd, zu, n_dorsal=2.20, n_palmar=2.15, samples=28))
    return cq.Solid.makeLoft(wires, ruled=True)


def _thumb_nail_relief(short: float = 0.0) -> cq.Shape:
    L = float(P.lengths('thumb')[2]) - float(short)
    visible_w = 16.8
    nail_w = 0.81 * visible_w
    y_cuticle, y_tip, cx_nail = 13.4, L - 0.75, 0.75

    def _max_hw(y_val: float) -> float:
        v = float(np.clip((y_val - 12.6) / max(1.0, L - 12.6), 0.0, 1.0))
        u = float(np.clip((y_val - (20.4 - 0.5 * float(short))) / max(1.0, L - (20.4 - 0.5 * float(short))), 0.0, 1.0))
        return 0.86 * (8.6 - 0.5 * v) * ((1.0 - u ** 2.35) ** (1.0 / 2.35))

    prism = nail_plan_prism(cx_nail, nail_w / 2.0, y_cuticle, y_tip, z0=2.8, z1=12.0, max_hw_fn=_max_hw)
    return _thumb_outer(z_shift=MD._NAIL_PROUD, short=short).intersect(prism)


def build_thumb_tip(short: float = 0.0) -> TipPiece:
    body = _thumb_outer(z_shift=0.0, short=short).fuse(_thumb_nail_relief(short=short))
    s = _apply_tongue(body, 'thumb_ip')
    name = PART_NAMES['thumb'] if short == 0.0 else 'passive_thumb_tip_short'
    mark = 'T4S' if short == 0.0 else 'T4SS'
    return TipPiece(name, 'thumb', 'thumb_ip', _one(s, name), UPRIGHT, mark)


def build_all(short: float = 0.0) -> dict[str, TipPiece]:
    out = {d: build_finger_tip(d, short=short) for d in ('index', 'middle', 'ring', 'little')}
    out['thumb'] = build_thumb_tip(short=short)
    return out


def source_hash() -> str:
    h = hashlib.sha256((HERE / 'cad.py').read_bytes() + (MOCKUP / 'fit.json').read_bytes())
    h.update((HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes())
    opt_c = HAND20 / 'verification' / 'fingertips' / 'data' / 'option_c_reference.json'
    if _is_option_c() and opt_c.is_file():
        h.update(opt_c.read_bytes())
    return h.hexdigest()


if __name__ == '__main__':
    for d, p in build_all().items():
        bb = p.shape.BoundingBox()
        print(f'{p.name:20s} valid={p.shape.isValid()} vol={p.shape.Volume()/1000:.2f}cc '
              f'y=[{bb.ymin:.2f},{bb.ymax:.3f}] (L3={P.lengths(d)[2]:.3f}) '
              f'x=[{bb.xmin:.2f},{bb.xmax:.2f}] z=[{bb.zmin:.2f},{bb.zmax:.2f}]')
