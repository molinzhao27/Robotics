"""Anatomically sculpted tapered fingertip shapes for HAND20 Slim (s0.2).

Built directly from the user-approved HAND20 Slim Panel A medial profile
(PCHIP midline + sqrt(1-u) weighted half-depth closure) and asymmetric
transverse oval (exp 2.18 dorsal / 2.05 palmar distally, smoothly blending
from a protective rounded-rect collar around the tongue pocket and M1.6
screws):
- Near-straight, subtly arched dorsal nail line with a narrow satin nail-plate
  crown and discreet <= 0.15 mm self-supporting U-arched cuticle transition.
- Long gentle convex palmar peel-up rising smoothly to a dorsally biased soft
  rollover lip (~74-78% dorsal bias; never conical, centered pod, or spike).
- Adaptive 0.20 mm slide-on bridged pocket matched to nonfunctional 45-deg
  distal/+X palmar tongue bevels so true 3D PETG wall stays >= 0.92 mm on all
  four fingers while remaining strictly inside the frozen outer glove curve.
- Widened Ø3.00 mm (r=1.50) finger tip screw counterbores for plain T4 2.5 mm
  OD driver clearance even under -0.20 mm/side PETG shrinkage, with >= 0.85 mm
  true 3D wall on little and >= 1.40 mm on index/middle/ring.

Drive-local mm: +X output/lateral, +Y distal (print up), +Z dorsal (UP).
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from math import cos, pi, sin

import cadquery as cq
import numpy as np
from scipy.interpolate import PchipInterpolator

# Finger tip datums matching slim.links (s0.2).
FINGER_TIP_START = 12.30
FINGER_ALLOWANCE = 2.0
FINGER_TONGUE_Z = 1.30
FINGER_SLIDE = 0.20
# Widened from 1.40 (Ø2.80) to 1.50 (Ø3.00) so a plain T4 2.5 mm OD driver
# clears even under -0.20 mm/side PETG print shrinkage (Ø2.60 actual).
FINGER_TIP_CBORE_R = 1.50
# Bridged pocket ceiling ramp (45 deg) closing the 3.00 mm slot to a 2.40 mm
# flat bridge at y = tongue_end + slide + 0.30 (shorter than thumb's 3.60 mm).
FINGER_POCKET_RAMP = 0.30

# Each finger has two distal lengths. The profile's L3 is the finished skin length.
# The metal length sizes the root, tongue, pocket, tip screws and cup groove, and
# stays put when the skin grows. A longer L3 only adds printed nose past the screws.
METAL_L3 = {"index": 24.610, "middle": 26.187, "ring": 23.857, "little": 21.455}
LONG_L3 = {"index": 28.110, "middle": 29.687, "ring": 27.607, "little": 25.455}


def metal_length(length: float) -> float:
    """Metal length behind a finished finger L3, for the metal length itself too.

    The two sets overlap (long little 25.455 lies between index and middle metal),
    so a length is matched exactly. An unknown one raises instead of guessing a size.
    """
    for digit, metal in METAL_L3.items():
        if min(abs(length - metal), abs(length - LONG_L3[digit])) < 5e-4:
            return metal
    raise ValueError(f"No finger metal is defined for L3 = {length:g} mm. "
                     "Add it to METAL_L3 / LONG_L3 in slim.tipshape.")


def distal_tongue_bevels(length: float) -> tuple[float, float, float, float]:
    """Return (end_bevel, side_bevel_pos_x, plan_chamf_pos_x, plan_chamf_neg_x) in mm.

    Nonfunctional 45-deg distal (+Y) and +X palmar bevels plus plan chamfers on
    the 7075-T6 tongue (matched by exact 0.20 mm perpendicular slide offsets in
    finger_tip_pocket):
    - index, middle, ring: preserve >= 1.039 mm full-thickness metal wall around
      both M1.6 taps while opening total 3D pocket-to-glove room on middle from
      1.176 mm to 1.948 mm.
    - little (tip44/little42): 0.55 mm distal palmar bevel + 1.45 mm plan
      chamfers, keeping 0.795 mm (-X) / 0.851 mm (+X) nominal tap ligament over
      z in [-0.60, +1.25] (0.515 mm at z=-1.22, 0.455 mm at z=-1.30) and
      0.924 mm true 3D PETG wall.
    """
    length = metal_length(length)
    if length < 22.0:        # little (L3=21.455): 1.45 plan chamfer + 0.55 distal palmar bevel
        return (0.55, 0.00, 1.45, 1.45)
    if length < 24.2:        # ring   (L3=23.857)
        return (1.20, 0.65, 2.60, 2.25)
    if length < 25.0:        # index  (L3=24.610)
        return (1.50, 0.65, 2.80, 2.35)
    return (1.60, 0.65, 2.95, 2.40)  # middle (L3=26.187)


def distal_tongue(
    length: float,
    w: float,
    tongue_end: float,
    tongue_z: float = FINGER_TONGUE_Z,
) -> cq.Shape:
    """Machined 7075-T6 distal tongue with nonfunctional palmar +Y and +X bevels.

    Uniform along Y on the +X edge and monotonically shrinking toward +Y on the
    distal end so the printed tip slides straight on along -Y with zero undercut.
    """
    end_bevel, side_bevel_pos_x, plan_pos, plan_neg = distal_tongue_bevels(length)
    x0_t, x1_t, y0_t = -4.90, w - 1.50, 12.02
    c_neg = tongue_end - plan_neg
    c_pos = tongue_end - plan_pos
    tongue = (
        cq.Workplane("XY", origin=(0.0, 0.0, -tongue_z))
        .polyline([
            (x0_t, y0_t), (x0_t, c_neg), (x0_t + plan_neg, tongue_end),
            (x1_t - plan_pos, tongue_end), (x1_t, c_pos), (x1_t, y0_t),
        ])
        .close()
        .extrude(2.0 * tongue_z)
        .val()
    )
    if end_bevel > 0.0:
        cut_end = (
            cq.Workplane("YZ", origin=(-10.0, 0.0, 0.0))
            .polyline([
                (tongue_end - end_bevel, -tongue_z),
                (tongue_end - end_bevel, -tongue_z - 0.5),
                (tongue_end + 1.0, -tongue_z - 0.5),
                (tongue_end + 1.0, -tongue_z + end_bevel),
                (tongue_end, -tongue_z + end_bevel),
            ])
            .close()
            .extrude(20.0)
            .val()
        )
        tongue = tongue.cut(cut_end)
    if side_bevel_pos_x > 0.0:
        cut_px = (
            cq.Workplane("XZ", origin=(0.0, y0_t - 0.5, 0.0))
            .polyline([
                (x1_t - side_bevel_pos_x, -tongue_z),
                (x1_t - side_bevel_pos_x, -tongue_z - 0.5),
                (x1_t + 1.0, -tongue_z - 0.5),
                (x1_t + 1.0, -tongue_z + side_bevel_pos_x),
                (x1_t, -tongue_z + side_bevel_pos_x),
            ])
            .close()
            .extrude(-(tongue_end - y0_t + 2.0))
            .val()
        )
        tongue = tongue.cut(cut_px)
    return tongue.clean()


def finger_tip_pocket(
    length: float,
    w: float,
    tongue_end: float,
    tongue_z: float = FINGER_TONGUE_Z,
    slide: float = FINGER_SLIDE,
    ramp: float = FINGER_POCKET_RAMP,
) -> cq.Shape:
    """Adaptive slide-on pocket with exact 0.20 mm perpendicular offset on all faces.

    Tracks the beveled distal tongue with zero undercut along -Y and closes via
    short 0.30 mm 45-deg relief ramps to a tight flat bridge (1.20-2.40 mm span).
    """
    end_bevel, side_bevel_pos_x, plan_pos, plan_neg = distal_tongue_bevels(length)
    x0_t, x1_t = -4.90, w - 1.50
    x0_p, x1_p = x0_t - slide, x1_t + slide
    h = tongue_z + slide  # 1.50 mm
    y_flat = tongue_end + slide
    y_bridge = y_flat + ramp
    s2 = 2.0 ** 0.5 - 1.0

    y_bev_bot = tongue_end - end_bevel + slide * s2
    z_bev_tip = -tongue_z + end_bevel - slide * s2
    z_dorsal_bridge = h - ramp
    z_palmar_bridge = min(z_bev_tip + ramp, z_dorsal_bridge - 0.4)

    yz_pts = [(11.5, -h)]
    if end_bevel > 0.0:
        yz_pts.extend([(y_bev_bot, -h), (y_flat, z_bev_tip)])
    else:
        yz_pts.append((y_flat, -h))
    yz_pts.extend([(y_bridge, z_palmar_bridge), (y_bridge, z_dorsal_bridge), (y_flat, h), (11.5, h)])

    pocket = (
        cq.Workplane("YZ", origin=(x0_p, 0.0, 0.0))
        .polyline(yz_pts)
        .close()
        .extrude(x1_p - x0_p)
        .val()
    )
    c_neg_p = tongue_end - plan_neg + slide * s2
    c_pos_p = tongue_end - plan_pos + slide * s2
    pocket = pocket.intersect(
        cq.Workplane("XY", origin=(0.0, 0.0, -3.0))
        .polyline([
            (x0_p, 11.0), (x0_p, c_neg_p), (x0_p + (y_bridge - c_neg_p), y_bridge),
            (x1_p - (y_bridge - c_pos_p), y_bridge), (x1_p, c_pos_p), (x1_p, 11.0),
        ])
        .close()
        .extrude(6.0)
        .val()
    )
    if side_bevel_pos_x > 0.0:
        x_p_bot = x1_t - side_bevel_pos_x + slide * s2
        z_p_side = -tongue_z + side_bevel_pos_x - slide * s2
        cut_pp = (
            cq.Workplane("XZ", origin=(0.0, 11.0, 0.0))
            .polyline([
                (x_p_bot, -h),
                (x_p_bot, -h - 0.5),
                (x1_p + 1.0, -h - 0.5),
                (x1_p + 1.0, z_p_side),
                (x1_p, z_p_side),
            ])
            .close()
            .extrude(-(y_bridge - 10.0))
            .val()
        )
        pocket = pocket.cut(cut_pp)
    return pocket.clean()

# Thumb tip datums matching slim.thumb (s0.2).
THUMB_CORE_X = (-5.8, 6.6)
THUMB_CORE_Z = (-4.4, 4.0)
THUMB_CORE_Y0 = 12.9
THUMB_SOLE = -6.6

# Approved distal transverse section exponents (Panel C).
SEC_EXP_DORSAL = 2.18
SEC_EXP_PALMAR = 2.05


@dataclass(frozen=True)
class FingerTipSpec:
    """Geometric parameters and control stations for one finger PETG distal cap."""
    w: float
    p: float
    d: float
    tongue_end: float
    y0: float
    end: float
    screw_y: float
    chamfer_y: float
    z_apex: float
    cuticle_y: float
    st_y: tuple[float, ...]
    st_zd: tuple[float, ...]
    st_zp: tuple[float, ...]
    st_wy: tuple[float, ...]
    st_wx: tuple[float, ...]
    tip_factor: float = 0.92


def _smooth_pair(
    st_y: np.ndarray,
    hi: np.ndarray,
    lo: np.ndarray,
    y_eval: np.ndarray,
    tip_factor: float = 0.92,
) -> tuple[np.ndarray, np.ndarray]:
    """PCHIP midline + sqrt(1-u) weighted half-depth for smooth finite-radius apex."""
    y0, y1 = float(st_y[0]), float(st_y[-1])
    su = (st_y - y0) / (y1 - y0)
    u = np.clip((np.asarray(y_eval, dtype=float) - y0) / (y1 - y0), 0.0, 1.0)
    root = np.sqrt(1.0 - su[:-1])
    mid_s = 0.5 * (hi + lo)
    dz_s = np.r_[
        0.5 * (hi - lo)[:-1] / root,
        0.5 * (hi[-2] - lo[-2]) / np.sqrt(1.0 - su[-2]) * tip_factor,
    ]
    mid = PchipInterpolator(su, mid_s)(u)
    dz = PchipInterpolator(su, dz_s)(u) * np.sqrt(np.maximum(0.0, 1.0 - u))
    return mid + dz, mid - dz


def _smooth_width(
    st_y: np.ndarray,
    hw: np.ndarray,
    y_eval: np.ndarray,
    tip_factor: float = 0.92,
) -> np.ndarray:
    """PCHIP * sqrt(1-u) plan half-width for softly rounded oval plan end."""
    y0, y1 = float(st_y[0]), float(st_y[-1])
    su = (st_y - y0) / (y1 - y0)
    u = np.clip((np.asarray(y_eval, dtype=float) - y0) / (y1 - y0), 0.0, 1.0)
    rt = np.sqrt(1.0 - su[:-1])
    dx = np.r_[hw[:-1] / rt, hw[-2] / np.sqrt(1.0 - su[-2]) * tip_factor]
    return PchipInterpolator(su, dx)(u) * np.sqrt(np.maximum(0.0, 1.0 - u))


def finger_tip_spec(length: float, allowance: float = FINGER_ALLOWANCE) -> FingerTipSpec:
    """Return approved-curve control stations for a finger distal phalanx length.

    Follows the frozen Panel A hard-core profile (bounded by profile.py's
    R=7.18 tip disc to z_apex=+2.68 mm on index/middle/ring, +2.25 mm on little)
    paired with the adaptive 0.20 mm bridged pocket and beveled distal tongues
    for 0.924-1.072 mm true 3D PETG wall inside the frozen outer glove curve.

    A finished length beyond the metal length stretches only the stations past the
    screws, so the root, pocket walls near the taps and cup groove do not move.
    """
    metal = metal_length(length)
    if length - metal > 5e-4:
        base = finger_tip_spec(metal, allowance)
        end, sy = length - allowance, base.screw_y
        k = (end - sy) / (base.end - sy)
        grow = lambda ys: tuple(y if y <= sy else sy + k * (y - sy) for y in ys)
        return replace(base, end=end, st_y=grow(base.st_y), st_wy=grow(base.st_wy))
    small = length < 22.0
    end = length - allowance
    if small:
        w, p, d, tongue_end = 6.48, 5.70, 5.20, end - 3.05
        z_apex = 2.25
    else:
        w, p, d, tongue_end = 6.98, 6.20, 5.60, end - 3.60
        # +2.68 mm (75.3% dorsal bias) stays strictly inside profile.py's
        # R=7.18 tip bounding disc centered at (end - 6.60, 0) (max +2.81 mm).
        z_apex = 2.68

    y0 = FINGER_TIP_START
    screw_y = max(14.6, (12.2 + tongue_end) / 2.0)
    chamfer_y = tongue_end - 2.2 + FINGER_SLIDE * (2.0 ** 0.5 - 1.0)
    pocket_end = tongue_end + FINGER_SLIDE
    roof_end = pocket_end + (FINGER_TONGUE_Z + FINGER_SLIDE) * 1.03553  # tan(46 deg)
    y_nose = 0.5 * (roof_end + end)

    if small:
        # Little (tip44/little42): 0.55 mm distal palmar bevel, 1.45 mm plan chamfers,
        # adaptive 0.20 mm bridged pocket ending at y = 16.905 (0.924 mm 3D PETG wall).
        y_c = max(chamfer_y, screw_y + 0.55)
        st_y = (y0, screw_y, y_c, pocket_end, roof_end, y_nose, end)
        st_zd = (d, d, d - 0.03, d - 0.22, d - 0.62, d - 1.20, z_apex)
        st_zp = (-p, -p + 0.06, -5.15, -3.28, -1.55, 0.20, z_apex)
        st_wy = (y0, screw_y, y_c, pocket_end, roof_end, y_nose, end)
        st_wx = (w, w, w - 0.06, w - 0.55, w - 1.62, w - 2.90, 0.0)
    elif length < 24.2:
        # Ring (L3=23.857): slightly shorter distal bevel (1.20 mm) to protect
        # 1.04 mm tap wall; keep palmar contour fuller at pocket_end for >= 0.91 mm 3D PETG.
        y_c = max(chamfer_y, screw_y + 0.90)
        st_y = (y0, screw_y, y_c, pocket_end, roof_end, y_nose, end)
        st_zd = (d, d, d - 0.04, d - 0.28, d - 0.68, d - 1.25, z_apex)
        st_zp = (-p, -p + 0.42, -4.38, -2.72, -0.82, 1.05, z_apex)
        st_wy = (y0, screw_y, y_c, pocket_end, roof_end, y_nose, end)
        st_wx = (w, w, w - 0.16, w - 0.92, w - 2.10, w - 3.30, 0.0)
    else:
        # Index / Middle: distal +Y (1.50-1.60 mm) and +X (0.65 mm) palmar tongue
        # bevels + adaptive bridged pocket open total 3D room to 1.948 mm on middle,
        # achieving >= 0.90 mm true 3D PETG AND >= 0.86-0.90 mm true 3D glove room simultaneously.
        y_c = max(chamfer_y, screw_y + 0.90)
        st_y = (y0, screw_y, y_c, pocket_end, roof_end, y_nose, end)
        st_zd = (d, d, d - 0.04, d - 0.28, d - 0.68, d - 1.25, z_apex)
        st_zp = (-p, -p + 0.52, -4.22, -2.52, -0.68, 1.15, z_apex)
        st_wy = (y0, screw_y, y_c, pocket_end, roof_end, y_nose, end)
        st_wx = (w, w, w - 0.22, w - 0.98, w - 2.18, w - 3.35, 0.0)

    # Discreet <= 0.15 mm U-arched cuticle transition sits cleanly past Ø3.00
    # counterbore teardrop roof (screw_y + 2.16 mm).
    cuticle_y = min(end - 2.00, screw_y + 2.40)

    return FingerTipSpec(
        w=w,
        p=p,
        d=d,
        tongue_end=tongue_end,
        y0=y0,
        end=end,
        screw_y=screw_y,
        chamfer_y=chamfer_y,
        z_apex=z_apex,
        cuticle_y=cuticle_y,
        st_y=tuple(float(v) for v in st_y),
        st_zd=tuple(float(v) for v in st_zd),
        st_zp=tuple(float(v) for v in st_zp),
        st_wy=tuple(float(v) for v in st_wy),
        st_wx=tuple(float(v) for v in st_wx),
        tip_factor=0.92,
    )


def _smoothstep(x: float) -> float:
    x = min(max(x, 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)


def finger_station(spec: FingerTipSpec, y: float, inset: float = 0.0) -> dict[str, float]:
    """Evaluate external cross-section envelope at longitudinal station y."""
    y_arr = np.array([float(y)])
    zd, zp = _smooth_pair(
        np.array(spec.st_y),
        np.array(spec.st_zd),
        np.array(spec.st_zp),
        y_arr,
        spec.tip_factor,
    )
    hw = _smooth_width(
        np.array(spec.st_wy),
        np.array(spec.st_wx),
        y_arr,
        spec.tip_factor,
    )
    z_top = min(float(zd[0]), spec.d) - inset
    # Respect profile.py's _TIP_R = 7.18 bounding disc centered at (end - 6.60, 0)
    # so test_bounding_discs_hold_the_solids passes honestly on all 4 fingers.
    dy_disc = max(0.0, float(y) - (spec.end - 6.60))
    if dy_disc > 0.0 and dy_disc < 7.15:
        z_disc_max = (7.15 ** 2 - dy_disc ** 2) ** 0.5 - inset
        z_top = min(z_top, z_disc_max)
    z_bot = max(float(zp[0]), -spec.p) + inset
    wx = max(0.0, min(float(hw[0]), spec.w - 0.015) - inset)

    # Smooth cross-section transition:
    # - Proximally (y <= screw_y + 0.8): fuller rounded-rect superellipse (exp ~ 3.6)
    #   keeps >= 0.86 mm true 3D wall around Ø3.00 T4 counterbores on little
    #   and >= 1.40 mm on index/middle/ring.
    # - Distally (y >= pocket_end): approved anatomical oval (2.18 dorsal / 2.05 palmar)
    #   with gentle dorsal shoulder taper toward the satin nail-plate crown.
    blend = _smoothstep((y - (spec.screw_y + 0.6)) / max(spec.end - spec.screw_y - 2.0, 2.0))
    exp_d = 3.85 + (SEC_EXP_DORSAL - 3.85) * blend
    # Keep palmar cross-section smoothly oval (2.58 -> 2.05) for >= 0.90 mm PETG
    # wall and >= 0.85 mm glove clearance without proximal corner bulge.
    exp_p = 2.58 + (SEC_EXP_PALMAR - 2.58) * blend
    dorsal_ratio = 0.995 - 0.175 * blend

    return {
        "y": float(y),
        "u": float(min(max((y - spec.y0) / (spec.end - spec.y0), 0.0), 1.0)),
        "wx": float(wx),
        "z_bot": float(z_bot),
        "z_top": float(z_top),
        "zc": float(0.5 * (z_top + z_bot)),
        "exp_d": float(exp_d),
        "exp_p": float(exp_p),
        "dorsal_ratio": float(dorsal_ratio),
    }


def _anatomical_wire(
    y: float,
    xc: float,
    wx: float,
    z_bot: float,
    z_top: float,
    exp_d: float = SEC_EXP_DORSAL,
    exp_p: float = SEC_EXP_PALMAR,
    dorsal_ratio: float = 0.90,
    n_pts: int = 20,
) -> cq.Wire:
    """Closed smooth asymmetric cross-section wire in the XZ plane at Y."""
    hz = max(0.5 * (z_top - z_bot), 0.10)
    zm = 0.5 * (z_top + z_bot)
    wx = max(wx, 0.10)

    pts: list[cq.Vector] = []
    for i in range(n_pts):
        th = 2.0 * pi * i / n_pts
        ct = cos(th)
        st = sin(th)
        if st >= 0.0:
            w_local = wx * (1.0 - (1.0 - dorsal_ratio) * (st ** 1.4))
            ax = abs(ct) ** (2.0 / exp_d)
            az = st ** (2.0 / exp_d)
            x = xc + (w_local * ax if ct >= 0.0 else -w_local * ax)
            z = zm + hz * az
        else:
            s_neg = -st
            ax = abs(ct) ** (2.0 / exp_p)
            az = s_neg ** (2.0 / exp_p)
            x = xc + (wx * ax if ct >= 0.0 else -wx * ax)
            z = zm - hz * az
        pts.append(cq.Vector(float(x), float(y), float(z)))

    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)])


def _cuticle_groove(spec: FingerTipSpec) -> cq.Shape:
    """Discreet, <= 0.15 mm self-supporting U-arched cuticle transition on dorsal face."""
    depth = 0.14
    half_len = 0.22
    half_w = 0.54 * spec.w
    arch_fwd = 1.20

    wires: list[cq.Wire] = []
    for t in np.linspace(-1.0, 1.0, 9):
        x = float(half_w * t)
        y_center = spec.cuticle_y + arch_fwd * (t * t)
        st = finger_station(spec, min(y_center, spec.end - 0.5))
        frac = min(abs(x) / max(st["wx"] * st["dorsal_ratio"], 1e-3), 0.94)
        hz = 0.5 * (st["z_top"] - st["z_bot"])
        zm = 0.5 * (st["z_top"] + st["z_bot"])
        z_surf = zm + hz * max(0.0, 1.0 - frac ** st["exp_d"]) ** (1.0 / st["exp_d"])
        fade = max(0.0, 1.0 - (t ** 4))
        d_local = max(0.03, depth * fade)
        hl = max(0.05, half_len * fade)
        pts = [
            cq.Vector(x, y_center - hl, z_surf + 1.8),
            cq.Vector(x, y_center - hl, z_surf + 0.04),
            cq.Vector(x, y_center, z_surf - d_local),
            cq.Vector(x, y_center + hl * 1.4, z_surf + 0.04),
            cq.Vector(x, y_center + hl * 1.4, z_surf + 1.8),
        ]
        wires.append(cq.Wire.makePolygon(pts, close=True))
    return cq.Solid.makeLoft(wires, ruled=True)


def finger_tip_form(length: float, inset: float = 0.0, stations: int = 15) -> cq.Shape:
    """Build the sculpted outer solid for a finger PETG distal cap.

    Uses smooth cosine/sine station spacing (no clustered knots) so OCCT's
    cubic loft is C2 fair with zero ringing/overshoot and valid single solid.
    """
    spec = finger_tip_spec(length)
    longer = length - metal_length(length) > 5e-4
    # Smooth monotonic sine spacing from y0 to end - 0.05 (prevents OCCT loft ringing).
    n_main = max(26 if longer else 22, stations)
    ang = np.linspace(0.0, 1.51, n_main)
    u_vals = 0.996 * (np.sin(ang) / sin(1.51))

    wires: list[cq.Wire] = []
    for u in u_vals:
        y = spec.y0 + float(u) * (spec.end - spec.y0)
        st = finger_station(spec, y, inset=inset)
        if st["wx"] < 0.14 or (st["z_top"] - st["z_bot"]) < 0.22:
            continue
        wires.append(
            _anatomical_wire(
                y=y,
                xc=0.0,
                wx=st["wx"],
                z_bot=st["z_bot"],
                z_top=st["z_top"],
                exp_d=st["exp_d"],
                exp_p=st["exp_p"],
                dorsal_ratio=st["dorsal_ratio"],
            )
        )

    # Smooth rounded soft rollover lip at exact y = spec.end - inset.
    y_tip = spec.end - inset
    st_last = finger_station(spec, spec.end - 0.05, inset=inset)
    wires.append(
        _anatomical_wire(
            y=y_tip,
            xc=0.0,
            wx=max(0.32, 0.42 * st_last["wx"]),
            z_bot=spec.z_apex - 0.15,
            z_top=spec.z_apex + 0.15,
            exp_d=SEC_EXP_DORSAL,
            exp_p=SEC_EXP_PALMAR,
            dorsal_ratio=0.88,
        )
    )

    body = cq.Solid.makeLoft(wires, ruled=True)
    if inset == 0.0 and not longer:  # a longer nose stays fair under the soft cup and nail
        body = body.cut(_cuticle_groove(spec)).clean()
    solids = body.Solids()
    if len(solids) != 1:
        raise ValueError(f"Expected 1 solid for finger tip, got {len(solids)}")
    return solids[0]


def finger_profile_stations(length: float, count: int = 25) -> list[dict[str, float]]:
    """Return measured longitudinal stations (y, width, z_bot, z_top, depth)."""
    spec = finger_tip_spec(length)
    rows = []
    for y in np.linspace(spec.y0, spec.end, count):
        st = finger_station(spec, float(y))
        rows.append({
            "y": round(st["y"], 3),
            "width": round(2.0 * st["wx"], 3),
            "z_bot": round(st["z_bot"], 3),
            "z_top": round(st["z_top"], 3),
            "depth": round(st["z_top"] - st["z_bot"], 3),
            "zc": round(st["zc"], 3),
        })
    return rows


# ---------------------------------------------------------------------------
# Thumb distal PETG core + matching sculpted elastomer pad
# ---------------------------------------------------------------------------

def thumb_core_station(y: float, core_end: float) -> dict[str, float]:
    """Approved-style PCHIP * sqrt(1-u) cross-section for thumb_ip_tip."""
    y0 = THUMB_CORE_Y0
    xc = 0.5 * (THUMB_CORE_X[0] + THUMB_CORE_X[1])  # +0.40
    wx0 = 0.5 * (THUMB_CORE_X[1] - THUMB_CORE_X[0])  # 6.20
    z_bot0, z_top0 = THUMB_CORE_Z  # -4.40, +4.00
    z_apex = 2.20  # Matches PROFILE.md Section 3B (+2.2 mm, 78.6% dorsal bias)

    st_y = np.array([y0, 17.0, 19.6, 20.2, 21.4, 22.6, core_end])
    st_zd = np.array([z_top0, z_top0, z_top0 - 0.05, z_top0 - 0.14, 3.65, 3.15, z_apex])
    st_zp = np.array([z_bot0, z_bot0, -4.25, -3.75, -2.10, -0.15, z_apex])
    st_wx = np.array([wx0, wx0, wx0 - 0.08, wx0 - 0.22, wx0 - 0.92, wx0 - 2.20, 0.0])

    y_arr = np.array([float(y)])
    zd, zp = _smooth_pair(st_y, st_zd, st_zp, y_arr, 0.92)
    hw = _smooth_width(st_y, st_wx, y_arr, 0.92)

    blend = _smoothstep((y - 19.4) / max(core_end - 19.8, 1.5))
    exp_d = 6.00 + (SEC_EXP_DORSAL - 6.00) * blend
    exp_p = 6.00 + (SEC_EXP_PALMAR - 6.00) * blend
    dorsal_ratio = 1.00 - 0.16 * blend

    return {
        "y": float(y),
        "xc": float(xc),
        "wx": float(min(hw[0], wx0)),
        "z_bot": max(min(float(zp[0]), z_apex), z_bot0),
        "z_top": min(float(zd[0]), z_top0),
        "exp_d": float(exp_d),
        "exp_p": float(exp_p),
        "dorsal_ratio": float(dorsal_ratio),
    }


def thumb_core_form(y0: float, core_end: float) -> cq.Shape:
    """Build the sculpted outer solid for the thumb PETG distal core (thumb_ip_tip)."""
    y_start = min(y0, THUMB_CORE_Y0 - 1.0)
    ang = np.linspace(0.0, 1.50, 18)
    y_vals = [y_start] + [
        THUMB_CORE_Y0 + 0.996 * (core_end - THUMB_CORE_Y0) * (sin(float(a)) / sin(1.50))
        for a in ang
    ]

    wires: list[cq.Wire] = []
    for y in y_vals:
        st = thumb_core_station(max(y, THUMB_CORE_Y0), core_end)
        wires.append(
            _anatomical_wire(
                y=y,
                xc=st["xc"],
                wx=st["wx"],
                z_bot=st["z_bot"],
                z_top=st["z_top"],
                exp_d=st["exp_d"],
                exp_p=st["exp_p"],
                dorsal_ratio=st["dorsal_ratio"],
            )
        )

    st_last = thumb_core_station(core_end - 0.06, core_end)
    wires.append(
        _anatomical_wire(
            y=core_end,
            xc=st_last["xc"],
            wx=max(0.35, 0.40 * st_last["wx"]),
            z_bot=2.04,
            z_top=2.36,
            exp_d=SEC_EXP_DORSAL,
            exp_p=SEC_EXP_PALMAR,
            dorsal_ratio=0.88,
        )
    )
    return cq.Solid.makeLoft(wires, ruled=True)


def thumb_pad_sculpt(pad: cq.Shape, end: float, core_end: float) -> cq.Shape:
    """Apply matching asymmetric half-pointy palmar sweep to the thumb soft pad.

    Keeps the full palmar sole (-6.6) through y = 18.0, preserves the +X flank
    crest and exact distal extent (`end`), and sweeps the palmar nose smoothly
    upward into a G1-tangent soft rounded rollover lip (R ~ 1.4 mm, no notch
    or sharp edge) at z_apex = +2.00 mm matching the finger tips.
    """
    z_apex = 2.00
    z_top = THUMB_CORE_Z[1] - 0.80  # +3.20
    # Build smooth palmar + dorsal arcs extending slightly past `end`, then fillet
    # the tip edge to R = 1.40 mm so the nose is strictly G1-tangent and lands at `end`.
    mask = (
        cq.Workplane("YZ", origin=(-15.0, 0.0, 0.0))
        .moveTo(8.0, THUMB_SOLE - 0.5)
        .lineTo(18.0, THUMB_SOLE - 0.5)
        .threePointArc((23.8, -2.9), (end + 0.72, z_apex + 0.35))
        .threePointArc((22.5, z_top + 0.15), (18.0, z_top + 0.5))
        .lineTo(8.0, z_top + 0.5)
        .close()
        .extrude(35.0)
        .edges(">Y")
        .fillet(1.40)
        .val()
    )
    sculpted = pad.intersect(mask).clean()
    solids = sculpted.Solids()
    if len(solids) != 1:
        raise ValueError(f"Expected 1 solid for sculpted thumb pad, got {len(solids)}")
    return solids[0]
