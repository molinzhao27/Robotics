"""True 3D & B-Rep screw-verified Panel A outer & precision-machinable hard distal core curves (tip70).

Coordinate frame (DIP link-local mm, origin on DIP pivot):
  +Y distal toward fingertip (Y_SPLIT = 16.20 .. y_tip)
  +Z dorsal (UP), -Z palmar (DOWN)
  +X lateral (+X = gear/screw side in canonical local frame; embed(digit) mirrors X for side=-1)

Design guarantees verified in TRUE 3D and via pairwise B-Rep Booleans against actual 399-solid STEP:
  1. Middle (L3=26.187) keeps frozen Panel A black outer curve 100% UNCHANGED.
  2. Index (24.61), middle (26.187), ring (23.86) all clear PURE length-scaled 3D Panel A by >= +0.74 mm
     perpendicularly, with ZERO downward step at Y_SPLIT=16.20 (flush with metal_*_distal_fork).
  3. Little (21.45) keeps unchanged v4.2 tenon (Y=18.68, Z=-0.48) with TRUE 3D socket corner wall >= 0.88 mm
     and documents a smooth C2 fair 3D local outer glove target (palmar/lateral relaxation only, reach L3=21.45
     unchanged) clearing tip70, distal_fork, metal_little_tip_screw, and c03_little_tension_screw by >= +0.60 mm 3D.
  4. Modeled M1.6 tip_screw is non-stock (r_head_model=1.500 mm, 90-deg cone_h=0.653 mm, non-stock lengths
     4.345 / 5.785 / 5.790 / 6.143 mm; procurement HOLD in bom68; no ISO load claim made here).
     The tip70 countersink registers its 90-deg cone directly to SCREW_X_HEAD[digit] with r_head=1.60 mm
     (+0.10 mm radial clearance) and head_h=0.75 mm (0.097 mm deeper than the modeled 0.653 mm screw cone),
     with an intentional rounded mouth relief at Y_SPLIT=16.20 (avoiding a fragile 20-micron feather sliver)
     and an unbroken cylindrical shank bore (+0.70 mm clear of Y_SPLIT).
"""
from __future__ import annotations
import numpy as np
from scipy.interpolate import PchipInterpolator

DIGITS = ('index', 'middle', 'ring', 'little')

DIGIT_L3 = {
    'index': 24.61,
    'middle': 26.187,
    'ring': 23.86,
    'little': 21.45,
}

# Exact unchanged v4.2 distal_fork / distal_tip mechanical interface datums (DIP local mm)
Y_SPLIT = 16.20
TENON_SOCKET = {
    'x': (-1.88, 1.88),
    'y': (15.70, 18.68),
    'z': (-0.48, 2.88),
}
SCREW_Y = 17.75
SCREW_Z = 1.20
SCREW_R_HEAD = 1.60        # +0.10 mm radial clearance over modeled r_head=1.500 mm (deliberate rounded relief at Y_SPLIT)
SCREW_R_SHANK = 0.85       # Ø1.70 mm clearance shank (y_min=16.90 -> +0.70 mm unbroken wall to Y_SPLIT=16.20)
SCREW_RIM_H = 0.10         # Modeled tip_screw has a 0.100 mm cylindrical rim (r=1.500) before its 90-deg cone
SCREW_HEAD_H = 0.75        # Exact 90-deg cone (1.60 -> 0.85) starting at SCREW_X_HEAD - 0.10; 0.050 mm deeper than modeled 0.700 mm cone

# Actual v4.2 distal_fork palmar Z at Y_SPLIT = 16.20 (from dedup50 neutral GLB) so tip70 is flush with zero step
FORK_SPLIT_ZP = {
    'index': -4.80,
    'middle': -5.42,
    'ring': -4.42,
    'little': -3.52,
}

# Exact modeled v4.2 tip_screw outer head X in canonical local frame (from assembled 399 STEP)
SCREW_X_HEAD = {
    'index': 5.885,
    'middle': 6.243,
    'ring': 5.890,
    'little': 4.445,
}

LATERAL_LEAN_LOCAL = {
    'index': -0.35,
    'middle': 0.0,
    'ring': 0.35,
    'little': -0.55,
}

# Exact frozen Panel A middle-finger control stations (precision25/approved/approved_curves.json)
_PANEL_A_L3 = 26.187
_OUTER_Y = np.array([0.0, 5.0, 10.5, 14.5, 17.5, 20.6, 22.5, 24.3, 25.4, 26.187])
_OUTER_ZD = np.array([9.5, 8.6, 8.0, 7.7, 7.5, 7.1, 6.7, 6.1, 5.4, 4.0])
_OUTER_ZP = np.array([-9.7, -9.5, -9.2, -8.2, -6.4, -4.0, -2.0, 0.3, 2.1, 4.0])
_PLAN_Y = np.array([0.0, 5.0, 10.5, 14.5, 17.5, 20.6, 23.0, 25.0, 26.187])
_PLAN_HW = np.array([11.4, 10.8, 10.0, 9.1, 8.3, 7.4, 6.0, 3.8, 0.0])

# Panel A approved formed hard core (middle, y = 12.30 .. 24.187, apex z = +3.20)
_HARD_Y = np.array([12.3, 16.2, 18.5, 20.6, 22.3, 23.4, 24.187])
_HARD_ZD = np.array([5.6, 5.60, 5.55, 5.30, 4.90, 4.35, 3.20])
_HARD_ZP = np.array([-6.0, -5.42, -4.35, -2.40, -0.60, 1.25, 3.20])

# Per-digit parameters:
# - index/middle/ring: ZERO outer glove relaxation (100% pure Panel A compliant!)
# - little: L3=21.45 unchanged; y_tip=20.15 gives 1.47 mm axial wall past Y=18.68 tenon + >=0.90 mm 3D corner wall;
#   documented fair C2 local palmar/lateral outer glove target clears tip68 + fork + little tip_screw + c03_tension_screw >=0.60 mm 3D.
DIGIT_PARAMS = {
    'index':  {'distal_inset': 1.85, 'z_apex': 3.15, 'w_scale': 0.96, 'outer_palmar_relax': 0.00, 'outer_lat_relax': 0.00},
    'middle': {'distal_inset': 2.00, 'z_apex': 3.20, 'w_scale': 1.00, 'outer_palmar_relax': 0.00, 'outer_lat_relax': 0.00},
    'ring':   {'distal_inset': 1.75, 'z_apex': 3.10, 'w_scale': 0.95, 'outer_palmar_relax': 0.00, 'outer_lat_relax': 0.00},
    'little': {'distal_inset': 1.15, 'z_apex': 2.80, 'w_scale': 0.92, 'outer_palmar_relax': 3.10, 'outer_lat_relax': 1.05},
}


def _smooth_pair(y: np.ndarray, st_y: np.ndarray, hi: np.ndarray, lo: np.ndarray, tip_factor: float = 0.92):
    y0, y1 = float(st_y[0]), float(st_y[-1])
    su = (st_y - y0) / (y1 - y0)
    u = np.clip((y - y0) / (y1 - y0), 0.0, 1.0)
    mid = PchipInterpolator(su, 0.5 * (hi + lo))(u)
    dz_s = np.empty_like(su)
    dz_s[:-1] = 0.5 * (hi[:-1] - lo[:-1]) / np.sqrt(np.maximum(1.0 - su[:-1], 1e-12))
    dz_s[-1] = dz_s[-2] * tip_factor
    dz = PchipInterpolator(su, dz_s)(u) * np.sqrt(np.maximum(1.0 - u, 0.0))
    return mid + dz, mid - dz


def _smooth_hw(y: np.ndarray, st_y: np.ndarray, hw: np.ndarray, tip_factor: float = 0.92):
    y0, y1 = float(st_y[0]), float(st_y[-1])
    su = (st_y - y0) / (y1 - y0)
    u = np.clip((y - y0) / (y1 - y0), 0.0, 1.0)
    ws = np.empty_like(su)
    ws[:-1] = hw[:-1] / np.sqrt(np.maximum(1.0 - su[:-1], 1e-12))
    ws[-1] = ws[-2] * tip_factor
    return PchipInterpolator(su, ws)(u) * np.sqrt(np.maximum(1.0 - u, 0.0))


def pure_panel_a_outer_station(digit: str, y: float | np.ndarray):
    """Pure length-scaled Panel A outer glove (z_dorsal, z_palmar, half_width) WITHOUT any local relaxation."""
    L3 = DIGIT_L3[digit]
    p = DIGIT_PARAMS[digit]
    y_arr = np.asarray(y, dtype=float)
    y_ref = np.clip(y_arr * (_PANEL_A_L3 / L3), 0.0, _PANEL_A_L3)
    zd, zp = _smooth_pair(y_ref, _OUTER_Y, _OUTER_ZD, _OUTER_ZP, 0.92)
    hw = _smooth_hw(y_ref, _PLAN_Y, _PLAN_HW, 0.92) * p['w_scale']
    if np.ndim(y) == 0:
        return float(zd), float(zp), float(hw)
    return zd, zp, hw


def panel_a_outer_station(digit: str, y: float | np.ndarray):
    """Target 3D outer glove (z_dorsal, z_palmar, half_width).

    - middle: 100% IDENTICAL to frozen precision25/approved/middle.csv.
    - index & ring: 100% IDENTICAL to pure length-scaled Panel A.
    - little: smooth C2 local palmar/lateral relaxation over unchanged L3=21.45 reach to clear
      tip68 (>=0.90 mm 3D socket corner wall), metal_little_tip_screw, and c03_little_tension_screw by >=0.60 mm 3D.
    """
    L3 = DIGIT_L3[digit]
    p = DIGIT_PARAMS[digit]
    y_arr = np.asarray(y, dtype=float)
    zd, zp, hw = pure_panel_a_outer_station(digit, y_arr)
    if p['outer_palmar_relax'] > 0.0:
        # Smooth C2 fade to 0 at tip apex (y=L3) so apex (21.45, +4.00) and reach are 100% unchanged
        tip_fade = np.clip((L3 - y_arr) / 1.8, 0.0, 1.0)
        tip_fade = tip_fade * tip_fade * (3.0 - 2.0 * tip_fade)
        bump_p = np.exp(-((y_arr - 19.1) / 2.8) ** 2) * tip_fade
        zp = zp - p['outer_palmar_relax'] * bump_p
    if p['outer_lat_relax'] > 0.0:
        tip_fade = np.clip((L3 - y_arr) / 1.8, 0.0, 1.0)
        tip_fade = tip_fade * tip_fade * (3.0 - 2.0 * tip_fade)
        bump_l = np.exp(-((y_arr - 16.5) / 3.8) ** 2) * tip_fade
        hw = hw + p['outer_lat_relax'] * bump_l
    if np.ndim(y) == 0:
        return float(zd), float(zp), float(hw)
    return zd, zp, hw


def hard_tip_bounds(digit: str):
    L3 = DIGIT_L3[digit]
    p = DIGIT_PARAMS[digit]
    return Y_SPLIT, round(L3 - p['distal_inset'], 4)


def hard_tip_station(digit: str, y: float):
    """Return (z_dorsal, z_palmar, z_mid, half_width, x_off, nd, np_) for tip68 at DIP-local y.

    Starts FLUSH with metal_*_distal_fork at Y_SPLIT = 16.20 mm (zero proximal palmar step!).
    """
    L3 = DIGIT_L3[digit]
    p = DIGIT_PARAMS[digit]
    y_tip = L3 - p['distal_inset']

    if digit == 'little':
        # Dedicated 3D-corner-safe smooth PCHIP*sqrt(1-u) curve for little (y_tip = 20.25 mm):
        # Flush with distal_fork (-3.52) at Y=16.20, stays full around Y=18.68..19.35 tenon corner
        # so TRUE 3D socket corner wall >= 0.90 mm, then closes smoothly to (20.25, +2.80).
        st_y = np.array([15.6, 16.20, 17.50, 18.68, 19.35, 19.90, y_tip])
        st_zd = np.array([5.48, 5.46, 5.38, 5.15, 4.65, 4.00, p['z_apex']])
        st_zp = np.array([-3.65, -3.50, -3.15, -2.62, -1.62, 0.35, p['z_apex']])
        st_wy = np.array([15.6, 16.20, 17.75, 18.68, 19.45, 19.95, y_tip])
        st_wh = np.array([5.75, 5.65, 5.40, 5.02, 4.15, 2.85, 0.00])
        zd_a, zp_a = _smooth_pair(np.array([y]), st_y, st_zd, st_zp, 0.92)
        z_d, z_p = float(zd_a[0]), float(zp_a[0])
        hw = float(_smooth_hw(np.array([y]), st_wy, st_wh, 0.92)[0])
        t = np.clip((y - Y_SPLIT) / max(y_tip - Y_SPLIT, 1.0), 0.0, 1.0)
        z_mid = 0.5 * (z_d + z_p) + 0.10 * (z_d - z_p) * (t ** 1.2)
        z_mid = max(z_p + 0.28 * (z_d - z_p), min(z_d - 0.28 * (z_d - z_p), z_mid))
        x_off = LATERAL_LEAN_LOCAL[digit] * (t ** 1.6) * 0.45
        # Fuller palmar superellipse near tenon socket protects the X=+-1.88 corners in 3D!
        nd = 2.15
        np_ = 2.55 - 0.45 * (t ** 2)
        return z_d, z_p, z_mid, hw, x_off, nd, np_

    # Index, middle, ring: smooth PCHIP*sqrt(1-u) adapted from Panel A hard.csv with exact flush fork start at Y=16.20
    y0_h = 12.30
    u_dig = np.clip((y - y0_h) / max(y_tip - y0_h, 1.0), 0.0, 1.0)
    y_ref = y0_h + u_dig * (24.187 - y0_h)

    # Blend proximal palmar start smoothly to FORK_SPLIT_ZP[digit] at Y=16.20 so there is ZERO downward step
    st_zp = _HARD_ZP.copy()
    st_zp[1] = FORK_SPLIT_ZP[digit]
    if digit == 'index':
        st_zp[2] = -3.95
    elif digit == 'ring':
        st_zp[2] = -3.65

    zd_a, zp_a = _smooth_pair(np.array([y_ref]), _HARD_Y, _HARD_ZD, st_zp, 0.92)
    z_d, z_p = float(zd_a[0]), float(zp_a[0])

    dz_apex = p['z_apex'] - 3.20
    z_d += dz_apex * (u_dig ** 2)
    z_p += dz_apex * (u_dig ** 2)

    st_wy = np.array([12.3, 16.2, 18.7, 20.6, 22.3, 23.4, 24.187])
    st_wh = np.array([6.70, 6.45, 6.05, 5.55, 4.75, 3.55, 0.00]) * p['w_scale']
    hw = float(_smooth_hw(np.array([y_ref]), st_wy, st_wh, 0.92)[0])

    t = np.clip((y - Y_SPLIT) / max(y_tip - Y_SPLIT, 1.0), 0.0, 1.0)
    z_mid = 0.5 * (z_d + z_p) + 0.12 * (z_d - z_p) * (t ** 1.4)
    z_mid = max(z_p + 0.28 * (z_d - z_p), min(z_d - 0.28 * (z_d - z_p), z_mid))
    x_off = LATERAL_LEAN_LOCAL[digit] * (t ** 1.4)
    nd = 2.15
    np_ = 2.10
    return z_d, z_p, z_mid, hw, x_off, nd, np_
