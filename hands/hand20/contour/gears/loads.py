"""Hand loads for the custom m0.5/z20 miter pair, MR106 bearing, face coupling, screw, dowel, and pins.

Statics and bounding hand formulas ONLY. No ISO 10300 / AGMA 2003 fatigue, pitting, or grease-wear life proof is claimed.
"""
import json
from math import cos, degrees, hypot, pi, radians, sin, sqrt, tan
from pathlib import Path
import miter as G

E, NU = 206e3, 0.3
# NSK E126h p. 18 (SUJ2 chrome steel, MR106 / MR106ZZ1): C_r = 495 N, C_0r = 218 N
# NMB DDL-1060 / DDL-1060ZZ (440C eq. stainless): C_r = 457 N, C_0r = 194 N
C0_NSK, C_NSK = 218.0, 495.0
C0_NMB, C_NMB = 194.0, 457.0
M2_MINOR_D = 1.567  # ISO 68-1 M2x0.4 minor diameter (mm)


def gear(T):
    """T in N·m. Mean section at mid face. Straight bevel forces per KHK gear technical reference."""
    b = G.RE - G.TOE * sqrt(2)                                       # face along the pitch cone (2.432 mm)
    Rm = G.RE - b / 2
    rm = Rm / sqrt(2)
    Ft = T * 1e3 / rm
    a = G.ALPHA
    Fr = Ax = Ft * tan(a) / sqrt(2)                                  # radial and axial are equal on a 90 deg miter gear
    # Hertz line contact at the pitch line of the equivalent spur pair, one tooth pair carrying all load
    rv = rm * sqrt(2)
    rho = rv * sin(a) / 2
    Fn = Ft / cos(a)
    Es = E / (2 * (1 - NU ** 2))
    sH = sqrt(Fn / b * Es / (pi * rho))
    # Tooth root cantilever at outline root thickness, load at tip (worst, no sharing), no notch factor Y_S
    o = G.outline()
    sf = 2 * o['rc'] * rm * o['hb']
    h = (o['ra'] - o['rf']) * rm * cos(G.DP)
    sF = 6 * Ft * h / (b * sf ** 2)
    return dict(
        face=b, rm=rm, Ft=Ft, Fr=Fr, Fax=Ax, F_side=hypot(Ft, Fr),
        contact_MPa=sH, root_MPa=sF, root_thickness=sf,
    )


def report():
    out = dict(
        claim_boundary=(
            'Static hand calculations and bounding load estimates only. '
            'No ISO 10300 / AGMA 2003 fatigue, pitting, scuffing, or grease-wear life proof is claimed.'
        ),
        assumptions=[
            'uniform load along the face for base Hertz/root numbers (K_Hbeta=1.5 shown separately for edge loading)',
            'no dynamic, shock, reversing, or grease-boundary derating in base numbers',
            'one tooth pair carries full torque (conservative static bound)',
            'NSK MR106/MR106ZZ1 ratings from NSK E126h p.18: C_r=495 N, C_0r=218 N (NMB DDL-1060 stainless: 457/194 N)',
        ],
        stock_gear_comparison={
            'KG_M50S_20_1103': {
                'material': 'S45C unhardened',
                'geometry': 'm0.5 z20 b=2.5, bore Ø3 H8, hub Ø8, mounting distance A=11.0 mm, full 360 deg ring',
                'published_bending_Nm': [0.143, 0.148],
                'published_surface_rating': 'none',
                'substitutable_for_contour': False,
                'reason': '3.7x below 0.55 N·m goal (2.4x below 0.35 N·m bench cap), unhardened, wrong bore (Ø3 vs Ø6/Ø5.6), wrong mounting distance (11.0 vs 5.85/6.40 mm), no sector relief',
            },
            'KHK_SM1_20_benchmark': {
                'material': 'S45C (2x larger m1.0 z20, b=5.0)',
                'published_bending_Nm': 0.89,
                'published_surface_unhardened_Nm': 0.084,
                'published_surface_hardened_Nm': 0.37,
                'basis': 'JGMA 403/404, 100 rpm, >10^7 cycles, uniform load, 100 cSt @ 50C oil',
            },
        },
    )
    j = G.JOINTS['index_mcp']
    sb = G.BRG_S0 + j['brg'] / 2
    s_out = j['d']
    rows = {}
    for T in (0.15, 0.21, 0.35, 0.55, 0.9):
        g = gear(T)
        sg = g['rm']
        F = g['F_side']
        r = {k: round(v, 3 if v < 10 else 1) for k, v in g.items()}
        r['contact_with_KHb_1.5_MPa'] = round(g['contact_MPa'] * sqrt(1.5))
        # Bearing: statically indeterminate with motor bearing. Two bounding cases:
        # lo = motor holds all overturning moment; hi = motor acts as pivot 3 mm inside its face.
        lo = F
        hi = F * (s_out + 3 - sg) / (s_out + 3 - sb)
        # NSK E126h Eq. 4.8-4.9 static equivalent load P0 = max(0.6*Fr + 0.5*Fa, Fr)
        p0_lo = max(0.6 * lo + 0.5 * g['Fax'], lo)
        p0_hi = max(0.6 * hi + 0.5 * g['Fax'], hi)
        r['bearing_radial_N'] = [round(lo), round(hi)]
        r['bearing_P0_N'] = [round(p0_lo), round(p0_hi)]
        r['bearing_static_safety_NSK'] = [round(C0_NSK / p0_hi, 2), round(C0_NSK / p0_lo, 2)]
        r['bearing_static_safety_NMB'] = [round(C0_NMB / p0_hi, 2), round(C0_NMB / p0_lo, 2)]
        r['motor_output_if_bearing_were_a_pivot'] = dict(side_N=round(hi - F), thrust_N=round(g['Fax']))
        r['motor_moment_if_it_holds_all_Nmm'] = round(F * (sb - sg))
        # Face coupling, 60 deg teeth: Fa = Ft * tan(30) without friction (Croccolo et al. 2018)
        ri, ro = G.HIRTH['ri'], G.HIRTH['ro']
        rmc = (ri + ro) / 2
        Fc = T * 1e3 / rmc
        M_tilt = F * (sb - sg)
        sep = Fc * tan(radians(30))
        tilt = 4 * M_tilt * ro / (ro ** 2 + ri ** 2)
        r['coupling'] = dict(
            separation_N=round(sep),
            tilt_equivalent_N=round(tilt),
            preload_needed_N=round(sep + tilt),
            flank_MPa=round(Fc / cos(radians(30)) / (12 * (ro - ri) * 2 * G.HIRTH['crest'] / cos(radians(30))), 1),
        )
        # Dowel shear (hardened steel Ø2) and child hub bearing stress (7075-T6, engagement z=2.8..5.0=2.2 mm MCP, 2.8..4.0=1.2 mm PIP)
        F_dowel = T * 1e3 / G.SHAFT
        r['dowel_force_N'] = round(F_dowel, 1)
        r['dowel_shear_MPa'] = round(F_dowel / (pi * G.DOWEL ** 2))
        r['dowel_hub_bearing_7075_MPa'] = dict(
            mcp_2p2mm=round(F_dowel / (2 * G.DOWEL * 2.2)),
            pip_1p2mm=round(F_dowel / (2 * G.DOWEL * 1.2)),
        )
        # Journal pin: cheek bearing pressure + M2 tail root bending at gear-side shaft exit (x=5.0, cheek mid x=7.7, lever ~2.7 mm, assuming 70% of gear radial load on gear-side pin)
        F_pin_gear = 0.7 * F
        M_pin = F_pin_gear * 2.7  # N·mm if pin bends across 1.6 mm register + cheek span
        Z_m2 = pi * (M2_MINOR_D ** 3) / 32
        r['pin_bearing_cheek_2p2_MPa'] = round(F_pin_gear / (2 * G.PIN * 2.2))
        r['pin_m2_tail_bending_if_unregistered_MPa'] = round(M_pin / Z_m2)
        rows[f'{T}'] = r
    out['index_mcp'] = rows
    out['m2_centre_screw'] = {
        f'{t} N·m (k={k})': f'{t * 1e3 / (k * 2):.0f} N'
        for t, k in ((0.22, 0.20), (0.22, 0.16), (0.35, 0.20))
    }
    slope = 2 * sin(G.ALPHA) * sin(pi / 4)
    out['backlash_per_mm_of_shim_one_gear'] = round(slope, 3)
    out['shim_for_0p01_backlash_both_gears_mm'] = round(0.01 / (2 * slope), 4)
    out['din988_0p04_shim_tol_backlash_shift_mm'] = round(slope * 0.04, 4)
    out['mr106_mc3_unpreloaded_axial_play_mm_est'] = [0.05, 0.10]
    deg = lambda jn: degrees(jn / (G.RP * cos(G.ALPHA)))
    out['joint_play'] = {
        f'{jn} mm normal at heel': dict(
            deg=round(deg(jn), 3),
            index_tip_mm_from_mcp=round(radians(deg(jn)) * 95.91, 2),
            from_pip=round(radians(deg(jn)) * 49.85, 2),
            little_tip_mm_from_mcp=round(radians(deg(jn)) * 75.19, 2),
        )
        for jn in (0.02, 0.03, 0.04)
    }
    tol = dict(apex_to_motor_face=0.05, hub_and_pinion_length=0.02, bearing_radial_play=0.005, joint_axis_height=0.02, gear_mounting=0.02)
    out['why_shims'] = dict(
        stack_tolerances_mm=tol,
        worst_case_backlash_change_mm=round(
            slope * (tol['apex_to_motor_face'] + tol['hub_and_pinion_length'] + tol['joint_axis_height'] + tol['gear_mounting']),
            3,
        ),
    )
    out['suggested_bench_cap_Nm'] = 0.35
    res_dir = Path(__file__).parent / 'results'
    res_dir.mkdir(exist_ok=True)
    (res_dir / 'loads.json').write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(out, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    report()
