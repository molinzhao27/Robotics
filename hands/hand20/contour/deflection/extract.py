"""Extract 6-DOF differential pinion-vs-gear rigid transforms from unaltered contour-strength62 FEA.

Reuses contour.strength.fem and contour.strength.study without modifying them.
Fits area-weighted rigid-body transforms on the MR106 pinion bearing seat and the two
Ø4.5 MCP cheek bush bores, audits non-rigid residuals and cone-apex projection, and
writes physical misalignment parameters across loads, signs, BCs, meshes, and materials.

python -m contour.deflection.extract --brep-dir MESH --out OUT
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from contour.strength import fem, study as S


def _fit_rigid_audit(patch: fem.Patch, u: np.ndarray, about: np.ndarray) -> dict:
    """Fit rigid (t, theta) about `about`, plus non-rigid RMS residual in mm."""
    t, th = patch.rigid(u, about)
    d = patch.displacement(u)
    r = patch.x - about
    d_rig = t + np.cross(th, r)
    err = np.linalg.norm(d - d_rig, axis=1)
    rms = float(np.sqrt((patch.w @ (err * err)) / patch.area))
    return {
        't_mm': [round(float(v), 6) for v in t],
        'theta_rad': [round(float(v), 7) for v in th],
        'theta_deg': [round(math.degrees(float(v)), 5) for v in th],
        'nonrigid_rms_mm': round(rms, 6),
        'max_nodal_mm': round(float(np.linalg.norm(d, axis=1).max()), 6),
    }


def solve_transforms(brep_dir: Path, h: float, fixture: str, material: str) -> dict:
    """Solve middle_mcp_cap for 6 signed load cases and extract relative 6-DOF pinion-vs-gear transforms."""
    t0 = time.time()
    brep = brep_dir / 'middle_mcp_cap.brep'
    mat = S.MATERIALS['materials'][material]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])

    def sz(x, y, z):
        d_brg = max(0., abs(np.hypot(x, z) - S.BRG_R) - 0.5) + max(0., S.BRG_Y0 - y, y - S.BRG_Y1)
        d_bush = max(0., abs(np.hypot(y, z) - S.BUSH_R) - 0.6) + min(
            max(0., S.CHEEK_P_X[0] - x, x - S.CHEEK_P_X[1]),
            max(0., S.CHEEK_N_X[0] - x, x - S.CHEEK_N_X[1]),
        )
        d_leg = min(((x - sx)**2 + (y - sy)**2 + (z - sz0)**2)**0.5 for sx, sy, sz0 in S.SIDE_SCREWS)
        return min(h + 0.30*d_brg, h + 0.30*d_bush, 1.1*h + 0.28*max(0., d_leg - 1.2), 1.1)

    m, cad_vol = S._mesh_cached(brep, 'mcp_cap', h, sz, h_max=1.1)
    K, mesh_vol = fem.stiffness(m, D)

    def on_side_screws(p):
        d = np.min([np.hypot(p[:, 1] - sy, p[:, 2] - sz0) for _, sy, sz0 in S.SIDE_SCREWS], axis=0)
        return (d < 0.86) & (np.abs(p[:, 0]) > 4.0)

    def on_leg_faces(p):
        return (p[:, 1] < -S.MCP_D + 0.25) & (p[:, 1] > -18.65) & (np.abs(p[:, 0]) > 7.95) & (np.abs(p[:, 2]) > 3.8)

    def on_rear_face(p):
        return (np.abs(p[:, 1] - (-S.MCP_D + 0.2)) < 0.05) & (np.hypot(p[:, 0], p[:, 2]) > 7.05)

    p_scr = fem.Patch.pick(m, on_side_screws)
    ks_scr = (4.0 * S.K_SCREW_M16) / p_scr.area
    sup_K = p_scr.springs(ks_scr)
    sup_patches = [(p_scr, np.array([ks_scr]*3))]
    if fixture in ('bonded_legs', 'rigid_rear'):
        p_leg = fem.Patch.pick(m, on_leg_faces)
        k_l = (10.0 * S.K_CARRIER_7075) if fixture == 'rigid_rear' else S.K_CARRIER_7075
        kt = 1. / (2. * (1. + 0.33))
        kv = k_l * np.array([1.0, kt, kt])
        sup_K = sup_K + p_leg.springs(kv)
        sup_patches.append((p_leg, kv))
    if fixture == 'rigid_rear':
        p_rear = fem.Patch.pick(m, on_rear_face)
        kv_r = (10.0 * S.K_CARRIER_7075) * np.array([0.4, 1.0, 0.4])
        sup_K = sup_K + p_rear.springs(kv_r)
        sup_patches.append((p_rear, kv_r))

    p_brg = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 0], p[:, 2]) - S.BRG_R) < 0.06)
                           & (p[:, 1] > S.BRG_Y0 - 0.05) & (p[:, 1] < S.BRG_Y1 + 0.05))
    p_bush_p = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 1], p[:, 2]) - S.BUSH_R) < 0.06)
                              & (p[:, 0] > S.CHEEK_P_X[0] - 0.05) & (p[:, 0] < S.CHEEK_P_X[1] + 0.05))
    p_bush_n = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 1], p[:, 2]) - S.BUSH_R) < 0.06)
                              & (p[:, 0] > S.CHEEK_N_X[0] - 0.05) & (p[:, 0] < S.CHEEK_N_X[1] + 0.05))
    p_cheeks = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 1], p[:, 2]) - S.BUSH_R) < 0.06)
                              & (((p[:, 0] > S.CHEEK_P_X[0] - 0.05) & (p[:, 0] < S.CHEEK_P_X[1] + 0.05))
                                 | ((p[:, 0] > S.CHEEK_N_X[0] - 0.05) & (p[:, 0] < S.CHEEK_N_X[1] + 0.05))))

    c_brg = np.array([0.0, 0.5*(S.BRG_Y0 + S.BRG_Y1), 0.0])
    c_apex = np.array([0.0, 0.0, 0.0])
    c_bp = np.array([0.5*(S.CHEEK_P_X[0] + S.CHEEK_P_X[1]), 0.0, 0.0])
    c_bn = np.array([0.5*(S.CHEEK_N_X[0] + S.CHEEK_N_X[1]), 0.0, 0.0])

    def gear_rhs(torque_Nm: float) -> np.ndarray:
        # Tangential force F_t reverses with torque sign; axial & radial separating forces stay outward (-Y, -X on pinion)!
        sc = abs(torque_Nm) / 0.35
        sgn = 1.0 if torque_Nm >= 0 else -1.0
        ft = sgn * sc * S.GEAR_035['F_t_N']
        fax = sc * S.GEAR_035['F_ax_N']
        frad = sc * S.GEAR_035['F_rad_N']
        return (p_brg.wrench((-frad, -fax, ft), (0, 0, 0), c_brg)
                + p_bush_p.wrench((0.7*frad, 0.7*fax, -0.7*ft), (0, 0, 0), c_bp)
                + p_bush_n.wrench((0.3*frad, 0.3*fax, -0.3*ft), (0, 0, 0), c_bn))

    span_x = float(c_bp[0] - c_bn[0])
    fy5 = (5.0 * S.MCP_TIP_LEVER_MM) / span_x
    f_side_pos = p_bush_p.wrench((2.5, -fy5, 0.0), (0, 0, 0), c_bp) + p_bush_n.wrench((2.5, +fy5, 0.0), (0, 0, 0), c_bn)
    f_side_neg = -f_side_pos
    f_press5 = gear_rhs(5.0 * S.MCP_TIP_LEVER_MM / 1000.0) + p_bush_p.wrench((0, 0, 2.5), (0, 0, 0), c_bp) + p_bush_n.wrench((0, 0, 2.5), (0, 0, 0), c_bn)

    loads = [
        ('gear_pos035Nm', gear_rhs(+0.35)),
        ('gear_neg035Nm', gear_rhs(-0.35)),
        ('tip_side_pos5N', f_side_pos),
        ('tip_side_neg5N', f_side_neg),
        ('tip_press_5N_with_gear', f_press5),
        ('gear_pos090Nm_stall', gear_rhs(+0.90)),
    ]
    F = np.column_stack([f for _, f in loads])
    fac = fem.Factor(K + sup_K)
    U, res = fac.solve(F)
    fac.close()

    cases = {}
    for i, (cname, fvec) in enumerate(loads):
        u = U[:, i]
        f_ext, _ = fem.resultant(m.xyz, fvec)
        f_rea = sum(pt.w @ (-pt.displacement(u) * kv) for pt, kv in sup_patches)
        bal = float(np.linalg.norm(f_ext + f_rea) / max(float(np.linalg.norm(f_ext)), 10.0))

        brg_at_c = _fit_rigid_audit(p_brg, u, c_brg)
        brg_at_apex = _fit_rigid_audit(p_brg, u, c_apex)
        chk_at_apex = _fit_rigid_audit(p_cheeks, u, c_apex)
        chk_p = _fit_rigid_audit(p_bush_p, u, c_bp)
        chk_n = _fit_rigid_audit(p_bush_n, u, c_bn)

        # Projection audit: verify t_brg_at_apex == t_brg_at_c + theta_brg x (c_apex - c_brg)
        t_proj = np.array(brg_at_c['t_mm']) + np.cross(np.array(brg_at_c['theta_rad']), c_apex - c_brg)
        proj_err = float(np.linalg.norm(t_proj - np.array(brg_at_apex['t_mm'])))

        # Exact relative rigid transform of pinion w.r.t. gear cheeks at cone apex (0, 0, 0).
        dt_apex = np.array(brg_at_apex['t_mm']) - np.array(chk_at_apex['t_mm'])
        dth_rad = np.array(brg_at_apex['theta_rad']) - np.array(chk_at_apex['theta_rad'])
        dth_deg = np.degrees(dth_rad)

        # Physical bevel-gear coordinates (pinion moves relative to fixed gear frame):
        #   pinion_dy_toward_apex_mm = +dt_apex[1]  (+Y moves pinion toward apex)
        #   gear_dx_toward_apex_mm   = +dt_apex[0]  (pinion +X == gear -X toward apex)
        #   hypoid_dz_mm             = +dt_apex[2]
        #   shaft_angle_rz_deg       = +dth_deg[2]  (rotation about Z)
        cases[cname] = {
            'relative_residual': float(res[i]),
            'force_balance_error': bal,
            'global_max_disp_mm': round(float(np.linalg.norm(u.reshape(-1, 3), axis=1).max()), 6),
            'bearing_at_centre': brg_at_c,
            'bearing_at_apex': brg_at_apex,
            'cheeks_at_apex': chk_at_apex,
            'cheek_p_vs_n_diff_mm': [round(float(a - b), 6) for a, b in zip(chk_p['t_mm'], chk_n['t_mm'])],
            'projection_audit_err_mm': round(proj_err, 8),
            'relative_at_apex': {
                'dt_xyz_mm': [round(float(v), 6) for v in dt_apex],
                'dtheta_xyz_deg': [round(float(v), 5) for v in dth_deg],
                'pinion_dy_toward_apex_mm': round(float(dt_apex[1]), 6),
                'gear_equiv_dx_toward_apex_mm': round(float(dt_apex[0]), 6),
                'hypoid_dz_mm': round(float(dt_apex[2]), 6),
                'shaft_angle_rz_deg': round(float(dth_deg[2]), 5),
            },
        }

    return {
        'part': 'middle_mcp_cap', 'material': material, 'fixture': fixture,
        'h_mm': h, 'dofs': m.dofs, 'cad_volume_mm3': round(cad_vol, 3), 'mesh_volume_mm3': round(mesh_vol, 3),
        'cases': cases, 'total_s': round(time.time() - t0, 1),
    }


def run_matrix(brep_dir: Path, out: Path) -> dict:
    runs = []
    matrix = [
        (0.25, 'bonded_legs', '17-4PH H900'),
        (0.18, 'bonded_legs', '17-4PH H900'),
        (0.13, 'bonded_legs', '17-4PH H900'),
        (0.18, 'screws_only', '17-4PH H900'),
        (0.18, 'rigid_rear', '17-4PH H900'),
        (0.18, 'bonded_legs', '7075-T651'),
    ]
    for h, fix, mat in matrix:
        r = solve_transforms(brep_dir, h, fix, mat)
        runs.append(r)
        print(f"OK h={h:.2f} {fix:12s} {mat:11s} ({r['total_s']}s)", flush=True)
    out.mkdir(parents=True, exist_ok=True)
    payload = {'schema': 'hand20.contour.deflection.transforms.v1', 'date': '2026-12-30', 'runs': runs}
    (out / 'fea_transforms.json').write_text(json.dumps(payload, indent=1) + '\n')
    return payload


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--brep-dir', type=Path, required=True)
    cli.add_argument('--out', type=Path, required=True)
    a = cli.parse_args()
    run_matrix(a.brep_dir, a.out)
