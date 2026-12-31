"""Bounded 3D static FEA feasibility screen for Contour machined drive supports.

Screens actual layout50/hand20 BRep solids (avoiding idealized gear-tooth meshes):
  1. middle_mcp_cap (17-4PH H900): MR106 pinion bearing nose + Ø4.5 cheek bush bores + M1.6 legs.
  2. middle_bridge_dorsal (17-4PH H900): Ø6 spread journal + dorsal rod pin + v4.2 fan relief + M1.6 foot.

python -m contour.strength.study mcp_cap --brep-dir MESH --h 0.18 --fixture bonded_legs --out RUNS
python -m contour.strength.study bridge --brep-dir MESH --h 0.13 --fixture screws_plus_key --out RUNS
python -m contour.strength.study ccx --brep-dir MESH --h 0.25 --ccx ccx --out RUNS
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import tempfile
import time
from pathlib import Path

import cadquery as cq
import numpy as np
import scipy.sparse as sp

from contour.strength import fem

HERE = Path(__file__).parent
MATERIALS = json.loads((HERE/'materials.json').read_text())

# Exact Contour middle-finger datums from layout50/hand20/contour/metal/metal.py & gears/README.md
MCP_D = 11.4
MCP_TIP_LEVER_MM = 49.96 + 27.34 + 26.19        # 103.49 mm straight middle beyond MCP axis
SPREAD_TIP_LEVER_MM = 127.49                     # straight middle beyond spread pivot
BRG_Y0, BRG_Y1, BRG_R = -8.85, -5.85, 5.0        # MR106 Ø10 H6 bearing seat (3.0 mm wide, no rear lip)
BUSH_R = 2.25                                    # Ø4.5 H7 cheek bush bores at (Y=0, Z=0)
CHEEK_P_X = (6.6, 8.8)                           # 2.2 mm gear-side cheek
CHEEK_N_X = (-9.5, -8.3)                         # 1.2 mm wire-side cheek
SIDE_SCREWS = ((8.65, -15.10, 6.0), (8.65, -15.10, -6.0),
               (-8.65, -15.10, 6.0), (-8.65, -15.10, -6.0))
PIVOT_XY = (-6.5, -24.0)
FOOT_SCREWS = ((4.2, -26.35), (4.2, -21.95))
ROD_PIN_XYZ = (0.7747, -20.6715, 13.83)
BRIDGE_Z_SPAN = 20.8                             # dorsal-to-palmar Ø6 journal span (~2 x 10.4 mm)

# Miter gear resultant forces at 0.35 N m bench cap (contour/gears/README.md: b=2.432, r_m=4.140 mm)
GEAR_035 = {'torque_Nm': 0.35, 'F_t_N': 84.5, 'F_ax_N': 21.8, 'F_rad_N': 21.8}
K_CARRIER_7075 = 71700.0 / 1.5                   # N/mm3 elastic carrier bed (7075-T6, ~1.5 mm effective wall)
K_SCREW_M16 = 193000.0 * 1.27 / 2.0              # N/mm M1.6 screw axial/shear stiffness
K_BEARING = 193000.0 / 1.0                       # N/mm3 rigid-to-elastic bearing ring coupling


def _load_brep(path: Path) -> cq.Shape:
    shape = cq.Shape.importBrep(str(path))
    solids = shape.Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError(f'{path}: expected 1 valid solid, got {len(solids)}')
    return solids[0]


def _mesh_cached(brep_path: Path, tag: str, h: float, size_fn, h_max: float = 1.2) -> tuple[fem.Mesh, float]:
    cache = Path(os.environ.get('CONTOUR_FEA_CACHE', brep_path.parent))
    sha8 = hashlib.sha256(brep_path.read_bytes()).hexdigest()[:8]
    cfile = cache / f'{tag}_{sha8}_{int(round(h*1000)):03d}.npz'
    body = _load_brep(brep_path)
    cad_vol = body.Volume()
    if cfile.exists():
        with np.load(cfile) as z:
            return fem.Mesh(z['xyz'], z['tet'], z['tri'], json.loads(str(z['quality']))), cad_vol
    m = fem.mesh(body, size_fn, h_max=h_max, threads=int(os.environ.get('OMP_NUM_THREADS', 1)))
    cache.mkdir(parents=True, exist_ok=True)
    np.savez(cfile, xyz=m.xyz, tet=m.tet, tri=m.tri, quality=json.dumps(m.quality))
    return m, cad_vol


def hand_calcs() -> dict:
    """Independent 1D analytical stress & bearing bond checks for cross-checking 3D FEA."""
    # 1. MR106 axial thrust bond shear (Loctite 609/680, Ø10 x 3.0 mm bore, no rear lip)
    area_brg = np.pi * 10.0 * 3.0
    loctite = {f'{T:.2f}_Nm': round(GEAR_035['F_ax_N'] * (T / 0.35) / area_brg, 3) for T in (0.35, 0.55, 0.90)}
    # 2. MR106 1.20 mm bearing nose cantilever bending under F_t at mid-bearing (lever ~2.65 mm from web at Y=-10.0)
    r_o, r_i = 6.2, 5.0
    I_nose = np.pi / 4.0 * (r_o**4 - r_i**4)
    sigma_nose_035 = (GEAR_035['F_t_N'] * 2.65) * r_o / I_nose
    # 3. Thin 1.20 mm wire-side cheek under 5 N fingertip side load (517.4 N mm overturning across 16.5 mm cheek span -> F_y = 31.4 N)
    f_cheek_y = (5.0 * MCP_TIP_LEVER_MM) / 16.5
    # Net section at cheek root (Y=-11.2, t=1.20 mm, h=7.6 mm) and around Ø4.5 bush bore (2 ligaments x 1.35 mm)
    sigma_cheek_root_5N = 6.0 * (f_cheek_y * 11.2) / (1.20 * 7.6**2)
    sigma_cheek_lig_5N = f_cheek_y / (1.20 * 2.0 * 1.35)
    # 4. Bridge dorsal web bending under 5 N press couple (F_y = 637.4 / 20.8 = 30.64 N, lever 10.7 mm from X=-6.5 to foot X=+4.2)
    # Web cross-section ~ width 7.7 mm (Y=-28..-20.3) x thickness ~1.85 mm (Z=8.75..10.60)
    f_bridge_5N = (5.0 * SPREAD_TIP_LEVER_MM) / BRIDGE_Z_SPAN
    sigma_bridge_inplane_5N = 6.0 * (f_bridge_5N * 10.7) / (1.85 * 7.7**2)
    # Rod pin force at 5 N sideways (637.4 N mm spread torque / 8.04 mm crank arm)
    crank = float(np.hypot(ROD_PIN_XYZ[0] - PIVOT_XY[0], ROD_PIN_XYZ[1] - PIVOT_XY[1]))
    f_rod_5N = (5.0 * SPREAD_TIP_LEVER_MM) / crank
    return {
        'MR106_loctite_axial_shear_MPa': loctite,
        'MR106_nose_cantilever_bending_035Nm_MPa': round(float(sigma_nose_035), 1),
        'wire_cheek_5N_side_couple_N': round(float(f_cheek_y), 1),
        'wire_cheek_root_bending_5N_side_MPa': round(float(sigma_cheek_root_5N), 1),
        'wire_cheek_bush_ligament_avg_5N_side_MPa': round(float(sigma_cheek_lig_5N), 1),
        'bridge_5N_press_journal_force_N': round(float(f_bridge_5N), 1),
        'bridge_web_inplane_bending_5N_press_MPa': round(float(sigma_bridge_inplane_5N), 1),
        'bridge_rod_pin_crank_mm': round(crank, 2),
        'bridge_rod_pin_force_5N_side_N': round(float(f_rod_5N), 1),
    }


def solve_mcp_cap(brep_dir: Path, h: float = 0.18, fixture: str = 'bonded_legs',
                  material: str = '17-4PH H900', out: Path | None = None, save_viz: bool = False) -> dict:
    """3D FEA of middle_mcp_cap under bevel-gear bearing loads and 5 N fingertip press/side loads."""
    t0 = time.time()
    brep = brep_dir / 'middle_mcp_cap.brep'
    mat = MATERIALS['materials'][material]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])

    def sz(x, y, z):
        # Fine around MR106 bearing nose, both Ø4.5 cheek bush bores, and 4 M1.6 mounting legs.
        d_brg = max(0., abs(np.hypot(x, z) - BRG_R) - 0.5) + max(0., BRG_Y0 - y, y - BRG_Y1)
        d_bush = max(0., abs(np.hypot(y, z) - BUSH_R) - 0.6) + min(max(0., CHEEK_P_X[0] - x, x - CHEEK_P_X[1]),
                                                                   max(0., CHEEK_N_X[0] - x, x - CHEEK_N_X[1]))
        d_leg = min(((x - sx)**2 + (y - sy)**2 + (z - sz0)**2)**0.5 for sx, sy, sz0 in SIDE_SCREWS)
        return min(h + 0.30*d_brg, h + 0.30*d_bush, 1.1*h + 0.28*max(0., d_leg - 1.2), 1.1)

    m, cad_vol = _mesh_cached(brep, 'mcp_cap', h, sz, h_max=1.1)
    t1 = time.time()
    K, mesh_vol = fem.stiffness(m, D)

    # Support patches: 4 M1.6 side-screw bores (+ outer leg faces for bonded_legs / rear face for rigid_rear).
    def on_side_screws(p):
        d = np.min([np.hypot(p[:, 1] - sy, p[:, 2] - sz0) for _, sy, sz0 in SIDE_SCREWS], axis=0)
        return (d < 0.86) & (np.abs(p[:, 0]) > 4.0)

    def on_leg_faces(p):
        return (p[:, 1] < -MCP_D + 0.25) & (p[:, 1] > -18.65) & (np.abs(p[:, 0]) > 7.95) & (np.abs(p[:, 2]) > 3.8)

    def on_rear_face(p):
        return (np.abs(p[:, 1] - (-MCP_D + 0.2)) < 0.05) & (np.hypot(p[:, 0], p[:, 2]) > 7.05)

    p_scr = fem.Patch.pick(m, on_side_screws)
    ks_scr = (4.0 * K_SCREW_M16) / p_scr.area
    sup_K = p_scr.springs(ks_scr)
    sup_patches = [(p_scr, np.array([ks_scr]*3))]
    if fixture in ('bonded_legs', 'rigid_rear'):
        p_leg = fem.Patch.pick(m, on_leg_faces)
        k_l = (10.0 * K_CARRIER_7075) if fixture == 'rigid_rear' else K_CARRIER_7075
        kt = 1. / (2. * (1. + 0.33))
        kv = k_l * np.array([1.0, kt, kt])
        sup_K = sup_K + p_leg.springs(kv)
        sup_patches.append((p_leg, kv))
    if fixture == 'rigid_rear':
        p_rear = fem.Patch.pick(m, on_rear_face)
        kv_r = (10.0 * K_CARRIER_7075) * np.array([0.4, 1.0, 0.4])
        sup_K = sup_K + p_rear.springs(kv_r)
        sup_patches.append((p_rear, kv_r))

    # Load patches: MR106 bearing bore and both Ø4.5 cheek bush bores.
    p_brg = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 0], p[:, 2]) - BRG_R) < 0.06)
                           & (p[:, 1] > BRG_Y0 - 0.05) & (p[:, 1] < BRG_Y1 + 0.05))
    p_bush_p = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 1], p[:, 2]) - BUSH_R) < 0.06)
                              & (p[:, 0] > CHEEK_P_X[0] - 0.05) & (p[:, 0] < CHEEK_P_X[1] + 0.05))
    p_bush_n = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 1], p[:, 2]) - BUSH_R) < 0.06)
                              & (p[:, 0] > CHEEK_N_X[0] - 0.05) & (p[:, 0] < CHEEK_N_X[1] + 0.05))

    # Build 4 physically transparent RHS load vectors (exact resultants, zero tooth-mesh idealization):
    c_brg = np.array([0.0, 0.5*(BRG_Y0 + BRG_Y1), 0.0])
    c_bp = np.array([0.5*(CHEEK_P_X[0] + CHEEK_P_X[1]), 0.0, 0.0])
    c_bn = np.array([0.5*(CHEEK_N_X[0] + CHEEK_N_X[1]), 0.0, 0.0])

    # 1. gear_035: 0.35 Nm bench cap bevel-gear forces on MR106 bore + joint-gear reaction on cheeks
    f_g035 = (p_brg.wrench((-GEAR_035['F_rad_N'], -GEAR_035['F_ax_N'], GEAR_035['F_t_N']), (0, 0, 0), c_brg)
              + p_bush_p.wrench((0.7*GEAR_035['F_rad_N'], 0.7*GEAR_035['F_ax_N'], -0.7*GEAR_035['F_t_N']), (0, 0, 0), c_bp)
              + p_bush_n.wrench((0.3*GEAR_035['F_rad_N'], 0.3*GEAR_035['F_ax_N'], -0.3*GEAR_035['F_t_N']), (0, 0, 0), c_bn))

    # 2. tip_side_5N: 5 N straight fingertip side load (+X at Y=103.49) -> M_z = -517.4 N mm couple across 16.6 mm cheek span + 5 N X
    span_x = float(c_bp[0] - c_bn[0])
    f_couple_y = (5.0 * MCP_TIP_LEVER_MM) / span_x
    f_side5 = (p_bush_p.wrench((2.5, -f_couple_y, 0.0), (0, 0, 0), c_bp)
               + p_bush_n.wrench((2.5, +f_couple_y, 0.0), (0, 0, 0), c_bn))

    # 3. tip_press_5N_plus_gear: 5 N press (+Z at Y=103.49 -> 0.517 Nm MCP torque!) + bevel-gear reaction at 0.517 Nm
    scale_p = (5.0 * MCP_TIP_LEVER_MM / 1000.0) / 0.35
    f_press5 = scale_p * f_g035 + p_bush_p.wrench((0, 0, 2.5), (0, 0, 0), c_bp) + p_bush_n.wrench((0, 0, 2.5), (0, 0, 0), c_bn)

    # 4. gear_090: uncapped 0.90 Nm motor peak
    f_g090 = (0.90 / 0.35) * f_g035

    F = np.column_stack([f_g035, f_side5, f_press5, f_g090])
    names = ('gear_035Nm', 'tip_side_5N', 'tip_press_5N_with_gear', 'gear_090Nm_stall')

    fac = fem.Factor(K + sup_K)
    U, res = fac.solve(F)
    fac.close()

    # Zone masks (separating physical zones from boundary/support artefacts).
    x, y, z = m.xyz.T
    z_brg_nose = (y > -10.5) & (y < -5.8) & (np.hypot(x, z) < 6.4)
    z_cheek_n = (x < -8.0) & (y > -11.3) & (y < 3.7) & (z < 6.0)
    z_cheek_p = (x > 6.3) & (y > -11.3) & (y < 3.7)
    z_web = (y > -11.3) & (y < -7.5) & (np.abs(x) <= 8.0)
    z_legs = (y <= -11.3)
    phys = z_brg_nose | z_cheek_n | z_cheek_p | z_web

    cases = {}
    for i, cname in enumerate(names):
        u = U[:, i]
        # Force balance check across all support patches.
        f_ext, _ = fem.resultant(m.xyz, F[:, i])
        f_rea = sum(pt.w @ (-pt.displacement(u) * kv) for pt, kv in sup_patches)
        f_scale = max(float(np.linalg.norm(f_ext)), 10.0)
        bal = float(np.linalg.norm(f_ext + f_rea) / f_scale)
        s, _ = fem.stress(m, D, u)
        vm = fem.von_mises(s)
        idx_p = np.flatnonzero(phys)[vm[phys].argmax()]
        cases[cname] = {
            'relative_residual': float(res[i]),
            'force_balance_error': bal,
            'peak_physical_vm_MPa': round(float(vm[idx_p]), 1),
            'peak_at_xyz': m.xyz[idx_p].round(2).tolist(),
            'yield_over_peak': round(mat['yield_MPa'] / float(vm[idx_p]), 2),
            'zones_vm_MPa': {
                'bearing_nose': round(float(vm[z_brg_nose].max()), 1),
                'wire_cheek_1_2mm': round(float(vm[z_cheek_n].max()), 1),
                'gear_cheek_2_2mm': round(float(vm[z_cheek_p].max()), 1),
                'front_web': round(float(vm[z_web].max()), 1),
                'mounting_legs_support_zone': round(float(vm[z_legs].max()), 1),
            },
            'max_disp_mm': round(float(np.linalg.norm(u.reshape(-1, 3), axis=1).max()), 4),
        }

    info = {
        'part': 'middle_mcp_cap', 'material': material, 'fixture': fixture,
        'h_mm': h, 'dofs': m.dofs, 'nodes': len(m.xyz), 'tets': len(m.tet), **m.quality,
        'cad_volume_mm3': round(cad_vol, 3), 'mesh_volume_mm3': round(mesh_vol, 3),
        'cases': cases, 'mesh_s': round(t1 - t0, 1), 'total_s': round(time.time() - t0, 1),
    }
    if out:
        out.mkdir(parents=True, exist_ok=True)
        mtag = 'h900' if '17-4' in material else '7075'
        tag = f'mcp_cap_{mtag}_{fixture}_{int(round(h*1000)):03d}'
        (out / f'{tag}.json').write_text(json.dumps(info, indent=1))
        if save_viz:
            # Save boundary mesh + tip_side_5N and tip_press_5N_with_gear stress/disp for report plotting.
            surf = np.unique(m.tri[:, :3])
            s_side, _ = fem.stress(m, D, U[:, 1])
            s_press, _ = fem.stress(m, D, U[:, 2])
            np.savez_compressed(
                out / f'{tag}_viz.npz',
                xyz=m.xyz[surf], tri=np.searchsorted(surf, m.tri[:, :3]),
                vm_side=fem.von_mises(s_side)[surf].astype('f4'),
                u_side=U[:, 1].reshape(-1, 3)[surf].astype('f4'),
                vm_press=fem.von_mises(s_press)[surf].astype('f4'),
                u_press=U[:, 2].reshape(-1, 3)[surf].astype('f4'),
            )
    return info


def solve_bridge(brep_dir: Path, h: float = 0.15, fixture: str = 'screws_plus_key',
                 material: str = '17-4PH H900', out: Path | None = None) -> dict:
    """3D FEA of middle_bridge_dorsal (with v4.2 spread fan relief) under spread overturning & rod-pin loads."""
    t0 = time.time()
    brep = brep_dir / 'middle_bridge_dorsal.brep'
    mat = MATERIALS['materials'][material]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])

    def sz(x, y, z):
        d_fan = max(0., abs(z - 8.7) - 1.0) + max(0., y + 25.5)
        d_scr = min(np.hypot(x - fx, y - fy) for fx, fy in FOOT_SCREWS)
        return min(h + 0.25*d_fan, h + 0.25*max(0., d_scr - 1.2), 0.7)

    m, cad_vol = _mesh_cached(brep, 'bridge_dorsal', h, sz, h_max=0.7)
    t1 = time.time()
    K, mesh_vol = fem.stiffness(m, D)

    # Support patches: 2 M1.6 foot screw bores (+ key side walls & foot underside for screws_plus_key).
    p_scr = fem.Patch.pick(m, lambda p: (np.min([np.hypot(p[:, 0] - fx, p[:, 1] - fy) for fx, fy in FOOT_SCREWS], axis=0) < 0.90)
                           & (p[:, 2] < 10.2))
    ks = (2.0 * K_SCREW_M16) / p_scr.area
    sup_K = p_scr.springs(ks)
    sup_patches = [(p_scr, np.array([ks]*3))]
    if fixture == 'screws_plus_key':
        p_foot = fem.Patch.pick(m, lambda p: ((np.abs(p[:, 2] - 8.60) < 0.06) & (p[:, 0] > 2.0))
                                | ((p[:, 2] < 8.65) & (p[:, 0] > -5.05) & (p[:, 0] < -3.95)))
        kt = 1. / (2. * (1. + 0.33))
        kv = K_CARRIER_7075 * np.array([kt, kt, 1.0])
        sup_K = sup_K + p_foot.springs(kv)
        sup_patches.append((p_foot, kv))

    # Load patches: Ø6 spread journal cylinder and dorsal rod-pin boss.
    p_piv = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 0] - PIVOT_XY[0], p[:, 1] - PIVOT_XY[1]) - 3.0) < 0.08)
                           & (p[:, 2] > 10.5))
    p_rod = fem.Patch.pick(m, lambda p: (np.hypot(p[:, 0] - ROD_PIN_XYZ[0], p[:, 1] - ROD_PIN_XYZ[1]) < 1.55)
                           & (p[:, 2] > 11.0))

    c_piv = np.array([PIVOT_XY[0], PIVOT_XY[1], 11.9])
    c_rod = np.array([ROD_PIN_XYZ[0], ROD_PIN_XYZ[1], 12.6])
    # 1. spread_press_5N: 5 N press -> 637.4 N mm overturning split over 20.8 mm Z-span -> F_y = 30.64 N on journal + 2.5 N Z
    fy5 = (5.0 * SPREAD_TIP_LEVER_MM) / BRIDGE_Z_SPAN
    f_p5 = p_piv.wrench((0.0, fy5, 2.5), (0, 0, 0), c_piv)
    f_p7 = (7.0 / 5.0) * f_p5
    # 2. spread_side_5N: 5 N side -> 637.4 N mm spread torque resisted by dorsal rod pin (8.04 mm crank arm -> 79.3 N)
    crank_vec = np.array([ROD_PIN_XYZ[0] - PIVOT_XY[0], ROD_PIN_XYZ[1] - PIVOT_XY[1], 0.0])
    crank_len = float(np.linalg.norm(crank_vec))
    t_dir = np.array([-crank_vec[1], crank_vec[0], 0.0]) / crank_len
    f_rod = (5.0 * SPREAD_TIP_LEVER_MM) / crank_len
    f_s5 = p_rod.wrench(f_rod * t_dir, (0, 0, 0), c_rod) + p_piv.wrench((2.5, 0.0, 0.0) - f_rod * t_dir, (0, 0, 0), c_piv)

    F = np.column_stack([f_p5, f_p7, f_s5])
    names = ('spread_press_5N', 'spread_press_7N', 'spread_side_5N_rod_pin')
    fac = fem.Factor(K + sup_K)
    U, res = fac.solve(F)
    fac.close()

    x, y, z = m.xyz.T
    z_web = (x > -5.5) & (x < 2.5)
    z_fan = (x > -5.5) & (x < 1.5) & (y < -25.2) & (z < 9.9)
    z_rod = (np.hypot(x - ROD_PIN_XYZ[0], y - ROD_PIN_XYZ[1]) < 2.2) & (z > 10.2)
    z_foot = (x >= 2.5)
    phys = z_web | z_rod

    cases = {}
    for i, cname in enumerate(names):
        u = U[:, i]
        f_ext, _ = fem.resultant(m.xyz, F[:, i])
        f_rea = sum(pt.w @ (-pt.displacement(u) * kv) for pt, kv in sup_patches)
        bal = float(np.linalg.norm(f_ext + f_rea) / max(float(np.linalg.norm(f_ext)), 10.0))
        s, _ = fem.stress(m, D, u)
        vm = fem.von_mises(s)
        idx_p = np.flatnonzero(phys)[vm[phys].argmax()]
        cases[cname] = {
            'relative_residual': float(res[i]),
            'force_balance_error': bal,
            'peak_physical_vm_MPa': round(float(vm[idx_p]), 1),
            'peak_at_xyz': m.xyz[idx_p].round(2).tolist(),
            'yield_over_peak': round(mat['yield_MPa'] / float(vm[idx_p]), 2),
            'zones_vm_MPa': {
                'bridge_web': round(float(vm[z_web].max()), 1),
                'v42_fan_relief_zone': round(float(vm[z_fan].max()), 1) if z_fan.any() else None,
                'rod_pin_boss': round(float(vm[z_rod].max()), 1),
                'foot_screw_support_zone': round(float(vm[z_foot].max()), 1),
            },
            'max_disp_mm': round(float(np.linalg.norm(u.reshape(-1, 3), axis=1).max()), 4),
        }

    info = {
        'part': 'middle_bridge_dorsal', 'material': material, 'fixture': fixture,
        'h_mm': h, 'dofs': m.dofs, 'nodes': len(m.xyz), 'tets': len(m.tet), **m.quality,
        'cad_volume_mm3': round(cad_vol, 3), 'mesh_volume_mm3': round(mesh_vol, 3),
        'cases': cases, 'mesh_s': round(t1 - t0, 1), 'total_s': round(time.time() - t0, 1),
    }
    if out:
        out.mkdir(parents=True, exist_ok=True)
        (out / f'bridge_{fixture}_{int(round(h*1000)):03d}.json').write_text(json.dumps(info, indent=1))
    return info


def crosscheck_ccx(brep_dir: Path, h: float = 0.25, ccx: str = 'ccx', out: Path | None = None) -> dict:
    """Independent CalculiX C3D10 solver cross-check on actual middle_mcp_cap (clamped legs, 5 N side)."""
    t0 = time.time()
    brep = brep_dir / 'middle_mcp_cap.brep'
    mat = MATERIALS['materials']['17-4PH H900']
    D = fem.elasticity(mat['E_MPa'], mat['nu'])

    def sz(x, y, z):
        d_brg = max(0., abs(np.hypot(x, z) - BRG_R) - 0.5) + max(0., BRG_Y0 - y, y - BRG_Y1)
        d_bush = max(0., abs(np.hypot(y, z) - BUSH_R) - 0.6) + min(max(0., CHEEK_P_X[0] - x, x - CHEEK_P_X[1]),
                                                                   max(0., CHEEK_N_X[0] - x, x - CHEEK_N_X[1]))
        return min(h + 0.30*d_brg, h + 0.30*d_bush, 1.1)

    m, _ = _mesh_cached(brep, 'mcp_cap', h, sz, h_max=1.1)
    K, _ = fem.stiffness(m, D)
    p_leg = fem.Patch.pick(m, lambda p: (p[:, 1] < -MCP_D + 0.25) & (p[:, 1] > -18.65)
                           & (np.abs(p[:, 0]) > 7.95) & (np.abs(p[:, 2]) > 3.8))
    p_bush_p = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 1], p[:, 2]) - BUSH_R) < 0.06)
                              & (p[:, 0] > CHEEK_P_X[0] - 0.05) & (p[:, 0] < CHEEK_P_X[1] + 0.05))
    p_bush_n = fem.Patch.pick(m, lambda p: (np.abs(np.hypot(p[:, 1], p[:, 2]) - BUSH_R) < 0.06)
                              & (p[:, 0] > CHEEK_N_X[0] - 0.05) & (p[:, 0] < CHEEK_N_X[1] + 0.05))
    c_bp = np.array([0.5*(CHEEK_P_X[0] + CHEEK_P_X[1]), 0.0, 0.0])
    c_bn = np.array([0.5*(CHEEK_N_X[0] + CHEEK_N_X[1]), 0.0, 0.0])
    fy = (5.0 * MCP_TIP_LEVER_MM) / float(c_bp[0] - c_bn[0])
    f = p_bush_p.wrench((2.5, -fy, 0.0), (0, 0, 0), c_bp) + p_bush_n.wrench((2.5, +fy, 0.0), (0, 0, 0), c_bn)
    held = np.unique(p_leg.nodes)
    clamp = np.zeros(m.dofs)
    clamp[(3*held[:, None] + np.arange(3)).ravel()] = 1e12
    fac = fem.Factor(K + sp.diags(clamp).tocsr())
    u, res = fac.solve(f)
    fac.close()
    ours, _ = fem.stress(m, D, u)

    with tempfile.TemporaryDirectory() as tmp:
        deck = Path(tmp) / 'cap.inp'
        with deck.open('w') as o:
            o.write('*NODE, NSET=ALL\n')
            o.writelines(f'{i},{x:.12g},{y:.12g},{z:.12g}\n' for i, (x, y, z) in enumerate(m.xyz, 1))
            o.write('*ELEMENT, TYPE=C3D10, ELSET=PART\n')
            for i, e in enumerate(m.tet[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]] + 1, 1):
                o.write(f'{i},' + ','.join(map(str, e)) + '\n')
            o.write('*NSET, NSET=LEGS\n' + ',\n'.join(map(str, held + 1)) + '\n')
            o.write(f'*MATERIAL, NAME=M\n*ELASTIC\n{mat["E_MPa"]},{mat["nu"]}\n'
                    '*SOLID SECTION, ELSET=PART, MATERIAL=M\n*STEP\n*STATIC\n*BOUNDARY\nLEGS,1,3,0\n*CLOAD\n')
            for i in np.flatnonzero(f):
                o.write(f'{i//3 + 1},{i % 3 + 1},{f[i]:.12g}\n')
            o.write('*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n')
        run = subprocess.run([ccx, 'cap'], cwd=tmp, capture_output=True, text=True, timeout=240)
        frd = Path(tmp) / 'cap.frd'
        if not frd.exists():
            raise RuntimeError(run.stdout[-800:] + run.stderr[-800:])
        data, name = {}, None
        for line in frd.open():
            if line.startswith(' -4'):
                name = line.split()[1]
                data[name] = np.zeros((len(m.xyz), 6))
            elif line.startswith(' -3'):
                name = None
            elif line.startswith(' -1') and name:
                v = [float(line[i:i + 12]) for i in range(13, len(line.rstrip()), 12)]
                data[name][int(line[3:13]) - 1, :len(v)] = v
    theirs, w = data['STRESS'], data['DISP'][:, :3]
    x, y, z = m.xyz.T
    z_cn = (x < -8.0) & (y > -11.3) & (y < 3.7) & (z < 6.0)
    z_cp = (x > 6.3) & (y > -11.3) & (y < 3.7)
    vo, vt = fem.von_mises(ours), fem.von_mises(theirs)
    info = {
        'solver': next((s.strip(' *') for s in run.stdout.splitlines() if 'Version' in s), 'CalculiX'),
        'part': 'middle_mcp_cap', 'load': 'tip_side_5N', 'h_mm': h, 'dofs': m.dofs,
        'relative_residual': float(res.max()),
        'ours_vm_MPa': {'wire_cheek': float(vo[z_cn].max()), 'gear_cheek': float(vo[z_cp].max())},
        'calculix_vm_MPa': {'wire_cheek': float(vt[z_cn].max()), 'gear_cheek': float(vt[z_cp].max())},
        'peak_difference': {
            'wire_cheek': abs(float(vo[z_cn].max()) / float(vt[z_cn].max()) - 1.0),
            'gear_cheek': abs(float(vo[z_cp].max()) / float(vt[z_cp].max()) - 1.0),
        },
        'displacement_field_difference': float(np.linalg.norm(u.reshape(-1, 3) - w) / np.linalg.norm(w)),
        'total_s': round(time.time() - t0, 1),
    }
    if out:
        out.mkdir(parents=True, exist_ok=True)
        (out / 'crosscheck_ccx_mcp_cap.json').write_text(json.dumps(info, indent=1))
    return info


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('what', choices=('mcp_cap', 'bridge', 'ccx', 'hand'))
    cli.add_argument('--brep-dir', type=Path, default=Path('.'))
    cli.add_argument('--h', type=float, default=0.18)
    cli.add_argument('--fixture', default='bonded_legs')
    cli.add_argument('--material', default='17-4PH H900')
    cli.add_argument('--ccx', default='ccx')
    cli.add_argument('--save-viz', action='store_true')
    cli.add_argument('--out', type=Path, default=Path('.'))
    a = cli.parse_args()
    if a.what == 'hand':
        r = hand_calcs()
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out / 'hand_calcs.json').write_text(json.dumps(r, indent=1))
    elif a.what == 'mcp_cap':
        r = solve_mcp_cap(a.brep_dir, a.h, a.fixture, a.material, a.out, a.save_viz)
    elif a.what == 'bridge':
        r = solve_bridge(a.brep_dir, a.h, a.fixture, a.material, a.out)
    else:
        r = crosscheck_ccx(a.brep_dir, a.h, a.ccx, a.out)
    print(json.dumps(r, indent=1))
