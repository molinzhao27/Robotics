"""Conservative 3D local FEA screening of the little_dip 7075-T651 distal tongue & M1.6 taps.

python -m engineering.fea.little_dip --h 0.10 --tag core44 --out OUT

Bounds loaded-thread boundary sensitivity on the thin palmar bevel edge (0.455 mm in core44
vs 1.005 mm in runout36) without claiming detailed helical thread-flank or PETG-cap contact.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import time
from pathlib import Path

import numpy as np

from slim import links, profile as P
from slim.architecture import stack as S
from engineering.fea import fem, geometry as G, loads as L, study

MAT_KEY = '7075-T651'
THREAD_K = 71700.0/0.8      # N/mm3, conservative elastic thread-engagement bed on bore wall
PRELOAD_N = 150.0           # N per M1.6 tip screw (conservative high clamp bound for PETG cap)


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def screen(h: float = 0.10, force: float = 5.0, tag: str = 'core44', out: Path | None = None) -> dict:
    t0 = time.time()
    L_dip = P.lengths('little')[2]
    w, _, _, end = links._tip_sizes(L_dip)
    y_scr = links._tip_screw_y(L_dip)
    body = links._distal('little_dip', L_dip)
    mat = study.MATERIALS['materials'][MAT_KEY]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])

    # Fine mesh around both M1.6 tapped holes (X = +-3.0, Y = y_scr) and distal palmar bevel edge.
    def sz(x, y, z):
        dh = min(((x - s*links.TIP_SCREW_X)**2 + (y - y_scr)**2)**0.5 for s in (-1., 1.))
        d_bevel = max(0., abs(y - end) - 0.6) + max(0., z + links.TONGUE_Z - 0.6)
        d_root = ((x - S.NECK_BACK)**2 + max(0., abs(np.hypot(y, z) - S.ROOT_R))**2)**0.5
        return min(h + 0.30*max(0., dh - 0.9), h + 0.30*d_bevel, max(0.20, 1.5*h) + 0.25*d_root, 1.0)

    m = fem.mesh(body, sz, h_max=1.0, threads=int(os.environ.get('OMP_NUM_THREADS', 1)))
    t1 = time.time()
    K, vol = fem.stiffness(m, D)
    land = fem.Patch.pick(m, study.picks(G.BASE)[0])
    kt = 1./(2.*(1. + study.NU_304))
    bed_k = study.K_FLANGE*np.array([1., kt, kt])
    K_base = K + land.springs(bed_k)

    # Pick cylindrical walls of the two M1.6 tapped holes (R = 0.80 at X = +-3.0, Y = y_scr).
    def on_taps(p):
        r1 = np.hypot(p[:, 0] - links.TIP_SCREW_X, p[:, 1] - y_scr)
        r2 = np.hypot(p[:, 0] + links.TIP_SCREW_X, p[:, 1] - y_scr)
        return (np.minimum(r1, r2) < 0.83) & (abs(p[:, 2]) < links.TONGUE_Z - 1e-4)

    def on_taps_palmar(p):
        return on_taps(p) & (p[:, 2] < 0.0)

    def on_dorsal_washer(p):
        r1 = np.hypot(p[:, 0] - links.TIP_SCREW_X, p[:, 1] - y_scr)
        r2 = np.hypot(p[:, 0] + links.TIP_SCREW_X, p[:, 1] - y_scr)
        rmin = np.minimum(r1, r2)
        return (abs(p[:, 2] - links.TONGUE_Z) < 1e-4) & (rmin > 0.82) & (rmin < 1.65)

    p_press, n_press = L.tip_in_drive('little_dip', 'press', 'neutral')
    _, n_side = L.tip_in_drive('little_dip', 'side', 'neutral')

    # Zone masks for honest hotspot separation.
    x, y, z = m.xyz.T
    r_tap = np.minimum(np.hypot(x - links.TIP_SCREW_X, y - y_scr), np.hypot(x + links.TIP_SCREW_X, y - y_scr))
    z_palmar_wall = (y > y_scr + 0.5) & (y < end + 0.05) & (z < -0.5) & (abs(x) < 4.5)
    z_tap_ring = (r_tap < 1.55) & (abs(z) <= links.TONGUE_Z + 0.05)
    z_tongue_root = (y > 10.5) & (y < 13.5) & (abs(z) <= links.TONGUE_Z + 0.5)
    z_drive_neck = (x > 9.4) & (y > 6.2) & (y < 9.0)

    def eval_case(mode: str, patch: fem.Patch, preload_n: float = 0.0) -> dict:
        A = fem.with_body(K_base + patch.springs(THREAD_K), *patch.rigid_body(THREAD_K, p_press))
        F = np.zeros((m.dofs + 6, 2))
        F[-6:-3, 0] = force*n_press
        F[-6:-3, 1] = force*n_side
        if preload_n > 0.0:
            # Self-equilibrating axial screw preload: +Z pull on tapped bore balanced by -Z bearing on dorsal face.
            dorsal = fem.Patch.pick(m, on_dorsal_washer)
            t_up = np.zeros((len(patch.w), 3))
            t_up[:, 2] = (2.0*preload_n)/patch.area
            t_dn = np.zeros((len(dorsal.w), 3))
            t_dn[:, 2] = -(2.0*preload_n)/dorsal.area
            f_pre = patch.traction(t_up) + dorsal.traction(t_dn)
            F[:m.dofs, 0] += f_pre
            F[:m.dofs, 1] += f_pre
        fac = fem.Factor(A)
        u_all, res = fac.solve(F)
        fac.close()
        bm, u = u_all[-6:, :], u_all[:-6, :]
        bal = max(float(np.linalg.norm(land.w @ (-land.displacement(u[:, i])*bed_k) + F[-6:-3, i])/force) for i in range(2))
        case_out = {'mode': mode, 'preload_per_screw_N': preload_n,
                    'relative_residual': float(res.max()), 'force_balance_error': bal}
        for i, way in enumerate(('press', 'side')):
            s, _ = fem.stress(m, D, u[:, i])
            vm = fem.von_mises(s)
            case_out[way] = {
                'palmar_bevel_wall_vm_MPa': round(float(vm[z_palmar_wall].max()), 1),
                'palmar_bevel_wall_p99_MPa': round(float(np.percentile(vm[z_palmar_wall], 99)), 1),
                'tap_ring_vm_MPa': round(float(vm[z_tap_ring].max()), 1),
                'tongue_root_vm_MPa': round(float(vm[z_tongue_root].max()), 1),
                'drive_neck_vm_MPa': round(float(vm[z_drive_neck].max()), 1),
                'tip_defl_mm': round(float(np.linalg.norm(bm[:3, i])), 4),
            }
        return case_out

    full_patch = fem.Patch.pick(m, on_taps)
    palmar_patch = fem.Patch.pick(m, on_taps_palmar)
    cases = [
        eval_case('thread_full_engagement', full_patch, 0.0),
        eval_case('thread_palmar_half_only', palmar_patch, 0.0),
        eval_case('thread_palmar_half_plus_150N_preload', palmar_patch, PRELOAD_N),
    ]

    wall_full = end - (y_scr + 0.80)
    try:
        from slim.tipshape import distal_tongue_bevels
        end_bevel = float(distal_tongue_bevels(L_dip)[0])
    except Exception:
        end_bevel = 0.0

    info = {
        'tag': tag, 'joint': 'little_dip', 'material': MAT_KEY,
        'links_py_sha256': _sha(Path(links.__file__)),
        'force_N': force, 'h_mm': h, 'dofs': m.dofs, **m.quality,
        'cad_volume_mm3': round(body.Volume(), 4), 'mesh_volume_mm3': round(vol, 4),
        'full_tap_wall_mm': round(wall_full, 3),
        'palmar_end_bevel_mm': round(end_bevel, 3),
        'palmar_edge_wall_mm': round(wall_full - end_bevel, 3),
        'cases': cases,
        'limitations': [
            'Smooth cylindrical bore (R=0.80 mm) with elastic bed; helical M1.6 thread flanks, root stress concentration, thread stripping, and galling are NOT modelled.',
            'PETG tip cap compliance, friction, and tongue-shoulder bearing are omitted (conservative for thread load share, non-conservative for local thread-crest crushing).',
            '7075-T651 candidate minimum yield (372 MPa) is from Alcoa plate data, not lot-tested hardware.',
        ],
        'mesh_s': round(t1 - t0, 1), 'total_s': round(time.time() - t0, 1),
    }
    if out:
        out.mkdir(parents=True, exist_ok=True)
        (out/f'little_dip_{tag}_{int(round(h*1000)):03d}.json').write_text(json.dumps(info, indent=1))
    return info


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--h', type=float, default=0.10)
    cli.add_argument('--force', type=float, default=5.0)
    cli.add_argument('--tag', default='core44')
    cli.add_argument('--out', type=Path, default=Path('.'))
    a = cli.parse_args()
    print(json.dumps(screen(a.h, a.force, a.tag, a.out), indent=1))
