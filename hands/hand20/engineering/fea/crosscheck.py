"""Checks and whole-link FEA on the actual published steel24 CAD solids.

python -m engineering.fea.crosscheck link --joint middle_mcp --h 0.10 --bed 1 --save-unit --out OUT
python -m engineering.fea.crosscheck contact --joint middle_spread --h 0.15 --force 7 --preload 150 --friction frictionless --out OUT
python -m engineering.fea.crosscheck solver --joint middle_mcp --h 0.15 --ccx ccx --out OUT

Uses the published slim.links solids directly with ZERO added or doubled fillets,
and automatically verifies that native R0.3 land and R0.5 arm fillets exist.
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

import numpy as np

from slim.architecture import stack as S
from engineering.fea import fem, geometry as G, loads as L, study

EAR_K = 193000/1.5      # N/mm3, steel ear 1.5 thick
H900 = study.MATERIALS['materials']['17-4PH H900']
MATERIAL_MAP = {
    '17-4PH H900 stainless steel': '17-4PH H900',
    '7075-T6 aluminium': '7075-T651',
}


def _peaks(m, s):
    vm, reg = fem.von_mises(s), study.regions(m.xyz, G.BASE)
    return {k: float(vm[reg[k]].max()) for k in ('land_fillet', 'arm_fillet', 'neck_front', 'screw_recess') if reg[k].any()}


def _sha(name):
    return hashlib.sha256((Path(S.__file__).parents[1]/name).read_bytes()).hexdigest()


def verify_published_fillets(body, joint: str) -> dict:
    """Automatically verify native R0.3 land + R0.5 arm fillets (+ rolled R1.0 YZ sweep on MCP/PIP) with NO doubled fillet."""
    from slim import links
    land_r = float(getattr(links, 'LAND_FILLET', 0.0))
    arm_r = float(getattr(links, 'ARM_FILLET', 0.0))
    yz_r = float(getattr(links, 'ARM_YZ_R', 0.0))
    if abs(land_r - 0.30) > 1e-6 or abs(arm_r - 0.50) > 1e-6:
        raise ValueError(f'{joint}: expected LAND_FILLET=0.30, ARM_FILLET=0.50, got {land_r}, {arm_r}')

    sharp_arm = [e for e in body.Edges() if e.geomType() == 'LINE' and e.Length() > 4.
                 and abs(e.Center().x - links.NECK) < 1e-2 and abs(e.Center().y - links.START) < 1e-2]
    if sharp_arm:
        raise ValueError(f'{joint}: found {len(sharp_arm)} unfilleted sharp arm-step edge(s)')

    arm_faces = [f for f in body.Faces() if f.geomType() == 'CYLINDER'
                 and 9.40 < f.Center().x < 9.96 and 7.95 < f.Center().y < 8.55 and f.Area() > 1.0]
    if not arm_faces:
        raise ValueError(f'{joint}: missing native cylindrical R0.5 arm fillet face')
    z0 = min(f.BoundingBox().zmin for f in arm_faces)
    z1 = max(f.BoundingBox().zmax for f in arm_faces)

    # Rolled R0.5 torus around R1.0 palmar YZ corner + runout cylinder off neck_z0 (MCP/PIP in runout33).
    rolled_torus = [f for f in body.Faces() if f.geomType() == 'TORUS'
                    and 9.40 <= f.BoundingBox().xmin <= 9.50 and abs(f.BoundingBox().xmax - links.NECK) < 0.02
                    and f.BoundingBox().ymax > links.START + 0.2]
    runout_cyl = [f for f in body.Faces() if f.geomType() == 'CYLINDER'
                  and 9.40 <= f.BoundingBox().xmin <= 9.50 and abs(f.BoundingBox().xmax - links.NECK) < 0.02
                  and f.BoundingBox().ymin >= links.START]
    expects_rolled = (not joint.endswith('_spread')) and yz_r > 0.0
    if expects_rolled and (not rolled_torus or not runout_cyl):
        raise ValueError(f'{joint}: expected rolled R0.5/R{yz_r} palmar torus & runout cylinder, got {len(rolled_torus)}, {len(runout_cyl)}')

    # Torus/revolved land fillet faces sit at X in [NECK-0.30, NECK], radius [LAND_R, LAND_R+0.30].
    land_faces = [f for f in body.Faces() if f.geomType() in ('TORUS', 'BSPLINE', 'SURFACE')
                  and abs(f.BoundingBox().xmin - (links.NECK - land_r)) < 0.05
                  and abs(f.BoundingBox().xmax - links.NECK) < 0.05]

    # Idempotency check: fusing _land_fillet() again must add ~0 volume (proves native, not missing/doubled).
    v0 = body.Volume()
    v_refused = body.fuse(links._land_fillet()).clean().Volume()
    delta_v = abs(v_refused - v0)
    if delta_v > 1e-3:
        raise ValueError(f'{joint}: re-fusing _land_fillet() changed volume by {delta_v:.6f} mm3 (native fillet missing?)')

    z_runout_min = min((f.BoundingBox().zmin for f in runout_cyl), default=z0)
    y_runout_max = max((f.BoundingBox().ymax for f in runout_cyl), default=links.START)
    return {
        'native_land_fillet_mm': land_r,
        'native_arm_fillet_mm': arm_r,
        'native_arm_yz_r_mm': yz_r if expects_rolled else 0.0,
        'added_fillets': False,
        'sharp_arm_edges': len(sharp_arm),
        'arm_fillet_faces': len(arm_faces),
        'rolled_torus_faces': len(rolled_torus),
        'runout_cyl_faces': len(runout_cyl),
        'land_fillet_faces': len(land_faces),
        're_fuse_land_volume_delta_mm3': round(float(delta_v), 6),
        'arm_strip_z': [round(float(z0), 3), round(float(z1), 3)],
        'runout_z_min': round(float(z_runout_min), 3),
        'runout_y_max': round(float(y_runout_max), 3),
        'verified': True,
    }


def published(joint: str):
    """Actual published metal solid from slim.links in its drive frame, untouched.

    Verifies native R0.3 land + R0.5 arm fillets (+ rolled R1.0 YZ palmar sweep on MCP/PIP)
    automatically and reads the published material directly from slim.links.
    """
    from slim import links, profile as P
    from handcad.core import place
    if joint.endswith('_spread'):
        body = place(links._yoke_shape(), np.linalg.inv(P.drive_frame(joint)) @ P.frames()[joint])
        target = joint.replace('spread', 'mcp')
        cad_mat = links.yoke(joint)[0].material
    elif joint.endswith('_mcp'):
        target = joint.replace('mcp', 'pip')
        body = links._metal(joint, target)
        cad_mat = links.phalanx(joint, target)[0].material
    elif joint.endswith('_pip'):
        target = joint.replace('pip', 'dip')
        body = links._metal(joint, target)
        cad_mat = links.phalanx(joint, target)[0].material
    else:
        raise ValueError(f'Unsupported joint for published(): {joint}')
    solids = body.Solids()
    if len(solids) != 1 or not solids[0].isValid():
        raise ValueError(f'{joint}: expected one valid published solid')
    solid = solids[0]
    fillets = verify_published_fillets(solid, joint)
    mat_key = MATERIAL_MAP[cad_mat]
    return solid, target, mat_key, cad_mat, fillets


def _mesh_link(joint: str, body, h: float, runout_box=None) -> fem.Mesh:
    """Mesh published link once per (joint, h, links_sha), with local refinement over the rolled palmar runout."""
    sha8 = _sha('links.py')[:8]
    cache = Path(os.environ.get('ROOT_FEA_CACHE', tempfile.gettempdir()))
    file = cache/f'pub_{joint}_{sha8}_{int(round(h*1000)):03d}.npz'
    if file.exists():
        with np.load(file) as z:
            return fem.Mesh(z['xyz'], z['tet'], z['tri'], json.loads(str(z['quality'])))
    near = study.size(G.BASE, h)

    def sz(x, y, z):
        s = near(x, y, z) if y < 10 else max(near(x, y, z), 5*h if y < 13 else 3.5*h)
        if runout_box is not None:
            y0, y1, z0, z1 = runout_box
            dx = max(9.45 - x, x - 9.95, 0.0)
            dy = max(y0 - y, y - y1, 0.0)
            dz = max(z0 - z, z - z1, 0.0)
            d = (dx*dx + dy*dy + dz*dz)**0.5
            s = min(s, 0.65*h + 0.30*d)
        return s

    m = fem.mesh(body, sz, threads=int(os.environ.get('OMP_NUM_THREADS', 1)))
    cache.mkdir(parents=True, exist_ok=True)
    np.savez(file, xyz=m.xyz, tet=m.tet, tri=m.tri, quality=json.dumps(m.quality))
    return m


def _ear_picker(joint: str, target: str):
    inv = np.linalg.inv(G.seat_frame(joint, target))

    def ears(p):
        q = p @ inv[:3, :3].T + inv[:3, 3]
        near_ear = np.min([np.hypot(q[:, 1] - a, q[:, 2] - b) for a, b in S.EAR_YZ], axis=0) < 1.6
        return (abs(q[:, 0] - S.SEAT_FRONT) < 1e-5) & near_ear
    return ears


def link(joint: str, h: float, bed: float = 1.0, force: float = 10., out=None, save_unit: bool = False):
    """Solve all 6 unit wrenches on the actual published steel solid through the real motor seat."""
    t0 = time.time()
    body, target, mat_key, cad_mat, fillets = published(joint)
    strip = tuple(fillets['arm_strip_z'])
    mat = study.MATERIALS['materials'][mat_key]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])
    rbox = None if joint.endswith('_spread') else (8.0, fillets['runout_y_max'] + 0.3, fillets['runout_z_min'] - 0.1, strip[0] + 0.2)
    m = _mesh_link(joint, body, h, runout_box=rbox)
    t1 = time.time()
    land = fem.Patch.pick(m, study.picks(G.BASE)[0])
    end = fem.Patch.pick(m, _ear_picker(joint, target))
    K, volume = fem.stiffness(m, D)
    kt = 1/(2*(1 + study.NU_304))
    bed_k = bed*study.K_FLANGE*np.array([1., kt, kt])
    p_ref, _ = L.tip_in_drive(joint, 'press', 'neutral')
    A = K + land.springs(bed_k) + end.springs(EAR_K)
    A = fem.with_body(A, *end.rigid_body(EAR_K, p_ref))
    F = np.zeros((m.dofs + 6, 6))
    F[-6:, :] = study.UNITS.T
    fac = fem.Factor(A)
    u_all, res = fac.solve(F)
    fac.close()
    body_motion, u_nodal = u_all[-6:, :], u_all[:-6, :]

    # Verify force AND moment balance across all 6 unit wrenches about p_ref.
    bal = []
    for i in range(6):
        q = -land.displacement(u_nodal[:, i])*bed_k
        got = np.concatenate([land.w @ q, (land.w[:, None]*np.cross(land.x - p_ref, q)).sum(0)])
        bal.append(got + study.UNITS[i])
    balance = float(np.abs(np.array(bal)/np.array([1]*3 + [100]*3)).max())

    # Recover stress for all 6 unit wrenches.
    unit_sig, unit_scat = [], []
    for i in range(6):
        s_i, d_i = fem.stress(m, D, u_nodal[:, i])
        unit_sig.append(s_i)
        unit_scat.append(d_i)
    unit_sig = np.array(unit_sig)
    unit_scat = np.array(unit_scat)

    out_dict = {
        'joint': joint, 'part_material': mat_key, 'cad_material': cad_mat,
        'links_py_sha256': _sha('links.py'), 'fillet_check': fillets,
        'force_N': force, 'h_fillet_mm': h, 'bed_factor': bed,
        'dofs': m.dofs, 'nodes': len(m.xyz), 'tets': len(m.tet), **m.quality,
        'relative_residual': float(res.max()), 'force_balance_error': balance,
        'cad_volume_mm3': body.Volume(), 'mesh_volume_mm3': volume,
        'arm_radius_mm': fillets['native_arm_fillet_mm'],
        'arm_strip_z': fillets['arm_strip_z'],
        'added': 'none (native published CAD fillets R0.3 land + R0.5 arm verified)',
    }
    loads = {k: L.tip_in_drive(joint, k, 'neutral') for k in ('press', 'side')}
    reg = study.regions(m.xyz, G.BASE)
    far = m.xyz[:, 1] > 9.5
    arm_set = reg['arm_fillet']
    for k, (p, n) in loads.items():
        w = np.concatenate([force*n, np.cross(p - p_ref, force*n)/100.])
        s = np.tensordot(w, unit_sig, (0, 0))
        vm = fem.von_mises(s)
        beyond = np.sort(vm[far])
        bm = body_motion @ w
        # Rolled palmar runout zone: covers the entire R0.5 torus around R1.0 YZ + tangent runout + neck exit.
        palmar_runout = ((m.xyz[:, 0] > 9.35) & (m.xyz[:, 0] < 10.02)
                         & (m.xyz[:, 1] > 7.95) & (m.xyz[:, 1] < fillets['runout_y_max'] + 0.5)
                         & (m.xyz[:, 2] < strip[0] + 0.3))
        dorsal_mask = arm_set & (m.xyz[:, 2] > strip[1] - 0.8)
        arm_union = arm_set | palmar_runout
        out_dict[k] = {
            'peak_vm_MPa': {**_peaks(m, s), 'arm_fillet': float(vm[arm_union].max())},
            'arm_peak_at': m.xyz[arm_union][vm[arm_union].argmax()].round(2).tolist(),
            'arm_palmar_end_vm_MPa': float(vm[palmar_runout].max()) if palmar_runout.any() else None,
            'arm_palmar_end_at': m.xyz[palmar_runout][vm[palmar_runout].argmax()].round(2).tolist() if palmar_runout.any() else None,
            'arm_dorsal_end_vm_MPa': float(vm[dorsal_mask].max()) if dorsal_mask.any() else None,
            'arm_dorsal_end_at': m.xyz[dorsal_mask][vm[dorsal_mask].argmax()].round(2).tolist() if dorsal_mask.any() else None,
            'arm_away_from_strip_ends_vm_MPa': float(vm[arm_set & (m.xyz[:, 2] > strip[0] + 0.8) & (m.xyz[:, 2] < strip[1] - 0.8)].max()),
            'arm_p99_vm_MPa': float(np.percentile(vm[arm_union], 99)),
            'rest_of_link_max_vm_MPa': float(vm[far].max()),
            'rest_of_link_p99_5_MPa': float(beyond[int(.995*len(beyond))]),
            'rest_of_link_at': m.xyz[far][vm[far].argmax()].round(2).tolist(),
            'tip_mm': float(np.linalg.norm(bm[:3])),
        }
    out_dict['mesh_s'] = round(t1 - t0, 1)
    out_dict['total_s'] = round(time.time() - t0, 1)

    if out:
        out_p = Path(out)
        out_p.mkdir(parents=True, exist_ok=True)
        bed_tag = '' if bed == 1.0 else f'_bed{bed:g}'
        tag = f'pub_link_{joint}_{int(round(h*1000)):03d}{bed_tag}'
        (out_p/f'{tag}.json').write_text(json.dumps(out_dict, indent=1))
        if save_unit:
            keep = np.unique(np.concatenate([np.flatnonzero(reg[k]) for k in
                                             ('land_fillet', 'arm_fillet', 'screw_recess', 'neck_front') if reg[k].any()]))
            keep = np.union1d(keep, np.unique(m.tri[:, :3]))
            np.savez_compressed(
                out_p/f'{tag}.npz',
                xyz=m.xyz[keep], sig=unit_sig[:, keep].astype('f4'),
                scatter=unit_scat[:, keep].astype('f4'),
                motion=body_motion.T, c=p_ref,
                u=np.array([u_nodal[:, i].reshape(-1, 3)[keep] for i in range(6)], 'f4'),
                tri=np.searchsorted(keep, m.tri[:, :3]),
                **{f'r_{k}': r[keep] for k, r in reg.items()},
            )
    return out_dict


def link_contact(joint: str, h: float, force: float, preload: float, friction: str = 'frictionless',
                 direction: str = 'press', pose: str = 'neutral', limit: int = 30, out=None):
    """Unbonded compression-only land + 5 elastic M1.6 screws on the actual published solid.

    friction='frictionless': zero tangential stiffness on land (screws carry 100% shear, slip bound).
    friction='tied': tangential bed stiffness kt*K_FLANGE on closed land (no-slip clamp bound).
    """
    t0 = time.time()
    body, target, mat_key, cad_mat, fillets = published(joint)
    strip = tuple(fillets['arm_strip_z'])
    mat = study.MATERIALS['materials'][mat_key]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])
    rbox = None if joint.endswith('_spread') else (8.0, fillets['runout_y_max'] + 0.3, fillets['runout_z_min'] - 0.1, strip[0] + 0.2)
    m = _mesh_link(joint, body, h, runout_box=rbox)
    land = fem.Patch.pick(m, study.picks(G.BASE)[0])
    seat = fem.Patch.pick(m, study.picks(G.BASE)[1])
    end = fem.Patch.pick(m, _ear_picker(joint, target))
    K, volume = fem.stiffness(m, D)
    kt = 1/(2*(1 + study.NU_304))
    p, n = L.tip_in_drive(joint, direction, pose)
    which = np.argmin([np.hypot(seat.x[:, 1] - a, seat.x[:, 2] - b) for a, b in S.ROTOR_YZ], axis=0)
    area = np.bincount(which, seat.w, 5)
    ks = (study.SCREW_K/area)[which][:, None]*np.ones(3)
    t_pre = np.zeros((len(seat.w), 3))
    t_pre[:, 0] = -preload/area[which]
    f_seat = seat.traction(t_pre)
    f = np.zeros(m.dofs + 6)
    f[:m.dofs] = f_seat
    f[-6:-3] = force*n
    cols, own = end.rigid_body(EAR_K, p)
    base_K = K + end.springs(EAR_K)
    closed, held = np.ones(len(land.w), bool), np.ones(5, bool)
    for step in range(1, limit + 1):
        sub = land.subset(closed)
        k_scr = ks*np.column_stack([held[which], np.ones((len(which), 2))])
        land_k = (study.K_FLANGE, kt*study.K_FLANGE, kt*study.K_FLANGE) if friction == 'tied' else (study.K_FLANGE, 0., 0.)
        A = fem.with_body(base_K + seat.springs(k_scr) + sub.springs(land_k), cols, own)
        fac = fem.Factor(A)
        u_all, res = fac.solve(f)
        fac.close()
        u_all = u_all.ravel()
        bm, u = u_all[-6:], u_all[:-6]
        new = land.displacement(u)[:, 0] < 0
        pull = np.bincount(which, seat.w*seat.displacement(u)[:, 0]*ks[:, 0], 5) + preload
        hold = pull > 0 if preload == 0 else held
        flips = int((new != closed).sum() + (hold != held).sum())
        if not flips:
            break
        closed, held = new, hold

    s, _ = fem.stress(m, D, u)
    vm, reg = fem.von_mises(s), study.regions(m.xyz, G.BASE)
    pull = np.where(held, pull, 0.)
    disp_land = land.displacement(u)
    press_n = -disp_land[:, 0]*study.K_FLANGE*closed
    F_land_x = float(land.w @ press_n)
    if friction == 'tied':
        F_land_y = float(land.w @ (-disp_land[:, 1]*kt*study.K_FLANGE*closed))
        F_land_z = float(land.w @ (-disp_land[:, 2]*kt*study.K_FLANGE*closed))
    else:
        F_land_y, F_land_z = 0.0, 0.0
    disp_seat = seat.displacement(u)
    F_scr_y = float(seat.w @ (-disp_seat[:, 1]*ks[:, 1]))
    F_scr_z = float(seat.w @ (-disp_seat[:, 2]*ks[:, 2]))
    F_land_shear = float(np.hypot(F_land_y, F_land_z))
    F_scr_shear = float(np.hypot(F_scr_y, F_scr_z))
    axial_bal = float(F_land_x - pull.sum() + force*n[0])
    shear_bal = float(np.hypot(F_land_y + F_scr_y + force*n[1], F_land_z + F_scr_z + force*n[2]))
    mu_req = float(F_land_shear/F_land_x) if (F_land_x > 1e-6 and friction == 'tied') else None
    arm_set = reg['arm_fillet']
    info = {
        'model': f'published solid, compression-only land ({friction}), 5 elastic M1.6 screws',
        'joint': joint, 'part_material': mat_key, 'links_py_sha256': _sha('links.py'),
        'direction': direction, 'pose': pose, 'friction': friction,
        'force_N': force, 'preload_N_each': preload, 'h_fillet_mm': h, 'dofs': m.dofs,
        'iterations': step, 'converged': flips == 0, 'relative_residual': float(res.max()),
        'axial_balance_N': axial_bal, 'shear_balance_N': shear_bal,
        'screw_tension_N': pull.round(1).tolist(), 'screw_max_tension_N': float(pull.max()),
        'land_normal_force_N': round(F_land_x, 2),
        'land_shear_N': round(F_land_shear, 3), 'screw_shear_N': round(F_scr_shear, 3),
        'mu_required_no_slip': None if mu_req is None else round(mu_req, 4),
        'land_closed_fraction': float(land.w[closed].sum()/land.area),
        'tip_mm': bm[:3].round(4).tolist(), 'tip_norm_mm': round(float(np.linalg.norm(bm[:3])), 4),
        'peak_vm_MPa': {k: float(vm[r].max()) for k, r in reg.items() if r.any()},
        'arm_away_from_strip_ends_vm_MPa': float(vm[arm_set & (m.xyz[:, 2] > strip[0] + 1) & (m.xyz[:, 2] < strip[1] - 1)].max()),
        'peak_at_xyz': {k: m.xyz[r][vm[r].argmax()].round(2).tolist() for k, r in reg.items() if r.any()},
        'total_s': round(time.time() - t0, 1),
    }
    if out:
        Path(out).mkdir(parents=True, exist_ok=True)
        tag = f'pub_contact_{joint}_{direction}_{force:g}_{preload:g}_{friction}_{int(round(h*1000)):03d}'
        (Path(out)/f'{tag}.json').write_text(json.dumps(info, indent=1))
    return info


def solver(h: float, ccx: str, joint: str = 'middle_mcp', force: float = 5.):
    """Independent CalculiX cross-check on the actual published solid (clamped land)."""
    t0 = time.time()
    body, target, mat_key, cad_mat, fillets = published(joint)
    strip = tuple(fillets['arm_strip_z'])
    mat = study.MATERIALS['materials'][mat_key]
    D = fem.elasticity(mat['E_MPa'], mat['nu'])
    rbox = None if joint.endswith('_spread') else (8.0, fillets['runout_y_max'] + 0.3, fillets['runout_z_min'] - 0.1, strip[0] + 0.2)
    m = _mesh_link(joint, body, h, runout_box=rbox)
    land = fem.Patch.pick(m, study.picks(G.BASE)[0])
    end = fem.Patch.pick(m, _ear_picker(joint, target))
    direction = 'press' if joint.endswith('_spread') else 'side'
    p, n = L.tip_in_drive(joint, direction, 'neutral')
    f = end.wrench(force*n, (0, 0, 0), p)
    K, _ = fem.stiffness(m, D)
    held = np.unique(land.nodes)
    clamp = np.zeros(m.dofs)
    clamp[(3*held[:, None] + np.arange(3)).ravel()] = 1e12
    import scipy.sparse as sp
    fac = fem.Factor(K + sp.diags(clamp).tocsr())
    u, res = fac.solve(f)
    fac.close()
    ours, _ = fem.stress(m, D, u)
    with tempfile.TemporaryDirectory() as tmp:
        deck = Path(tmp)/'root.inp'
        with deck.open('w') as o:
            o.write('*NODE, NSET=ALL\n')
            o.writelines(f'{i},{x:.12g},{y:.12g},{z:.12g}\n' for i, (x, y, z) in enumerate(m.xyz, 1))
            o.write('*ELEMENT, TYPE=C3D10, ELSET=PART\n')
            for i, e in enumerate(m.tet[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]] + 1, 1):
                o.write(f'{i},' + ','.join(map(str, e)) + '\n')
            o.write('*NSET, NSET=LAND\n' + ',\n'.join(map(str, held + 1)) + '\n')
            o.write(f'*MATERIAL, NAME=M\n*ELASTIC\n{mat["E_MPa"]},{mat["nu"]}\n'
                    '*SOLID SECTION, ELSET=PART, MATERIAL=M\n*STEP\n*STATIC\n*BOUNDARY\nLAND,1,3,0\n*CLOAD\n')
            for i in np.flatnonzero(f):
                o.write(f'{i//3 + 1},{i % 3 + 1},{f[i]:.12g}\n')
            o.write('*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n')
        run = subprocess.run([ccx, 'root'], cwd=tmp, capture_output=True, text=True, timeout=240)
        frd = Path(tmp)/'root.frd'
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
    a, b = _peaks(m, ours), _peaks(m, theirs)
    return {
        'solver': next((x.strip(' *') for x in run.stdout.splitlines() if 'Version' in x), 'CalculiX'),
        'joint': joint, 'part_material': mat_key, 'links_py_sha256': _sha('links.py'),
        'fillet_check': fillets, 'h_fillet_mm': h, 'dofs': m.dofs, 'force_N': force,
        'direction': direction, 'support': 'land nodes fixed, ear patch linear wrench',
        'relative_residual': float(res.max()),
        'ours_vm_MPa': a, 'calculix_vm_MPa': b,
        'peak_difference': {k: abs(a[k]/b[k] - 1) for k in a},
        'max_displacement_mm': [float(np.linalg.norm(u.reshape(-1, 3), axis=1).max()),
                                float(np.linalg.norm(w, axis=1).max())],
        'displacement_field_difference': float(np.linalg.norm(u.reshape(-1, 3) - w)/np.linalg.norm(w)),
        'total_s': round(time.time() - t0, 1),
    }


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('what', choices=('link', 'contact', 'solver'))
    cli.add_argument('--h', type=float, default=.15)
    cli.add_argument('--joint', default='middle_mcp')
    cli.add_argument('--bed', type=float, default=1.0)
    cli.add_argument('--force', type=float, default=10.0)
    cli.add_argument('--preload', type=float, default=150.0)
    cli.add_argument('--friction', default='frictionless', choices=('frictionless', 'tied'))
    cli.add_argument('--direction', default='press')
    cli.add_argument('--pose', default='neutral')
    cli.add_argument('--save-unit', action='store_true')
    cli.add_argument('--ccx', default='ccx')
    cli.add_argument('--out', default='.')
    a = cli.parse_args()
    Path(a.out).mkdir(parents=True, exist_ok=True)
    if a.what == 'link':
        r = link(a.joint, a.h, a.bed, a.force, out=a.out, save_unit=a.save_unit)
    elif a.what == 'contact':
        r = link_contact(a.joint, a.h, a.force, a.preload, a.friction, a.direction, a.pose, out=a.out)
    else:
        r = solver(a.h, a.ccx, a.joint, a.force)
        (Path(a.out)/f'crosscheck_solver_{a.joint}.json').write_text(json.dumps(r, indent=1))
    print(json.dumps(r, indent=1))
