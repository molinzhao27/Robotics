"""Static checks on the selected HAND20 R120 L8 CMC carrier, in mm, N and MPa.

Run the CLI under the project's one-thread wrapper. The six seat wrenches,
three self-weight loads and two preload sensitivities share one factorization.
Only compact summaries are published. The .npz files are local scratch.
"""
from __future__ import annotations

import hashlib
import json
from math import hypot
from pathlib import Path

import numpy as np
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.TopAbs import TopAbs_IN, TopAbs_ON
from OCP.gp import gp_Pnt

from engineering.fea import fem, study
from slim import drives, profile as P, thumb as T
from slim.architecture import stack as S
from slim.loads import statics

CMC, MCP = 'thumb_cmc', 'thumb_mcp'
MAT = study.MATERIALS['materials']['17-4PH H900']
GRAVITY = statics.G * .001  # N per gram
ROOT, SEAT = S.FRONT - S.CBORE_DEPTH, S.SEAT_FRONT
H900 = '17-4PH H900'
REF = np.linalg.inv(P.drive_frame(CMC)) @ P.drive_frame(MCP)
LIFT = P.thumb_seat_lift()[:3, :3]
BODY = T._cmc
FORCE_CASES = (2., 5., 7., 10.)
# Positions and neutral material are inference inputs. Named poses may change independently.
INPUTS = ('slim/architecture/stack.py', 'slim/thumb.py', 'slim/profile.py', 'slim/drives.py',
          'slim/tipshape.py', 'handcad/drives.py', 'handcad/core.py', 'config/skeleton.json',
          'engineering/fea/fem.py', 'engineering/fea/study.py', 'engineering/fea/materials.json')


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def fingerprint():
    cfg = {k: v for k, v in P.CONFIG.items() if k not in ('poses', 'pose_status', 'status')}
    base = Path(P.__file__).parents[1]
    return {'geometry_sha256': hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest(),
            'inputs_sha256': {name: digest(base / name) for name in INPUTS}}


def require_selected():
    d = P.CONFIG['digits']['thumb']
    if (d['roll'], d['seat_cant_deg'], d['wire_web_setback_mm'], d['web_edge_mm']) != (-120, 8, .65, 5.95):
        raise ValueError('This study requires the selected R120 L8 thumb')
    if not np.allclose(REF[:3, 3], [0., 24.140754979782002, -3.3927618552044834], atol=1e-8, rtol=0):
        raise ValueError('Unexpected neutral MCP centre')
    if not np.allclose(P.frames()[CMC], P.drive_frame(CMC), atol=1e-10):
        raise ValueError('Unexpected neutral frame')
    if fingerprint()['geometry_sha256'] != '5b62cd5d89d37b4805a94886587d9773322ae654663a7a739206cab823948a52':
        raise ValueError('Geometry contract differs from the R120 L8 study')


def size(h):
    """Target root land, sharp cheek, web ends, ear lanes and inner seat."""
    c, s = LIFT[1, 1], LIFT[2, 1]

    def pick(x, y, z):
        u = c*y + s*z   # station in canted web coordinates
        rho = hypot(y, z)
        root = hypot(max(9.5-x, x-10.12, 0.), max(6.2-u, u-8.75, 0.))
        # Local rear edge of the relieved web close to the ear access lanes.
        xm = -.5*x + .8660254037844386*(c*z-s*y)
        lip = hypot(max(0., xm+1.25), abs(u-15.778))
        web = min(abs(u-12.), abs(u-15.78))
        edge = min(hypot(x-9.95, rho-6.57), hypot(x-9.95, rho-8.5))
        near = min(hypot(y-a, z-b) for a, b in S.ROTOR_YZ)
        return min(.96, h+.46*root, h+.48*edge+.16*max(0., 3.-u),
                   max(h, .28)+.44*lip, max(h, .49)+.42*web,
                   max(.49, h)+.32*max(0., near-1.3),
                   max(.64, 1.18*h)+.28*max(0., 15.5-u))
    return pick


def seat_frame(xyz):
    return (xyz - REF[:3, 3]) @ REF[:3, :3]


def face_patches(m):
    """Sample actual bearing faces, including purchased ear silhouette and cutouts."""
    land = fem.Patch.pick(m, lambda p: (abs(p[:, 0]-S.ROOT_BACK) < 1e-6)
                          & (np.hypot(p[:, 1], p[:, 2]) < S.ROOT_R))
    front = fem.Patch.pick(m, lambda p: abs(seat_frame(p)[:, 0]-SEAT) < 1e-6)
    motor = BRepClass3d_SolidClassifier(drives.local_shapes()['stator'].wrapped)
    on = []
    for _, y, z in seat_frame(front.x):
        motor.Perform(gp_Pnt(SEAT+1e-4, y, z), 1e-7)
        on.append(motor.State() in (TopAbs_IN, TopAbs_ON))
    seat = front.subset(np.asarray(on))
    if not (80. < land.area < 120. and 8. < seat.area < 55.):
        raise ValueError(f'Bad patch areas {land.area}, {seat.area}')
    return land, seat


def head_patches(m, rotor):
    yz = S.ROTOR_YZ if rotor else S.EAR_YZ
    out = []
    for a, b in yz:
        def on(p):
            q = p if rotor else seat_frame(p)
            return (abs(q[:, 0] - (ROOT if rotor else S.SEAT_BACK)) < 1e-6) & (
                np.hypot(q[:, 1]-a, q[:, 2]-b) < S.I['head_diameter']/2)
        patch = fem.Patch.pick(m, on)
        if not 1.3 < patch.area < 2.65:
            raise ValueError(f'Unexpected head footprint {patch.area}')
        out.append(patch)
    return out


def self_weight(m):
    """Consistent volumetric nodal weights, full H900 density, unit down axes."""
    n = np.array([fem._tet_shape(g)[0] for g in fem.GAUSS])
    weights = np.zeros(len(m.xyz))
    for i in range(0, len(m.tet), 8000):
        t = m.tet[i:i+8000]
        _, det = fem._gradients(m.xyz[t])
        np.add.at(weights, t, (det/24) @ n)
    return weights * (MAT['density_g_cm3']*.001*GRAVITY)


def reaction(patch, tr, about):
    return np.r_[patch.w @ tr, patch.w @ np.cross(patch.x-about, tr)]


def validate(info):
    """Apply the same numerical gates when reading or writing a basis."""
    if any(info[k] != v for k, v in fingerprint().items()):
        raise ValueError('Stale carrier or elastic properties')
    tests = (info['relative_residual'] < 1.e-6, info['force_balance_error'] < 1.e-6,
             info['moment_balance_error_Nmm'] < 1.e-5, info['material'] == H900,
             abs(info['cad_volume_mm3']-1504.486853) < .001,
             abs(info['mesh_volume_mm3']/info['cad_volume_mm3']-1.) < .002,
             80. < info['land_area_mm2'] < 120., 8. < info['seat_area_mm2'] < 55.)
    if not all(tests):
        raise ValueError('Numerical or bearing-patch gate failed')


def solve(h, out):
    require_selected()
    fp = fingerprint()
    path = out / f'cmc_basis_{round(h*1000):03}.npz'
    if path.exists():
        raise FileExistsError(f'Already solved {path.name}, use the summary command')
    body = BODY()
    if len(body.Solids()) != 1 or not body.isValid() or abs(body.Volume()-1504.486853) > 1e-3:
        raise ValueError('Unexpected CMC yoke')
    print(f'Meshing h={h:g}', flush=True)
    mesh = path.with_suffix('.mesh.npz')
    if mesh.exists():
        with np.load(mesh, allow_pickle=False) as z:
            if json.loads(str(z['fingerprint'])) != fp:
                raise ValueError('Mismatched mesh cache')
            m = fem.Mesh(z['xyz'], z['tet'], z['tri'], json.loads(str(z['quality'])))
    else:
        m = fem.mesh(body, size(h), h_max=.96, threads=1)
        np.savez(mesh, xyz=m.xyz, tet=m.tet, tri=m.tri, quality=json.dumps(m.quality),
                 fingerprint=json.dumps(fp))
    print(f'{m.dofs} DOFs, {len(m.tet)} cells, {m.quality}', flush=True)
    land, seat = face_patches(m)
    root_heads = head_patches(m, True)
    ear_heads = head_patches(m, False)
    p = REF[:3, 3]
    print('Area', land.area, seat.area, [a.area for a in root_heads+ear_heads], flush=True)
    D = fem.elasticity(MAT['E_MPa'], MAT['nu'])
    bed = study.K_FLANGE*np.array([1., *([.5/(1+study.NU_304)]*2)])
    ear = study.E_304 / (S.I['stator_ear_x'][1]-SEAT)
    # Force, moment and mesh self-weight. Self-equilibrating screw pressures at
    # 1 N per head are sensitivities, never an achieved or recommended preload.
    f = np.zeros((m.dofs+6, 11))
    f[-6:, :6] = study.UNITS.T
    weight = self_weight(m)
    for k in range(3):
        f[k:-6:3, 6+k] = weight
    for patch, (y, z) in zip(root_heads, S.ROTOR_YZ, strict=True):
        f[:-6, 9] += patch.wrench([-1., 0., 0.], np.zeros(3), [ROOT, y, z])
    for patch, (y, z) in zip(ear_heads, S.EAR_YZ, strict=True):
        centre = (REF @ [S.SEAT_BACK, y, z, 1.])[:3]
        f[:-6, 10] += patch.wrench(REF[:3, 0], np.zeros(3), centre)
    f[-6:, 10] = -np.concatenate(fem.resultant(m.xyz, f[:-6, 10], p))
    K, volume = fem.stiffness(m, D)
    A = fem.with_body(K + land.springs(bed) + seat.springs(ear), *seat.rigid_body(ear, p))
    del K
    print('Solving', flush=True)
    fac = fem.Factor(A)
    u, res = fac.solve(f)
    fac.close()
    del A, fac
    print('Residuals', res, flush=True)
    bal, gap, springs = [], [], []
    for i in range(f.shape[1]):
        q = -land.displacement(u[:-6, i])*bed
        w = reaction(land, q, p) + np.concatenate(fem.resultant(m.xyz, f[:-6, i], p)) + f[-6:, i]
        bal.append(w)
        gap.append(q)
        d = u[-6:-3, i]+np.cross(u[-3:, i], seat.x-p)
        springs.append(ear*(d-seat.displacement(u[:-6, i])))
    bal = np.asarray(bal)
    print('Balance', abs(bal).max(axis=0), flush=True)
    info = dict(**fp, joint=CMC, material=H900, thumb_py_sha256=digest(Path(T.__file__)),
                h_mm=h, nodes=len(m.xyz), tets=len(m.tet), dofs=m.dofs+6,
                cad_volume_mm3=body.Volume(), mesh_volume_mm3=volume, **m.quality,
                land_area_mm2=land.area, seat_area_mm2=seat.area,
                head_area_mm2=[a.area for a in root_heads+ear_heads],
                relative_residual=float(res.max()), force_balance_error=float(abs(bal[:,:3]).max()),
                moment_balance_error_Nmm=float(abs(bal[:,3:]).max()),
                gravity_mass_g=float(weight.sum()/GRAVITY), seat_ear_k_N_mm3=ear, bed_k_N_mm3=bed.tolist())
    validate(info)
    np.savez(path, info=json.dumps(info), u=u, w=weight, q=np.array(gap),
             land_w=land.w, land_x=land.x, tr=np.array(springs), seat_w=seat.w, seat_x=seat.x)
    print(json.dumps(info, indent=1))
