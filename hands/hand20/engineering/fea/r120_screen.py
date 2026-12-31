"""R120 L8 reduction of the unit displacement fields, without another solve."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from engineering.fea import fem, loads as L
from engineering.fea.r120 import (CMC, MCP, GRAVITY, REF, LIFT, MAT, FORCE_CASES,
                                  fingerprint, require_selected, seat_frame, solve, validate)
from slim import drives, profile as P, thumb as T
from slim.architecture import stack as S
from slim.loads import ledger, statics

JOINTS = tuple(j.name for j in statics.CHAINS['thumb'])
FACE = np.array([S.ROOT_BACK, 0., 0.])
NORMAL = REF[:3, 0]


def masses():
    """CAD-defined assembly, excluding covers and wires. Mass points follow actual owners."""
    frames = P.frames()
    rows = []
    for part in [*T.build(), *drives.build()]:
        if part.link not in JOINTS:
            continue
        prop = GProp_GProps()
        BRepGProp.VolumeProperties_s(part.shape.wrapped, prop, 1e-6)
        w = np.array(prop.CentreOfMass().Coord())
        meta = part.meta
        if 'mass_g' in meta:
            mass = meta['mass_g']
        else:
            rho = next(d for k, d in ledger.DENSITY if k in part.material.lower())
            mass = rho*prop.Mass()*.001
        frame = frames[part.link]
        local = frame[:3, :3].T @ (w-frame[:3, 3])
        rows.append(dict(name=part.name, link=part.link, g=mass, local_mm=local.tolist()))
    if len(rows) != 50 or not np.isclose(sum(r['g'] for r in rows if r['name'].startswith('drive_')), 80.4):
        raise ValueError('Unexpected moving thumb inventory')
    return rows


def totals(items, origin):
    m = sum(v for v, _ in items)
    h = sum(v*(p-origin) for v, p in items)
    return m, h


class Loads:
    def __init__(self, rows, pose='neutral'):
        self.pose = pose
        frames = P.frames(pose)
        carrier = frames[CMC]       # rotating output, not the stator in a bent pose
        inv = np.linalg.inv(carrier)
        self.rot = carrier[:3, :3]
        self.tip = (inv @ np.r_[P.tips(pose)['thumb'], 1.])[:3]
        self.dirs = self.rot.T @ frames['thumb_ip'][:3, :3]
        self.shaft = []
        mass = {}
        for r in rows:
            x = (inv @ frames[r['link']] @ [*r['local_mm'], 1.])[:3]
            mass[r['name']] = (r['g'], x)
        for i, joint in enumerate(statics.CHAINS['thumb']):
            transform = inv @ frames[joint.name]
            o, a = transform[:3, 3], transform[:3, :3] @ joint.axis
            moving = [mass[r['name']] for r in rows if r['link'] in JOINTS[i:]]
            m, h = totals(moving, o)
            self.shaft.append((joint.name, np.cross(a, self.tip-o), GRAVITY*np.cross(a, h), m))
        # Rigid MCP seat includes ear fastener weight. The CMC root screws weigh on
        # the rotor directly. Exclude their weight from the yoke continuum.
        distal = [mass[r['name']] for r in rows if r['link'] in (MCP, 'thumb_ip') or
                  (r['link'] == CMC and r['name'].startswith(('drive_thumb_mcp_', 'thumb_mcp_ear_screw_')))]
        self.m, self.h = totals(distal, REF[:3, 3])
        self.selfmass, self.com = mass['thumb_cmc_yoke']

    def cap(self, n, cap=L.RATED, gravity=True):
        limits = []
        for name, b, g, _ in self.shaft:
            lever = b @ n
            weight = np.linalg.norm(g) if gravity else 0.
            if abs(lever) > 1e-10:
                d = np.sign(lever)*g/np.linalg.norm(g) if weight > 0. else np.zeros(3)
                limits.append(((cap-weight)/abs(lever), name, d))
        return min(limits, key=lambda q: q[0])

    def basis(self, force, down, clamp=(0., 0.)):
        fg = GRAVITY*self.m*down
        mom = np.cross(self.tip-REF[:3, 3], force) + GRAVITY*np.cross(self.h, down)
        return np.r_[force+fg, mom/100., down, clamp]

    def interfaces(self, w):
        force, about = w[:3], w[3:6]*100.
        gravity = GRAVITY*self.selfmass*w[6:9]
        ear = REF[:3, :3].T
        return {
            'rotor': (force+gravity, about+np.cross(REF[:3, 3]-FACE, force)+np.cross(self.com-FACE, gravity)),
            'ear': (ear@force, ear@(about-np.cross(S.SEAT_FRONT*NORMAL, force)))}

    def cases(self):
        for label, n in [('press', self.dirs[:, 2]), ('side', self.dirs[:, 0])]:
            # Zero-g static probes and upper overload comparisons.
            for f in FORCE_CASES:
                yield f'{label}_{f:g}N', f*n, np.zeros(3)
            for f in (5., 7.):
                yield f'{label}_{f:g}N_aligned_g', f*n, n
            for cap in (140., 210., L.RATED, L.PEAK):
                f, name, d = self.cap(n, cap)
                yield f'{label}_{cap:g}Nmm_lim_{name}', f*n, d
        # Along the straight thumb a force can have zero moment about every
        # shaft. Do not infer any finite axial load rating from motor torque.
        for f in FORCE_CASES:
            yield f'axial_pull_{f:g}N', f*self.dirs[:, 1], np.zeros(3)
            yield f'axial_push_{f:g}N', -f*self.dirs[:, 1], np.zeros(3)
        combined = self.dirs @ [2., 0., 5.]
        yield 'combined_5press_2side_aligned_g', combined, combined/np.linalg.norm(combined)


def screw_group(which, force, moment):
    """Rigid equal-stiffness bolt group. Axial loads are signed separating demand.

    In-plane loads use direct shear plus torsion about the actual group centroid.
    No bearing friction is credited. Compression is carried by the joint face.
    """
    yz = np.asarray(S.ROTOR_YZ if which == 'rotor' else S.EAR_YZ)
    centroid = yz.mean(0)
    y, z = (yz-centroid).T
    mc = moment - np.cross(np.r_[0., centroid], force)
    axial = np.linalg.lstsq(np.array([np.ones(len(y)), z, -y]),
                            [force[0], mc[1], mc[2]], rcond=None)[0]
    shear = force[1:]/len(y) + np.column_stack((-z, y))*mc[0]/(y@y+z@z)
    forces = np.column_stack((axial, shear))
    error = np.r_[forces.sum(0)-force, np.cross(np.column_stack((y*0, yz)), forces).sum(0)-moment]
    if np.max(abs(error)) > 1e-8:
        raise ArithmeticError('Screw group failed equilibrium')
    norm = np.linalg.norm(shear, axis=1)
    positive = np.maximum(0., axial)
    return dict(centroid_yz_mm=centroid, demand_xyz_N=forces, max_opening_N=positive.max(),
                max_in_plane_N=norm.max(), axial_station=1+int(axial.argmax()),
                shear_station=1+int(norm.argmax()), equilibrium_error=float(abs(error).max()),
                stress_proxy_MPa=np.sqrt(positive**2+3*norm**2).max()/1.27,
                full_separation_proxy_mu_at_150N=(
                    (norm/(150.-positive)).max() if positive.max()<150. else None))


def zones(xyz):
    x, y, z = (xyz @ LIFT).T
    r = np.hypot(y, z)
    ear_x, ear_y, ear_z = seat_frame(xyz).T
    near = np.min([np.hypot(ear_y-a, ear_z-b) for a,b in S.EAR_YZ], axis=0)
    return {
        'land_step': (r>=6.25) & (r<=6.95) & (x>=9.50) & (x<10.30),
        'cheek_transition': (r>=8.1) & (r<=8.9) & (x>=9.35) & (x<10.3) & (y>5.8),
        'rear_web': (y>=11.6) & (y<15.779) & (ear_x<0.),
        'web_lip': (y>=15.3) & (y<16.6),
        'ear_clearance': (near<2.35) & (ear_x<-.9),
        'seat_plate': y>=15.779,
        'whole': np.ones(len(x),bool)}


def spectrum(array):
    """Exact maximum VM over unit directions for each row of a (node,3,6) map."""
    d = array.copy()
    d[:, :, :3] -= d[:, :, :3].mean(axis=2,keepdims=True)
    d[:, :, :3] *= np.sqrt(1.5)
    d[:, :, 3:] *= np.sqrt(3.)
    return np.linalg.eigh(d @ d.transpose(0,2,1))


def scalar(value):
    if isinstance(value, dict):
        return {k:scalar(v) for k,v in value.items()}
    if isinstance(value, (list,tuple,np.ndarray)):
        return [scalar(v) for v in value]
    if isinstance(value, (float,np.floating)):
        return round(float(value),10)
    if isinstance(value, np.integer):
        return int(value)
    return value


def stress_cache(prefix):
    """Recover corners, plus independent Gauss-point fields for finite-volume stress."""
    with np.load(prefix.with_suffix('.mesh.npz'),allow_pickle=False) as z:
        m = fem.Mesh(z['xyz'],z['tet'],z['tri'])
        if json.loads(str(z['fingerprint'])) != fingerprint():
            raise ValueError('Mesh and geometry do not match')
    with np.load(prefix.with_suffix('.npz'),allow_pickle=False) as z:
        data = dict(z)
    info = json.loads(str(data['info']))
    validate(info)
    if (len(m.xyz),len(m.tet),m.dofs+6) != (info['nodes'],info['tets'],info['dofs']):
        raise ValueError('Basis and mesh do not match')
    D = fem.elasticity(MAT['E_MPa'],MAT['nu'])
    u = data['u'][:-6].reshape(len(m.xyz),3,-1)
    motion = data['u'][-6:]
    fields = prefix.with_suffix('.fields.npz')
    if fields.exists():
        with np.load(fields,allow_pickle=False) as z:
            sig, gauss = z['sig'], z['gauss']
            if sig.shape != (len(m.xyz),11,6) or gauss.shape != (4*len(m.tet),11,6):
                raise ValueError('Stress fields and mesh do not match')
            return m, data, info, motion, sig, gauss, z['points'], z['weights']
    n, nl = len(m.xyz), u.shape[-1]
    total, count = np.zeros((n,nl,6)), np.zeros(n)
    gauss = np.empty((len(m.tet),4,nl,6))
    points = np.empty((len(m.tet),4,3))
    weights = np.empty((len(m.tet),4))
    N = np.array([fem._tet_shape(g)[0] for g in fem.GAUSS])
    for i in range(0,len(m.tet),3000):
        sl = slice(i, i+3000)
        t = m.tet[sl]
        grad, det = fem._gradients(m.xyz[t])
        weights[sl] = det/24.
        points[sl] = N @ m.xyz[t]
        strains = fem._strain_matrix(grad) @ u[t].reshape(len(t),1,30,nl)
        gauss[sl] = (D @ strains).transpose(0,1,3,2)
        corners = np.einsum('ag,egkl->eakl',fem._EXTRAP,gauss[sl])
        c = np.concatenate([corners,np.stack([(corners[:,a]+corners[:,b])/2 for a,b in fem.EDGES],1)],1)
        np.add.at(total,t,c)
        np.add.at(count,t,1)
    sig = total/count[:,None,None]
    gauss, points, weights = gauss.reshape(-1,nl,6), points.reshape(-1,3), weights.ravel()
    np.savez(fields,sig=sig,gauss=gauss,points=points,weights=weights)
    return m,data,info,motion,sig,gauss,points,weights

def wpercent(values, weights, q):
    i = np.argsort(values)
    p = np.cumsum(weights[i])
    return values[i[np.searchsorted(p, q*p[-1])]]


def vm(sig, w):
    return fem.von_mises(np.einsum('nij,i->nj',sig,w))


def interface_checks(data, w):
    vals = {}
    for name, tr, weights, direction in (
        ('rotor',data['q'],data['land_w'],np.array([1.,0.,0.])),
        ('ear',data['tr'],data['seat_w'],-NORMAL)):
        pressure = np.einsum('i,ipj,j->p',w,tr,direction)
        vals[name] = {'tensile_area_pct':100.*weights[pressure<0].sum()/weights.sum(),
                      'tensile_integral_N':weights@np.maximum(0.,-pressure),
                      'peak_tensile_MPa':max(0.,-pressure.min()),
                      'peak_compressive_MPa':max(0.,pressure.max())}
    return vals


def screen(path, rows, selected, detailed):
    m,data,info,motion,sig,gauss,points,weights = stress_cache(path)
    nodal, volume = zones(m.xyz),zones(points)
    if not all(v.any() for v in nodal.values()) or not all(v.any() for v in volume.values()):
        raise ValueError('Missing region')
    ld = Loads(rows)
    U = np.eye(3)
    strength = {}
    for kind,W in [('force', [ld.basis(e, e*0) for e in U]),
                   ('gravity', [ld.basis(e*0, e) for e in U])]:
        scale = np.einsum('niw,ki->nkw',sig,np.asarray(W),optimize=True)
        lam, vec = spectrum(scale)
        strength[kind] = (np.sqrt(np.maximum(0.,lam[:,-1])), vec[:,:,-1])
    tip, direction = strength['force']
    grav = strength['gravity'][0]
    info.update(force_N=2., zones={})
    for name,on in nodal.items():
        idx = np.flatnonzero(on)[tip[on].argmax()]
        n = direction[idx]
        w = ld.basis(n*2.,np.zeros(3))
        vn = vm(sig[on],w)
        pick = volume[name]
        vg = vm(gauss[pick],w)
        if not np.isclose(vn.max(),2*tip[idx],rtol=1e-7):
            raise ArithmeticError('Incorrect maximum direction')
        info['zones'][name] = dict(nodes=int(on.sum()),volume_mm3=weights[pick].sum(),
            peak_vm_MPa=vn.max(), p99_5_vm_MPa=np.percentile(vn,99.5), at_xyz=m.xyz[idx],
            canted_xyz=m.xyz[idx]@LIFT, direction_CMC=n, direction_ip=ld.dirs.T@n,
            weighted_p99_5_MPa=wpercent(vg,weights[pick],.995),
            volume_rms_MPa=np.sqrt(np.average(vg**2,weights=weights[pick])),
            upper_5N_plus_any_g_MPa=(5.*tip[on]+grav[on]).max(),
            upper_7N_plus_any_g_MPa=(7.*tip[on]+grav[on]).max())
    out={}
    # Explicit pose list is optional. Every pose uses the rotating CMC frame.
    for pose in selected:
        ld = Loads(rows,pose)
        case_rows = {}
        cases = list(ld.cases())
        if pose=='neutral':
            n = direction[tip.argmax()]
            cases.append(('worst_5N',5.*n,n*0))
            cases.append(('worst_7N',7.*n,n*0))
        for label,force,g in cases:
            w = ld.basis(force,g)
            s = vm(sig,w)
            u = motion@w
            d = u[:3]+np.cross(u[3:],ld.tip-REF[:3,3])
            row = dict(peak_vm_MPa=s.max(),tip_displacement_mm=np.linalg.norm(d),
                       root_peak_MPa=max(s[nodal[k]].max() for k in ('land_step','cheek_transition')),
                       web_peak_MPa=s[nodal['rear_web']].max(),
                       lip_peak_MPa=s[nodal['web_lip']].max(),
                       ear_clearance_MPa=s[nodal['ear_clearance']].max())
            if detailed:
                row.update(force_CMC_N=force, down_CMC=g, at_xyz=m.xyz[s.argmax()],
                           seat_wrench=np.r_[w[:3],100.*w[3:6]],
                           torque_Nmm={k:b@force+gravity@g for k,b,gravity,_ in ld.shaft})
                for group,(f,mc) in ld.interfaces(w).items():
                    row[group] = dict(force_N=f,moment_Nmm=mc,tilt_Nmm=np.linalg.norm(mc[1:]),
                                      screw_group=screw_group(group,f,mc))
                if label in ('worst_5N','worst_7N','press_350Nmm_lim_thumb_opposition','side_350Nmm_lim_thumb_cmc',
                             'combined_5press_2side_aligned_g'):
                    row['preload_sensitivity']={}
                    for preload in (0.,50.,150.):
                        z = ld.basis(force,g,[preload]*2)
                        field = vm(sig,z)
                        j = field.argmax()
                        row['preload_sensitivity'][str(int(preload))] = dict(
                            peak_vm_MPa=field[j],at_xyz=m.xyz[j],contact=interface_checks(data,z),
                            rear_web_MPa=field[nodal['rear_web']].max())
            case_rows[label]=row
        out[pose]=dict(tip_CMC_mm=ld.tip, shaft_arm_singular_values_mm=np.linalg.svd(
                         np.array([b for _,b,_,_ in ld.shaft]),compute_uv=False),
            shaft={k:dict(mass_g=mass,tip_moment_arm_mm=b,gravity_torque_Nmm=g,
                          press_mm=b@ld.dirs[:,2],side_mm=b@ld.dirs[:,0],
                          axial_mm=b@ld.dirs[:,1]) for k,b,g,mass in ld.shaft},
            ratings={name:{str(int(cap)):dict(force_N=f,limiting_joint=k,down_CMC=down)
                          for cap in (140.,210.,L.RATED,L.PEAK)
                          for f,k,down in [ld.cap(n,cap)]}
                     for name,n in [('press',ld.dirs[:,2]), ('side',ld.dirs[:,0])]},
            seat_mass_g=ld.m, seat_first_moment_g_mm=ld.h,cases=case_rows)
    return scalar(info),scalar(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action',choices=('solve','mass','reduce'))
    ap.add_argument('--runs',type=Path,required=True)
    ap.add_argument('--h',type=float)
    ap.add_argument('--detailed',action='store_true')
    ap.add_argument('--poses',nargs='+',default=['neutral'])
    a = ap.parse_args()
    require_selected()
    a.runs.mkdir(exist_ok=True,parents=True)
    mp = a.runs/'cmc_mass.json'
    if a.action=='mass':
        mp.write_text(json.dumps(dict(**fingerprint(),rows=masses()),indent=1,allow_nan=False)+'\n')
        return
    if a.h is None or not np.isfinite(a.h) or a.h <= 0 or not np.isclose(a.h*1000, round(a.h*1000)):
        ap.error('--h must be a positive whole number of micrometres, supplied in mm')
    if a.action=='solve':
        solve(a.h,a.runs)
        return
    led = json.loads(mp.read_text())
    if any(led[k]!=v for k,v in fingerprint().items()):
        raise ValueError('Stale mass cache')
    base = a.runs/f'cmc_basis_{round(a.h*1000):03}'
    info, cases = screen(base,led['rows'],a.poses,a.detailed)
    if info['h_mm'] != a.h:
        raise ValueError('Basis size mismatch')
    name = 'cmc' if a.poses==['neutral'] else 'cmc_poses'
    out = dict(release=False,mesh=info,cases=cases)
    if name.endswith('poses'):
        out['profile_sha256']=statics.profile_sha256()
    (a.runs/f'{name}_{round(a.h*1000):03}.json').write_text(json.dumps(out,indent=1,allow_nan=False)+'\n')
    print(json.dumps(info['zones'],indent=1))

if __name__=='__main__':
    main()
