"""Local, bounded fitting of an unloaded cup-to-thumb approach on production triangles.

All functions return candidates, never a motion permission. None writes a pose,
a waypoint or a profile. An exact CAD and full-scene recheck is mandatory
after any change to a candidate. Lengths are millimetres and angles degrees.
"""
from __future__ import annotations

import numpy as np
from scipy.optimize import brentq, lsq_linear

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.reach.contact_rules import on_pad, pulp_contact_ok


def require(ok, why):
    if not ok:
        raise ValueError(why)


def legal(q):
    require(set(q) == set(P.JOINTS) and np.isfinite(list(q.values())).all(), 'bad pose')
    require(not P.motion_warnings(q) and not G.plate_warnings(q), 'joint, spread or curl rule')
    require(P.feasible_pose(q) == q, 'would clip pose')


def differential(d, q, points):
    """Material-point relative velocity of thumb minus finger, in mm per degree."""
    frames = P.frames(q)
    joints = [j for j in P.joints() if j.digit in (d,'thumb')]
    require([j.digit for j in joints] == [d]*4 + ['thumb']*4, 'unexpected joint order')
    cols = []
    for j in joints:
        k = int(j.digit == 'thumb')
        T = frames[j.name]
        r = np.asarray(points[k]) - T[:3,3]
        cols.append((2*k-1) * np.cross(T[:3,:3] @ j.axis, r))
    limits = np.asarray([j.limits for j in joints], dtype=float)
    return [j.name for j in joints], np.stack(cols, axis=1) * (np.pi/180.), limits.T


def project(pads, d, seed, target=.17, tolerance=2.e-5):
    """Fit eight active axes to a prescribed positive gap from a nearby separated seed.

    Move along the gradient of the measured distance. Remove saturated axes,
    penalize spread motion and backtrack on non-improving or colliding steps.
    The other twelve joint angles stay fixed. Reject a poor landing.
    """
    require(0. < target <= .25 and 0. < tolerance <= .0001, 'invalid gap request')
    q, weights = dict(seed), np.array([.06,1.,.9,1.,.4,.7,.45,.65])
    legal(q)
    for iteration in range(13):
        w = pads.measure(d, q, True)
        residual = target - w['gap_mm']
        if abs(residual) < tolerance:
            f,t = w['finger'],w['thumb']
            require(w['gap_mm'] <= .25 and on_pad(f) and on_pad(t)
                    and f['point_mm'][2] < 0. and t['point_mm'][2] < 1.5
                    and pulp_contact_ok(f['point_mm'][1], pads.local[d][:,:,1].min())
                    and (d != 'little' or f['point_mm'][0] < -5.), 'missed pad zone')
            return q, w, iteration
        names, J, (lo,hi) = differential(d,q,w['world_witness_mm'])
        grad = w['normal_finger_to_thumb'] @ J
        x = np.array([q[k] for k in names])
        active = weights*grad
        active[((x-lo < 1.e-6) & (active*residual < 0.)) |
               ((hi-x < 1.e-6) & (active*residual > 0.))] = 0.
        require(active @ grad > 1.e-9, 'no closing authority within the stops')
        direction = active * residual/(active @ grad)
        for scale in 2.**(-np.arange(9)):
            trial = q | dict(zip(names, map(float,np.clip(x+scale*direction,lo,hi)), strict=True))
            try:
                legal(trial)
                g = pads.measure(d, trial)
            except ValueError:
                continue
            if abs(g - target) < abs(residual):
                q = trial
                break
        else:
            raise ValueError('no locally improving separated step')
    raise ValueError('local fit did not converge')


def approach(pads, d, q, cad):
    """Reconstruct an 8 mm pregrasp and the final finger-only stroke from the CAD normal."""
    legal(q)
    points = np.array(cad['world_witness_mm'])
    n = np.array(cad['normal_finger_to_thumb'])
    require(np.allclose(points[1]-points[0], n*cad['exact_gap_mm'], rtol=0, atol=1.e-6)
            and abs(np.linalg.norm(n)-1.) < 1.e-6, 'inconsistent CAD normal')
    names, J, (lo,hi) = differential(d,q,points)
    x = np.array([q[k] for k in names])
    def candidate(z):
        return q | dict(zip(names, map(float,z), strict=True))
    fixed = pads.measure(d,q)
    require(0. < fixed <= .25, 'wrong endpoint gap')
    # Solve a normal retreat with the thumb fixed. Retain room for the idle fingers.
    choices = []
    for back in (.82,.72,.64,.56,.50,.46,.42):
        for fraction in (1.,.85,.65,.45,.25,.10,0.):
            spread = (np.linalg.pinv(J[:,:4]) @ (back*n))[0]*fraction
            bends = np.linalg.lstsq(J[:,1:4],back*n-spread*J[:,0],rcond=None)[0]
            step = np.r_[spread,bends,np.zeros(4)]
            if np.any(x+step < lo+.30) or np.any(x+step > hi-.30):
                continue
            near = candidate(x+step)
            if min(P.finger_gaps(near).values()) < .62 or P.motion_warnings(near) or G.plate_warnings(near):
                continue
            mm = pads.measure(d, near)
            if not .614 <= mm <= 1.15:
                continue
            # Track the CAD material points over the last 0.01% of the closing stroke.
            F, F0 = P.frames(q), P.frames(candidate(x+.0001*step))
            v = [((F0[j] @ np.linalg.inv(F[j])-np.eye(4)) @ np.r_[p,1.])[:3]
                 for j,p in zip((d+'_dip','thumb_ip'),points,strict=True)]
            relative = v[1]-v[0]
            angle = np.degrees(np.arccos(np.clip(relative@n/np.linalg.norm(relative),-1.,1.)))
            cost = angle + max(0.,.75-mm)*25. + abs(mm-.86)*.65 + np.linalg.norm(step)*.14
            choices.append((cost,angle,near))
    require(bool(choices), 'no separated final stroke')
    _, angle, near = min(choices,key=lambda item:item[0])
    require(angle <= 45., 'oblique final stroke')
    legal(near)
    lo,hi = lo+.45, hi-.45
    lo[5] = max(lo[5],5.6)
    scales = np.array([.6,5.,5.,4.,3.,3.,4.,4.])
    best = lsq_linear(np.vstack([J,np.diag(.08/scales)]),np.r_[8.*n,np.zeros(8)],
                      bounds=(lo-x,hi-x),tol=1.e-11)
    require(best.success, 'backoff tangent unavailable')
    # Close the residual on the triangles instead of trusting the linearized pose.
    root = brentq(lambda s:pads.measure(d,candidate(x+s*best.x))-fixed-8., 0.,1.10,xtol=1.e-10)
    pre = candidate(x+root*best.x)
    legal(pre)
    return pre, near


def replay(pads, d, contacts, cad):
    """Regression evidence only. Recreate both approaches without replacing the registered program."""
    pre, near, q = contacts
    a, b = approach(pads,d,q,cad)
    seed = {j: q[j]+.08*(near[j]-q[j]) for j in P.JOINTS}
    fitted, w, count = project(pads,d,seed)
    errors = [max(abs(i[k]-j[k]) for k in P.JOINTS) for i,j in [(pre,a),(near,b)]]
    return dict(pregrasp_max_axis_change_deg=errors[0], near_max_axis_change_deg=errors[1],
                seed_gap_mm=pads.measure(d,seed), projected_gap_mm=w['gap_mm'], iterations=count,
                fixed_idle_axes=sum(j not in [p.name for p in P.joints() if p.digit in (d,'thumb')]
                                    and q[j] == fitted[j] for j in P.JOINTS),
                note='Independent local fit from an 8% retreat. The registered program remains unchanged.')
