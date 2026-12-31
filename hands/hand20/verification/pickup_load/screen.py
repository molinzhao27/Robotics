"""Full-rate dynamic screen only. A screen result is never a full clearance verdict."""
from __future__ import annotations
from collections import defaultdict
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

from simulation.model import xml
from slim.simulation import audit, score, grasp as g
from scene import Scene, OUT, check, write, rss, doc
from verify import held, recipe, cases, with_mass, challenge, trial, cyl, ball, block


def controls_for(spec, t, axis, release=False):
    tr = trial(spec)
    pre, grip = map(lambda a:np.deg2rad(np.ravel(a)), (tr.pre,tr.grip))
    u = g._ramp(t, g.CLOSE, g.PRELOAD)
    if tr.shape == 'box':
        finger = block.monotone_sync_ramp(u, spec.f_finger_touch, spec.sync_u_target)
        thumb = block.monotone_sync_ramp(u, spec.f_thumb_touch, spec.sync_u_target)
    elif tr.shape == 'sphere':
        if abs(spec.early_power-1.) > 1e-6:
            u = np.power(np.clip(u,0.,1.), spec.early_power)
        finger = ball.monotone_lead_ramp(u, -.5*spec.th_lead)
        thumb = ball.monotone_lead_ramp(u, +.5*spec.th_lead)
    else:
        finger = thumb = u
    scale = np.empty((len(t),20))
    scale[:,:16] = finger[:,None]
    scale[:,16:] = thumb[:,None]
    if release:
        scale *= (1.-g._ramp(t,g.RELEASE_START,g.RELEASE_END))[:,None]
    targets = pre + scale*(grip-pre)
    stage = (-g.APPROACH*g._ramp(t,g.START,g.CLOSE)[:,None]*axis[None,:]
             +g.LIFT*g._ramp(t,g.RAISE,g.HOLD)[:,None]*np.array([[0.,0.,1.]]))
    return np.column_stack((targets,stage))


def measure(scene, spec, mode='nominal', history=None, place=False, observe_s=0.):
    rig, tr = scene.rig, trial(spec)
    kw = challenge(tr,mode)
    dt, mu = kw.get('dt',.001), kw.get('mu',.25)
    g.check(rig,tr)
    options = dict(mu=mu,cad=scene.cad)
    if tr.shape=='box':
        axis = np.asarray(spec.oblique.approach_axis_world)
        tree = block.build_oblique_scene(rig,scene.inertials,spec.oblique,
                world_offset_mm=kw.get('world_offset_mm',(0.,0.,0.)),**options)
    else:
        builder = ball.build_tilted_sphere_scene if tr.shape=='sphere' else cyl.build_cyl_scene
        tree,axis = builder(rig,scene.inertials,spec,off_kw=kw.get('off_kw'),**options)
    m = mj.MjModel.from_xml_string(xml(tree))
    tree.find("worldbody/body[@name='object']/geom").set("mass","variable")
    shape_hash = sha256(xml(tree).encode()).hexdigest()
    m.opt.timestep=dt
    if kw.get('unpowered'):
        m.opt.disableactuator=1
    d = mj.MjData(m)
    palm,obj = m.body('palm').id,m.body('object').id
    go = m.geom('object').id
    fixtures = {m.geom('table').id}
    if tr.stand_mm:
        fixtures.add(m.geom('stand').id)
    check(abs(m.body_mass[obj]*1000 - tr.mass_g)<1e-8, 'mass mismatch')
    check(np.allclose(m.geom_size[go][:len(tr.size_mm)], np.asarray(tr.size_mm)*.001), 'object size')
    check(np.allclose(m.actuator_forcerange[:20],[-.21,.21]), 'torque cap')
    check(np.isclose(m.geom_friction[go,0],mu), 'contact friction')
    joints,groups = rig.sk.JOINTS, (*rig.sk.DIGITS,'palm')
    qi = [m.joint(j).qposadr[0] for j in joints]
    vi = [m.joint(j).dofadr[0] for j in joints]
    duration = g.END+2.5+observe_s if place else g.END
    t = np.arange(round(duration/dt))*dt
    n = len(t)
    controls = controls_for(spec,t,axis,kw.get('release',False))
    if place:
        check(mode in ('nominal','half_step') and tr.shape in ('box','cylinder'),'place scope')
        # Preserve the entire 4.55 s pickup. Lower 60 mm, settle 250 ms,
        # reopen over the native 450 ms and reverse the approach once.
        after=t>=g.END
        v=t[after]-g.END
        controls[after,22] -= g.LIFT*g._ramp(v,0.,.75)
        opening=g._ramp(v,1.,1.45)
        pre,grip=map(lambda a:np.deg2rad(np.ravel(a)),(tr.pre,tr.grip))
        controls[after,:20] = pre + (1.-opening[:,None])*(grip-pre)
        controls[after,20:] += g.APPROACH*g._ramp(v,1.45,2.)[:,None]*axis[None,:]
    d.qpos[qi] = controls[0,:20]
    mats = {part["name"]:part["material"] for part in scene.data["parts"]}
    parts,group = {},{}
    for i in range(m.ngeom):
        if i in fixtures or i == go:
            continue
        group[i] = groups.index(m.body(m.geom_bodyid[i]).name.split('_')[0])
        name = m.geom(i).name
        parts[i] = audit.part_of(name) if name.startswith('cad_') else name
    def permitted(i,j):
        return bool((m.geom_contype[i]&m.geom_conaffinity[j]) or (m.geom_contype[j]&m.geom_conaffinity[i]))
    def coverage(target):
        active=[i for i in group if permitted(i,target)]
        return dict(parts=len({parts[i] for i in active}),slabs=len(active),
                    non_slab=[parts[i] for i in active if not m.geom(i).name.startswith('cad_')])
    masks={m.geom(j).name:coverage(j) for j in [go,*sorted(fixtures)]}
    check(all(x['parts']==361 and x['slabs']==len(scene.pieces) and not x['non_slab']
              for x in masks.values()),'missing collision partner')
    check(m.nexclude==0,'unexpected explicit MuJoCo body exclusion')
    check(m.body_jntnum[obj]==1 and m.jnt_type[m.body_jntadr[obj]]==mj.mjtJoint.mjJNT_FREE,'object is constrained')
    check(np.isclose(m.geom_friction[m.geom('table').id,0],.65),'table friction')
    check(np.allclose(m.opt.gravity,[0,0,-9.81]) and m.neq==0,'gravity or constraint drift')
    mj.mj_forward(m,d)
    gap = min(mj.mj_geomDistance(m,d,i,go,.3,None) for i in group
              if (m.geom_contype[i] & m.geom_conaffinity[go]) or (m.geom_contype[go] & m.geom_conaffinity[i]))
    q,speed,torque = np.empty((3,n,20))
    wrist,center = np.empty((2,n,3))
    rotation = np.empty((n,4))
    normal = np.zeros((n,len(groups)))
    supported,table_touch,self_depth,object_depth,hand_up = np.zeros((5,n))
    traction = {}
    trace_at = {}
    force = np.zeros(6)
    loads = defaultdict(lambda:np.zeros(n))
    vertical = defaultdict(lambda:np.zeros(n))
    fixture,self_pairs = set(),set()
    contact_mu = set()
    samples = {}
    sample_indices = {round(ti/dt) for ti in (1.5,1.75,2.,2.55,3.5,4.5)}
    for i,ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        q[i],speed[i]=d.qpos[qi],d.qvel[vi]
        mj.mj_step(m,d)
        wrist[i],center[i],rotation[i],torque[i]=d.xpos[palm],d.xpos[obj],d.xquat[obj],d.actuator_force[:20]
        for k,contact in enumerate(d.contact):
            a,b = contact.geom1,contact.geom2
            if go in (a,b):
                other = b if a == go else a
                mj.mj_contactForce(m,d,k,force)
                if other in fixtures:
                    supported[i] += force[0]
                    continue
                normal[i,group[other]] += force[0]
                object_depth[i] = max(object_depth[i],-contact.dist)
                up = (1. if b == go else -1.)*(contact.frame.reshape(3,3)[:,2] @ force[:3])
                hand_up[i] += up
                if force[0]>1e-4:
                    loads[parts[other]][i] += force[0]
                    if t[i]>=g.RAISE and t[i]<g.END and force[0]>.02:
                        ratio=float(np.linalg.norm(force[1:3])/force[0])
                        if ratio>traction.get(parts[other],0.):
                            traction[parts[other]]=ratio
                            trace_at[parts[other]]=float(t[i])
                    vertical[parts[other]][i] += up
                    contact_mu.add(float(contact.friction[0]))
                    if i in sample_indices:
                        local = (contact.pos-d.xpos[obj]) @ d.xmat[palm].reshape(3,3)*1000
                        samples.setdefault(str(i*dt),[]).append([parts[other],round(float(force[0]),5),local.round(4).tolist()])
            elif a in fixtures or b in fixtures:
                table_touch[i] = 1
                fixture.add(parts[b if a in fixtures else a])
            else:
                self_depth[i] = max(self_depth[i],-contact.dist)
                self_pairs.add(tuple(sorted((parts[a],parts[b]))))
    check(not d.warning.number.any() and np.isclose(d.time,duration,atol=dt),'MuJoCo reset or warning')
    v = dict(t=t,wrist=wrist,center=center,rotation=rotation,q=q,speed=speed,
             torque=torque,normal=normal,supported=supported,hand_up=hand_up,start_gap=gap,
             table_touch=table_touch,self_depth=self_depth,object_depth=object_depth,
             initial_self_depth=self_depth[0])
    end=round(g.END/dt)
    result = score.score(rig,tr,mode,{k:x[:end] if isinstance(x,np.ndarray) else x for k,x in v.items()})
    clearance=None
    if place or kw.get('release'):
        mj.mj_forward(m,d)
        distances=[(mj.mj_geomDistance(m,d,i,go,1.,None)*1000,parts[i]) for i in group
             if (m.geom_contype[i] & m.geom_conaffinity[go]) or (m.geom_contype[go] & m.geom_conaffinity[i])]
        near,nearest=min(distances)
        clearance=dict(final_mj_gap_mm=near,nearest_part=nearest,geoms=len(distances))
    curl = cyl.measure_trajectory_curl_gaps(rig,np.asarray(tr.pre),np.asarray(tr.grip),
                                           controls[:,:20],q,d.qpos[qi],dt)
    lift,hold = t.searchsorted([g.RAISE,g.HOLD])
    details = {}
    for part,f in loads.items():
        role = cyl.classify_cylinder_contact_role(part,mats.get(part,''))
        active = np.flatnonzero(f)
        details[part] = dict(role=role,lift_hold_peak_sum_N=round(float(f[lift:end].max()),5),
            peak_sum_N=round(float(f.max()),5),first_s=t[active[0]],last_s=t[active[-1]],
            normal_impulse_Ns=round(float(f.sum()*dt),6),mean_hold_normal_N=round(float(f[hold:end].mean()),5),
            mean_hold_up_N=round(float(vertical[part][hold:end].mean()),5))
    max_cmc = float(np.rad2deg(max(controls[:,17].max(),q[:,17].max(),d.qpos[qi[17]])))
    sat = np.abs(torque).max(axis=1)>=cyl.TORQUE_SAT_THRESHOLD_NM
    bad = [p for p,r in details.items() if r['role']=='unacceptable_contact'
           or (tr.shape!='cylinder' and r['role']!='soft_elastomer_pad')]
    rel = (center-wrist)*1000
    slip = np.linalg.norm(rel[lift:end]-rel[lift],axis=1)
    lost = np.flatnonzero(slip>=5.)
    excess = [p for p,r in details.items() if r['role']=='soft_elastomer_pad'
              and r['peak_sum_N']>(2. if 'little' in p else 5.)]
    if history is not None:
        history.update(**v,controls=controls,q_final=d.qpos[qi].copy(),palm_quat=d.xquat[palm].copy())
        if clearance:
            history.update(wrist_final=d.xpos[palm].copy(),center_final=d.xpos[obj].copy(),
                           rotation_final=d.xquat[obj].copy())
    hold_peaks = abs(torque[hold:end]).max(axis=0)
    return dict(score=result,spec=asdict(spec),manifest_sha256=scene.meta['manifest_sha256'],
        wire_stamp=scene.meta['wire_stamp'],end_clearance=clearance,placement=place,stage='dynamics_only',wire_checked=False,full_verdict=None,
        settings=kw,friction=mu,actual_contact_mu=sorted(contact_mu),dt_s=dt,
        collision_masks=masks,explicit_exclusions=m.nexclude,equalities=m.neq,free_object=True,
        gravity_m_s2=m.opt.gravity.copy(),table_mu=float(m.geom_friction[m.geom('table').id,0]),
        shape_sha256=shape_hash,controls_sha256=sha256(controls.tobytes()).hexdigest(),
        object_inertia_kg_m2=m.body_inertia[obj].tolist(),object_size_m=m.geom_size[go].tolist(),
        max_cmc_deg=round(max_cmc,4),near_cap_s=round(float(sat.sum()*dt),4),
        hold_peak_torque_Nm=round(float(hold_peaks.max()),6),hold_peak_joint=joints[int(hold_peaks.argmax())],
        first_5mm_slip_s=round(float(t[lift+lost[0]]),4) if len(lost) else None,
        max_shear_ratio=traction,max_shear_time_s=trace_at,contact_samples=samples,part_contacts=details,forbidden=bad,soft_pad_over_screen=excess,self_contacts=sorted(self_pairs),
        fixture_contacts=sorted(fixture),curl=curl,
        dynamics_candidate=bool(result['retained'] and not (bad or fixture or self_pairs or excess or sat.any())
                                and max_cmc<=60. and curl['curl_rule_2_2mm_ok']))


def run(scene,name,grams,mode):
    spec=with_mass(recipe(name),grams)
    if mode=='held_open':
        spec=held(spec)
    hist={}
    out=OUT/'screen'/f'{name}_{grams:g}_{mode}.json'
    try:
        row=measure(scene,spec,mode,hist)
    except ValueError as e:
        write(out,dict(status='input rejected',spec=asdict(spec),reason=str(e)))
        print(out.name,'reject',e,flush=True)
        return
    s=row['score']
    write(out,row)
    if row['dynamics_candidate'] and mode=='nominal':
        traces=OUT/'traces'
        traces.mkdir(exist_ok=True)
        np.savez_compressed(traces/(out.stem+'.npz'),**hist)
    print(out.name,'candidate',row['dynamics_candidate'],s['end_lift_mm'],s['max_slip_mm'],
          s['max_rotation_deg'],s['peak_torque_Nm'],s['peak_torque_joint'],s['failed'],
          'forbidden',row['forbidden'],'high',row['soft_pad_over_screen'],'CMC',row['max_cmc_deg'],flush=True)


if __name__=='__main__':
    todo=list(cases())
    scene=Scene()
    for case in todo:
        run(scene,*case)
    print('KiB',rss())
