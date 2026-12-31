"""Additional sampled moving-jacket clearance against the actual free object and supports.

For every wire segment in the guard use the signed distance at its midpoint, minus
half the chord and the circumscribed jacket radius. Signed distance to a convex
solid is 1-Lipschitz. The bound covers every point of the guard's polygonal tube
at this instant, including both end rings. Time intervals are not certified.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
from slim import profile as P
import numpy as np
from scipy.spatial.transform import Rotation
from slim.wiring import routes, shapes
from slim.architecture import motion_guard as G
from scene import frozen, GID
from scene import OUT, BANK, doc, write, check, digest
from verify import unpack, ball, g, trial


def sdf(x, shape, size):
    if shape=='sphere':
        return np.linalg.norm(x,axis=1)-size[0]
    if shape=='box':
        v=abs(x)-np.asarray(size)
    elif shape=='cylinder':
        v=np.column_stack((np.linalg.norm(x[:,:2],axis=1),abs(x[:,2])))-np.asarray(size)
    else:
        raise ValueError(shape)
    return np.linalg.norm(np.maximum(v,0.),axis=1)+np.minimum(v.max(axis=1),0.)


def verify(key,prior=False,phase='screen'):
    home=OUT/'preliminary' if prior else OUT
    data=doc(home/phase/(key+'.json'))
    if phase!='screen':
        data=data['result']
    if not prior:
        check(data['wire_stamp']==BANK,'wire provenance')
    check(data['dynamics_candidate'] or phase=='drop','not an eligible recorded motion')
    s=unpack(data['spec'])
    tr=trial(s)
    R=np.asarray(s.oblique.r_world_from_palm) if tr.shape=='box' else ball.tilted_rotation(tr,s.tilt_x_deg)
    check(tr.geometry_id==GID,'kinematics')
    file=home/{'screen':'traces','place':'paths_data','drop':'paths_data','settle':'settled_data'}[phase]/(key+'.npz')
    with np.load(file) as f:
        check(sha256(f['controls'].tobytes()).hexdigest()==data['controls_sha256'],'commands')
        q=np.rad2deg(f['q'])
        if 'palm_quat' in f:
            measured=Rotation.from_quat(f['palm_quat'],scalar_first=True).as_matrix()
            check(abs(measured-R).max()<1e-5,'stage orientation')
            R=measured
        time=f['t']
        wrist=f['wrist']*1000
        obj=f['center']*1000
        rot=Rotation.from_quat(f['rotation'],scalar_first=True).as_matrix()
    check(abs(routes.OD-.63)<1e-10,'wire diameter')
    jacket=routes.OD/(2*np.cos(np.pi/12))
    ids=np.unique(np.r_[np.arange(0,len(time),round(.025/time[1])),len(time)-1])
    flex={'loom_'+j.name for j in P.joints() if j.parent!='palm'}
    check(len(flex)==15 and hasattr(G,'_moving_curve'),'physical wire curve')
    record=dict(case=key,phase=phase,prior_motion=prior,bank=BANK,trace_sha256=digest(file),times_s=time[ids],od_mm=routes.OD,
        tube_outer_radius_mm=jacket,model='15 G1 moving spans and 10 static feeds, four lanes each. Subtract half chord, enclosing radius and original mesh allowance.',
        note='Separate object and fixture check at these instants. Includes flexing crossings. No proof between samples.',
        minimum={},wires=100)
    record.update(motion_input_sha256=digest(home/phase/(key+'.json')),moving_skin_mm=G.LOOM_MESH,
                  static_skin_mm=G.FEED_MESH,guard_sha256=digest(G.__file__),strip={},warnings={})
    cache={}
    for i in ids:
        pose=dict(zip(P.JOINTS,q[i],strict=True))
        for pair,v in P.finger_gaps(pose).items():
            name='-'.join(pair)
            if name not in record['strip'] or v<record['strip'][name]['mm']:
                record['strip'][name]=dict(mm=v,t_s=time[i])
        for v in P.motion_warnings(pose)+G.plate_warnings(pose):
            record['warnings'].setdefault(v,time[i])
        paths=shapes.world(pose)
        names=list(paths)
        check(len(names)==25,'loom count')
        points=[]
        skins=[]
        for name,x in paths.items():
            check(len(x)==4,name)
            if name in flex:
                points.extend(G._moving_curve(lane) for lane in x)
                skins.extend([G.LOOM_MESH]*4)
            else:
                if name not in cache:
                    cache[name]=[G._smooth(lane) for lane in x]
                points.extend(cache[name])
                skins.extend([G.FEED_MESH]*4)
        count=np.cumsum([len(a)-1 for a in points])
        st=np.concatenate([a[:-1] for a in points])
        en=np.concatenate([a[1:] for a in points])
        # Subdivide long straight end runs to tighten the midpoint bound.
        n=np.maximum(1,np.ceil(np.linalg.norm(st-en,axis=1)/.6).astype(int))
        j=np.repeat(np.arange(len(n)),n)
        first=(np.cumsum(n)-n)[j]
        step=(en-st)[j]/n[j,None]
        st=st[j]+(np.arange(len(j))-first)[:,None]*step
        en=st+step
        ilane=np.searchsorted(count,j,side='right')
        rad=.5*np.linalg.norm(step,axis=1)+jacket+np.asarray(skins)[ilane]
        world=.5*(st+en)@R.T+wrist[i]
        distances={'object':sdf((world-obj[i])@rot[i],tr.shape,tr.size_mm)-rad,'table':world[:,2]-rad}
        if tr.stand_mm:
            h=tr.stand_mm/2
            distances['stand']=sdf(world-[0.,0.,h],'cylinder',[16.,h])-rad
        for name,vector in distances.items():
            j=int(vector.argmin())
            if name in record['minimum'] and vector[j]>=record['minimum'][name]['lower_mm']:
                continue
            l=int(ilane[j])
            record['minimum'][name]=dict(lower_mm=vector[j],t_s=time[i],loom=names[l//4],lane=l%4)
    record['positive_at_samples']=all(x['lower_mm']>0 for x in record['minimum'].values())
    record['meets_loom_margin_at_samples']=all(x['lower_mm']>=G.NEED['loom'] for x in record['minimum'].values())
    write(OUT/('mapped_prior' if prior else 'moving')/phase/f'{key}.json',record)
    print(key,record['minimum'],record['strip']['ring-little'],len(record['warnings']),'warnings',flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('cases',nargs='+')
    p.add_argument('--prior', action='store_true', help='Project the current wires on an archived path only')
    p.add_argument('--phase',choices=('screen','place','drop','settle'),default='screen')
    args=p.parse_args()
    frozen()
    for key in args.cases:
        verify(key,args.prior,args.phase)
