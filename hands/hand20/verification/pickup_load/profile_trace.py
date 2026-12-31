"""Profile preflight at each saved state, independent of 3D native guard results."""
from hashlib import sha256
import argparse
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G
from scene import OUT, BANK, check, frozen, doc, write, digest


def command_residual(commands,spec,phase):
    """Max error between measured setpoints and their intended joint-space segments."""
    tr=spec.get('oblique',spec)['trial']
    pre,grip=[np.ravel(tr[k]) for k in ('pre','grip')]
    nodes=[pre,grip] if phase=='screen' else [grip,pre]
    if phase=='screen' and tr['shape']=='box':
        f=np.repeat(np.clip([spec['f_finger_touch'],spec['f_thumb_touch']],.1,.9),[16,4])
        nodes.insert(1,pre+f*(grip-pre))
    residual=[]
    for a,b in zip(nodes,nodes[1:]):
        v=b-a
        s=np.clip((commands-a)@v/(v@v),0.,1.)
        residual.append(np.abs(commands-a-s[:,None]*v).max(axis=1))
    return float(np.min(residual,axis=0).max())


def run(phase,key):
    model=doc(OUT/'model.json')
    origin=OUT/phase/(key+'.json')
    r=doc(origin)
    start=0.
    if phase!='screen':
        start=r['metrics']['start_s']
        r=r['result']
    check(r['wire_stamp']==BANK and r['manifest_sha256']==model['manifest_sha256'],'source')
    path=OUT/('traces' if phase=='screen' else 'paths_data')/(key+'.npz')
    with np.load(path) as a:
        check(sha256(a['controls'].tobytes()).hexdigest()==r['controls_sha256'],'controls')
        i=np.searchsorted(a['t'],start)
        q=np.rad2deg(np.vstack((a['q'][i:],a['q_final'])))
        ctrl=np.rad2deg(a['controls'][i:,:20])
        time=np.arange(i,i+len(q))*r['dt_s']
    check(abs(time[0]-start)<1e-8 and r['dt_s']==.001,'wrong continuation')
    residual=command_residual(ctrl,r['spec'],phase)
    check(residual<1.e-9,'intended joint path differs from actual commands')
    limits=np.array([j.limits for j in P.joints()])
    tol=np.minimum(q-limits[:,0],limits[:,1]-q)
    m,j=np.unravel_index(tol.argmin(),tol.shape)
    flags={}
    strip={}
    count=0
    for t,v in zip(time,q):
        pose=dict(zip(P.JOINTS,v.tolist(),strict=True))
        warnings=P.motion_warnings(pose)+G.plate_warnings(pose)
        if warnings:
            count+=1
            for warning in warnings:
                flags.setdefault(warning,t)
        for pair,gap in P.finger_gaps(pose).items():
            name='-'.join(pair)
            if name not in strip or gap<strip[name]['mm']:
                strip[name]=dict(mm=gap,time_s=t)
    out=dict(phase=phase,case=key,wire_stamp=BANK,manifest_sha256=model['manifest_sha256'],
        trace_sha256=digest(path),input_sha256=digest(origin),command_residual_deg=residual,
        start_s=time[0],end_s=time[-1],dt_s=r['dt_s'],states=len(q),warning_states=count,
        warnings_first_s=flags,minimum_limit_reserve_deg=tol[m,j],closest_joint=P.JOINTS[j],
        closest_time_s=time[m],max_cmc_deg=q[:,P.JOINTS.index('thumb_cmc')].max(),strip=strip,
        note='Recorded achieved states including the final joint position. Only the new portion of each continuation is checked. The physical geometry guard is a separate requirement.')
    write(OUT/'profile_trace'/phase/(key+'.json'),out)
    print(phase,key,len(q),count,'min strip mm',round(min(x['mm'] for x in strip.values()),5),
          'reserve deg',round(tol[m,j],6),'command residual deg',residual,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('cases',nargs='+',help='phase/case')
    args=parser.parse_args()
    frozen()
    for name in args.cases:
        phase,key=name.split('/')
        check(phase in ('screen','place','drop'),'phase')
        run(phase,key)
