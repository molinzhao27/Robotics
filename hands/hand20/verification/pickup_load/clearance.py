"""Additional release and placement checks. No change to native pickup scoring.

Inspect the actual free-object position at every 25 ms, including the final
forward evaluation. Stream the 55 rigid references, all 361 solids at the
end, and the table. Use only positive separating distances to cull a part.
"""
from __future__ import annotations
import argparse
from hashlib import sha256
import fcl
import numpy as np
from scipy.spatial.transform import Rotation
from scene import Scene, BANK, OUT, doc, digest, write, check, rss
from slim.simulation.replay import load_mesh
from slim.simulation.search.geometry import object_fcl
from tools.working_grip.pinch_tap import _make_bvh
from tools.working_grip.replay import _signed_fcl_gap
from verify import trial, unpack
from moving import sdf
from thumb_refs import cluster_spheres


def frames(scene,phase,key):
    info=doc(OUT/phase/(key+'.json'))
    r=info['result']
    check(r['manifest_sha256']==scene.meta['manifest_sha256'] and r['wire_stamp']==BANK,'scene')
    tr=trial(unpack(r['spec']))
    check(tr.shape in ('box','cylinder') and not tr.stand_mm,'only unsupported-table trials')
    path=OUT/('settled_data' if phase=='settle' else 'paths_data')/(key+'.npz')
    with np.load(path) as a:
        check(sha256(a['controls'].tobytes()).hexdigest()==r['controls_sha256'],'control provenance')
        n=len(a['t'])
        idx=np.unique(np.r_[np.arange(0,n,round(.025/r['dt_s'])),n-1,n])
        take=lambda k:np.vstack([a[k],a[k+'_final']])[idx]
        q=take('q')
        time=idx*r['dt_s']
        wm,om=take('wrist')*1000,take('center')*1000
        rw=Rotation.from_quat(a['palm_quat'],scalar_first=True).as_matrix()
        ro=Rotation.from_quat(take('rotation'),scalar_first=True).as_matrix()
    fk=[scene.rig.sk.frames(scene.rig.named(v)) for v in np.rad2deg(q)]
    fk={name:np.asarray([f[name] for f in fk]) for name in fk[0]}
    out=dict(phase=phase,case=key,manifest_sha256=r['manifest_sha256'],wire_stamp=BANK,
          time_s=time,trace_sha256=digest(path),minima={},counts=dict(solid=0,reference=0),
          note='Rigid attached references sampled at the listed instants. All 361 hand solids at the final instant. Any negative value is a detected intersection.')
    return (out,tr,object_fcl(tr),fk,rw,wm,ro,om)


def run(scene,keys):
    tasks=[frames(scene,*key.split('/')) for key in keys]
    # Gather exact candidate distances on small parts first. Subsequent
    # rejections must have a strict positive lower bound above that result.
    for p in sorted(scene.data['parts'],key=lambda p:p['triangles']):
        mesh=load_mesh(scene.data,p)
        check(len(mesh.faces)==p['triangles'],p['name']+' triangle count')
        if len(mesh.faces)>500000:
            print('Checking',p['name'],len(mesh.faces),'triangles',rss(),flush=True)
        ctr=mesh.bounds.mean(axis=0)
        ext=mesh.extents/2
        ref=p['process']=='reference' and p['group']!='drive'
        obj=clusters=None
        for result,tr,shape,fk,rw,wm,ro,om in tasks:
            m=result['minima']
            result['counts']['reference' if ref else 'solid']+=1
            sl=slice(None) if ref else slice(-1,None)
            tf=fk[p['body']][sl]
            rot=rw@tf[:,:3,:3]
            pos=tf[:,:3,3]@rw.T+wm[sl]
            table=(rot@ctr+pos)[:,2]-np.abs(rot[:,2])@ext
            r=ro[sl].transpose(0,2,1)
            o=r@rot
            u=(r@(pos-om[sl])[:,:,None])[:,:,0]
            lows=np.maximum(0.,np.abs(o@ctr+u)-np.abs(o)@ext)
            if tr.shape=='cylinder':
                lows=np.column_stack([np.linalg.norm(lows[:,:2],axis=1),lows[:,2]])
            lb=np.linalg.norm(np.maximum(0.,lows-np.asarray(tr.size_mm)),axis=1)
            for kind,vals in ([('reference_table',table),('reference_object',lb),
                               ('final_reference_object',lb)] if ref else [('final_solid_object',lb),('final_solid_table',table)]):
                cand=[len(vals)-1] if kind.startswith('final') else np.argsort(vals)
                for i in cand:
                    best=m.get(kind,{}).get('gap_mm',np.inf)
                    if vals[i]>max(0.,best)+1e-7:
                        break
                    if ref and len(mesh.faces)>25000 and np.isfinite(best):
                        if clusters is None:
                            clusters=cluster_spheres(mesh.triangles)
                        centers,radii=clusters
                        lower=(centers@rot[i,2]+pos[i,2]-radii if kind.endswith('table')
                               else sdf(centers@o[i].T+u[i],tr.shape,tr.size_mm)-radii)
                        if lower.min()>max(0.,best)+1.e-7:
                            continue
                    if kind.endswith('table'):
                        gap=float((mesh.vertices@rot[i,2]).min()+pos[i,2])
                    else:
                        if obj is None:
                            obj=_make_bvh(mesh)
                        obj.setTransform(fcl.Transform(o[i],u[i]))
                        gap=_signed_fcl_gap(obj,fcl.CollisionObject(shape,fcl.Transform()))
                    check(np.isfinite(gap),'nonfinite FCL gap')
                    if gap<best:
                        m[kind]=dict(part=p['name'],gap_mm=gap,time_s=result['time_s'][sl][i])
    for result,*_ in tasks:
        check(result['counts']==dict(solid=361,reference=55) and len(result['minima'])==5,'incomplete audit')
        result['all_positive']=all(v['gap_mm']>0. for v in result['minima'].values())
        write(OUT/'clearance'/result['phase']/(result['case']+'.json'),result)
        print(result['phase'],result['case'],{k:round(v['gap_mm'],4) for k,v in result['minima'].items()},'RSS KiB',rss(),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('cases',nargs='+',help='place/key, drop/key or settle/key')
    a=p.parse_args()
    run(Scene(),a.cases)
