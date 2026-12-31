"""Check the actual T18, T19 and crossing meshes against the object and tabletop.

The moving-jacket check is separate. This direct rigid check gives no credit
to the excluded wire-to-terminal pair or to an unbuilt variant.
"""
import argparse
import os
from pathlib import Path
import fcl
import numpy as np
from scipy.spatial.transform import Rotation
from slim.simulation.search.geometry import object_fcl
from tools.working_hand import core
from slim.architecture import motion_guard as G
from moving import sdf
from tools.working_grip import replay as w
from scene import BARE, BANK, OUT, GID, frozen, doc, write, digest, check, rss, inputs
from verify import trial, unpack, ball

PARENT=BARE
STEP='3cd65e14718ad695230af568ea33a27ba798a1bec36ed782e13af9b7aef331bd'
TARGETS={'tap_thumb_cmc':'4de774dc6f26a45b6555af3d8b19ed519718800910804d39df7fb4ec658330b0',
         'tap_thumb_mcp':'6c910c438271a76ab2c5150cfb4a2641a0bf13aaf4dd5db2ef0ed0a5a71afa96',
         'loom_thumb_mcp':'de2560d8a3149f87b3926178c0a6cb1a2d4d1eff12ccbbe3d4acd4c26b3a29c4'}


def cluster_spheres(tris):
    b0=tris.min(1)
    b1=tris.max(1)
    mid=.5*(b0+b1)
    index=np.floor((mid-mid.min(0))/1.0).astype(np.int64)
    ids,owner=np.unique(index@[1,4096,4096*4096],return_inverse=True)
    lo=np.full((len(ids),3),np.inf)
    hi=-lo.copy()
    np.minimum.at(lo,owner,b0)
    np.maximum.at(hi,owner,b1)
    c=.5*(lo+hi)
    radii=np.linalg.norm(.5*(hi-lo),axis=1)
    return c,radii


def verify(a):
    rig,_=frozen()
    root=Path(os.environ['R120_BARE'])
    m=core._parent(root,'mechanism',PARENT,'neutral')
    check(digest(root/'assembly.step')==STEP,'bare STEP')
    rows={p['name']:p for p in m['parts'] if p['name'] in TARGETS}
    check({k:p['stl_sha256'] for k,p in rows.items()}==TARGETS,'T18/T19 meshes')
    check(rows['tap_thumb_cmc']['meta']['tap']=='T18' and rows['tap_thumb_mcp']['meta']['tap']=='T19','tap identity')
    check(rows['loom_thumb_mcp']['meta']['crosses']=='thumb_cmc','flexing link')
    info=dict(bare_sha256=PARENT,bare_step_sha256=STEP,wire_stamp=BANK,prior_motion=a.prior,
              targets=TARGETS,attached_as_rigid=True,results={},
              note='All three references tested against object and table. Physical flexing wire is evaluated separately.')
    if a.prior:
        base=OUT/'preliminary'
    else:
        base=OUT
        roots,pins=inputs()
        check(pins['bare']==PARENT,'bare pin')
        current=doc(roots['working']/'manifest.json')
        check({p['name']:p['stl_sha256'] for p in current['parts'] if p['name'] in TARGETS}==TARGETS,'working STL')
        info['working_sha256']=pins['working']
    if a.all_refs:
        rows={p['name']:p for p in m['parts'] if p['process']=='reference' and p['group']!='drive'}
        check(len(rows)==55,'reference coverage')
        info['reference_sha256']={k:p['stl_sha256'] for k,p in rows.items()}
        if not a.prior:
            check({p['name']:p['stl_sha256'] for p in current['parts'] if p['name'] in rows}
                  ==info['reference_sha256'],'reference differs between exports')
        info['note']='All 55 rigid reference meshes against object and table. No clearance credit between sampled frames.'
    jobs={}
    for key in a.cases:
        src=base/'traces'/(key+'.npz')
        row=doc(base/'screen'/(key+'.json'))
        spec=unpack(row['spec'])
        tr=trial(spec)
        check(tr.geometry_id==GID and row['dynamics_candidate'],'trace')
        if not a.prior:
            check(row['manifest_sha256']==pins['working'] and row['wire_stamp']==BANK,'stale trace')
        with np.load(src) as z:
            ids=np.unique(np.r_[np.arange(0,len(z['t']),round(.025/z['t'][1])),len(z['t'])-1])
            R=np.asarray(spec.oblique.r_world_from_palm) if tr.shape=='box' else ball.tilted_rotation(tr,spec.tilt_x_deg)
            if 'palm_quat' in z:
                R=Rotation.from_quat(z['palm_quat'],scalar_first=True).as_matrix()
            ts=z['t'][ids]
            stages=z['wrist'][ids]*1000
            rel=(z['center'][ids]*1000-stages)@R
            rot=R.T@Rotation.from_quat(z['rotation'][ids],scalar_first=True).as_matrix()
            fg=[rig.sk.frames(rig.named(x)) for x in np.rad2deg(z['q'][ids])]
        shape=object_fcl(tr)
        objs=[fcl.CollisionObject(shape,fcl.Transform(r,x)) for r,x in zip(rot,rel)]
        jobs[key]=(fg,R,stages,objs,ts,tr,rot,rel)
        info['results'][key]=dict(trace_sha256=digest(src),sample_count=len(ids),parts={})
    dest=OUT/('mapped_prior' if a.prior else 'moving')/'thumb_refs.json'
    if a.all_refs:
        dest=dest.with_name('reference_bounds.json')
    for name in rows:
        part=rows[name]
        print('Verifying',name,rss(),flush=True)
        data=dict(m,path=root/'manifest.json',parts=[part])
        if name.startswith('loom_') or part['triangles']>25000:
            # Exact STL coverage. Cover spatially grouped triangle clusters with
            # enclosing spheres. Distances are rigorous lower bounds, not
            # point estimates. No pruning or omission of wire triangles.
            tris=G._stl(root/part['stl'],part['stl_sha256'])
            check(len(tris)==part['triangles'] and np.array_equal(part['body_from_stl'],np.eye(4)),name)
            c,radii=cluster_spheres(tris)
            for key,(frames,R,stages,objs,ts,tr,rot,rel) in jobs.items():
                table,objects=[],[]
                for fg,pos,o,v in zip(frames,stages,rot,rel):
                    tf=fg[part['body']]
                    pts=c@tf[:3,:3].T+tf[:3,3]
                    objects.append(float((sdf((pts-v)@o,tr.shape,tr.size_mm)-radii).min()))
                    table.append(float((pts@R[2]+pos[2]-radii).min()))
                info['results'][key]['parts'][name]=dict(object_mm=min(objects),t_object_s=ts[np.argmin(objects)],
                     table_mm=min(table),t_table_s=ts[np.argmin(table)],method='lower bound from spheres enclosing every STL triangle',
                     triangles=len(tris),clusters=len(c),maximum_enclosing_radius_mm=float(radii.max()))
                print(key,name,'lower bounds mm',min(objects),min(table),flush=True)
            write(dest,info)
            continue
        names,links,bvhs,_=w.build_reference_loom_fcl(data)
        check(names==[name],'reference BVH')
        obj=bvhs[name]
        verts=np.asarray(w.trimesh.load_mesh(root/part['stl'],force='mesh').vertices)
        for key,(frames,R,stages,objs,ts,tr,rot,rel) in jobs.items():
            table,objects=[],[]
            for fg,pos,other in zip(frames,stages,objs):
                tf=fg[links[name]]
                obj.setTransform(fcl.Transform(tf[:3,:3],tf[:3,3]))
                objects.append(w._signed_fcl_gap(obj,other))
                table.append(float((verts@(R@tf[:3,:3])[2]).min()+(R@tf[:3,3]+pos)[2]))
            gaps=dict(method='FCL on the complete STL, table from all vertices',object_mm=min(objects),t_object_s=ts[np.argmin(objects)],
                      table_mm=min(table),t_table_s=ts[np.argmin(table)])
            info['results'][key]['parts'][name]=gaps
            print(key,name,round(gaps['object_mm'],4),round(gaps['table_mm'],4),rss(),flush=True)
        write(dest,info)
    for result in info['results'].values():
        check(len(result['parts'])==len(rows),'incomplete scan')
        result['minimum']={k:min((v[k],name) for name,v in result['parts'].items()) for k in ('table_mm','object_mm')}
    info['positive_all']=all(min(x['table_mm'],x['object_mm'])>0 for r in info['results'].values() for x in r['parts'].values())
    write(dest,info)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--prior',action='store_true',help='Archived motion, with the actual production bare meshes only')
    parser.add_argument('--all-refs',action='store_true',help='Also enclose or query the other 52 reference meshes')
    parser.add_argument('cases',nargs='+')
    verify(parser.parse_args())
