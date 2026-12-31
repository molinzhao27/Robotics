"""Independent readback of the dry-fit evidence. Checks do not certify motion or printing."""
import numpy as np
import trimesh
from slim.architecture import motion_guard as G
from slim.wiring import routes, shapes

from audit8d import stock_context, CAP, PAIR, P, PINS, SKELETON, STAMP, check, read, sha


def wire_readback(j):
    """Use the guard's sampling stride and the production local-to-world placements."""
    curves = shapes.world()
    results = {}
    for name, paths in sorted(curves.items()):
        row = j.parts[name]
        cross = row['meta'].get('crosses')
        to = name.removeprefix('loom_')
        moving = to in P.JOINTS and P._BY_NAME[to].parent != 'palm'
        check(bool(cross) == moving and (not moving or cross == P._BY_NAME[to].parent)
              and abs(row['meta']['wire_od_mm']-routes.OD)<1e-9,'wire assignment')
        fn = G._moving_curve if moving else G._smooth
        skin = G.LOOM_MESH if moving else G.FEED_MESH
        n = row['triangles']
        stl = j.path('plate/'+row['stl'])
        check(stl.stat().st_size == 84+50*n,'loom STL length')
        tri = np.memmap(stl, dtype=[('v','<f4',(4,3)),('attr','<u2')], offset=84, mode='r')
        ids = np.arange(0,3*n,max(1,3*n//400))
        verts = np.asarray(tri['v'][ids//3,1+ids%3],float)
        del tri
        T = np.asarray(row['world_from_stl'])
        verts = verts@T[:3,:3].T + T[:3,3]
        lines = [fn(x) for x in paths]
        start = np.concatenate([s[:-1] for s in lines])
        vec = np.concatenate([np.diff(s,axis=0) for s in lines])
        squared = (vec**2).sum(1)
        check(np.all(squared>0), 'wire centreline')
        distances = []
        for pts in np.array_split(verts, 16):
            off = pts[:,None,:] - start
            t = np.clip((off*vec).sum(2)/squared,0.,1.)
            distances.extend(np.linalg.norm(off - t[:,:,None]*vec,axis=2).min(1))
        overshoot = max(distances)-routes.OD/2
        check(overshoot<=skin,(name,overshoot,skin))
        results[name] = dict(crosses=cross, samples=len(verts), maximum_excess_mm=overshoot,
                             skin_mm=skin, remaining_mm=skin-overshoot)
    check(len(results)==25 and sum(bool(r['crosses']) for r in results.values())==15,'wire count')
    return results


def transport(j):
    """Observe sensitivity to coordinate rounding without editing or repairing a mesh."""
    result = {}
    for key, row in read(j.proof/'meshes.json')['items'].items():
        m=trimesh.load_mesh(j.geo/row['file'])
        raw, f = np.asarray(m.vertices), np.asarray(m.faces)
        rec=[]
        for decimal in (6,5,4,3):
            x=np.rint(raw*10**decimal).astype(np.int64)
            # Use integer arithmetic so exact degeneracies are not hidden by conversion.
            a,b,c=x[f].transpose(1,0,2)
            normal=np.cross(b-a,c-a)
            flat=int((normal==0).all(1).sum())
            reversed_faces=int(((normal*m.face_normals).sum(1)<0).sum())
            duplicates=len(x)-len(np.unique(x,axis=0))
            rec.append(dict(grid_mm=10.**(-decimal), merged_vertices=duplicates,
                            zero_area_faces=flat, reversed_faces=reversed_faces))
        check(not any(r[k] for r in rec for k in ('merged_vertices','zero_area_faces','reversed_faces')),
              ('mesh rounding control',key,rec))
        result[key]=rec
    return result


def repeat_export(j):
    """Re-export both articles in memory, using only their registered bed transforms."""
    import hashlib
    from meshes import tess, FINE, stable_cap
    results={}
    for name,meta in read(j.proof/'meshes.json')['items'].items():
        source = j.candidate() if name==CAP else j.native(name)
        local = tess(source,FINE[name])
        bed = stable_cap(local) if name==CAP else local
        bed.apply_transform(np.asarray(meta['source_to_bed']))
        bed.apply_translation([0.,0.,-bed.bounds[0,2]])
        digest=hashlib.sha256(bed.export(file_type='stl')).hexdigest()
        check(digest==meta['sha256'], 'STL replay '+name)
        results[meta['file']]=digest
    return results


def crosscheck(j):
    """Validate saved evidence and add a conservative sensitivity test, without changing G1."""
    register=read(j.proof/'motion/register.json')
    method=register['method']
    context=stock_context(j.manifest)
    check(method.get("stock")==context and method["guard_sha256"]==PINS["guard"]
          and method['bank']==shapes.stamp()==STAMP and method['skeleton']==SKELETON
          and method['rigid_mm']==G.MESH and method['moving_loom_mm']==G.LOOM_MESH
          and method['static_feed_mm']==G.FEED_MESH and method['targets_mm']==G.NEED,
          'guard registration has changed')
    summary=read(j.proof/'motion/summary.json')
    hinge=read(j.proof/'motion/hinge.json')
    cases=register['joint_degrees']
    check(len(cases)==12 and cases['round_ok']!=cases['pinch_index'] and
          sum(v['stations'] for v in register['waypoint_registration'].values())==204 and
          all(r['study_sha256']==register['study_sha256'] for r in [summary,hinge]),
          'motion register')
    for pose,q in cases.items():
        r=read(j.proof/'motion'/(pose+'.json'))
        check(r['pose']==pose and r['study_sha256']==register['study_sha256'] and
              r['world_from_thumb_ip']==P.frames(q)['thumb_ip'].tolist() and
              r['pairs_per_article']==dict(hinge=16,loom=25,rigid=389,fixed=11) and
              len(r['nearest'])==16 and not r['failures'] and
              r['pose_warnings']==list(P.motion_warnings(q))+list(G.plate_warnings(q)),
              'snapshot '+pose)
        if pose=='neutral':
            check(all(r['dorsal_12mm_lift_bounds'][k]['bound_mm']>.01 for k in PAIR),
                  'neutral lift')
    # This separate stress test charges 0.10 mm to *each* rigid side. The stored screen
    # already charges G.MESH per rigid side and the original wire skin on each cable.
    # This stress allowance is independent of the native stock motion result.
    allowance=.10
    check(allowance>max(read(G.INVENTORY)['mesh_allowance_mm'].values()) and allowance>G.MESH,'comparison')
    stress = {}
    for k,r in summary['minima'].items():
        if r['kind']=='fixed':
            continue
        sides=1 if r['kind'].startswith('loom') else 2
        stress[k]=r['reserve_mm']-sides*(allowance-G.MESH)
    for k,r in hinge['results'].items():
        stress[k+'/trial/continuous_parent']=r['reserve_after_target_and_skins_mm']-2*(allowance-G.MESH)
    check(len(stress)==14 and min(stress.values())>0, 'conservative motion screen')
    info=dict(guard_approved=False, stock=context, trial_signed=False,
              trial_skeleton=SKELETON, extra_test_per_rigid_side_mm=allowance,
              reserves_for_extra_test_mm=stress, exported_neutral_wire_samples=wire_readback(j),
              rounding_sensitivity=transport(j), repeated_bed_sha256=repeat_export(j),
              limits='Cross-check only. No changes to guard, mesh files, motion, inventory or approvals.')
    j.save('preflight', info)
    print('Loom registration and conservative screen passed, minimum reserve', min(stress.values()))
