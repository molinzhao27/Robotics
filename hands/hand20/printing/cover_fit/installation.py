"""Check the separate panel and captured grip against the neutral production hand during installation."""
import argparse
from pathlib import Path

import fcl
import numpy as np
from slim.architecture import motion_guard as G

from contacts import solid,measure
from evidence import PLATE,published,read,require,write,sha


def bvh(triangles):
    model = fcl.BVHModel()
    model.beginModel(len(triangles),triangles.size//3)
    model.addSubModel(triangles.reshape(-1,3),np.arange(triangles.size//3).reshape(-1,3))
    model.endModel()
    return fcl.CollisionObject(model,fcl.Transform())


def bound(path,gaps,gap):
    """A pure translation of length L changes mesh separation by at most L."""
    pending = list(zip(path[:-1],path[1:],gaps[:-1],gaps[1:]))
    lower,extra = np.inf,0
    while pending:
        a,b,d,e = pending.pop()
        # At distance x from a, both d-x and e-(L-x) are lower bounds.
        estimate = (d+e-np.linalg.norm(a-b))/2
        if estimate>0 or min(d,e)<=0 or extra>=256:
            lower = min(lower,estimate)
            continue
        mid = (a+b)/2
        m = gap(mid)
        extra += 1
        pending.extend([(a,mid,d,m),(mid,b,m,e)])
    return float(lower),extra


def run(plate,output,proof,cache):
    parts,_ = published(plate)
    info = read(proof/'panel8b.json')
    require(info['plate_manifest_sha256']==PLATE and info['subset'] and
            info['relieved_overlap_mm3']==0 and not info['published_assembly_changed'],'panel origin')
    name, = [n for n in info['artifacts_sha256'] if n.endswith('.stl')]
    bed = G._stl(output/name,info['artifacts_sha256'][name])
    T = np.linalg.inv(info['bed_from_palm'])
    panel = bed@T[:3,:3].T+T[:3,3]
    raw = G._stl(cache/'plate_palm_8b_relief.stl',info['local_mesh']['stl_sha256'])
    require(raw.shape==panel.shape and
            np.linalg.norm(raw-panel,axis=2).max()<=info['bed_rounding_mm']+1e-10,'bed transform')

    def triangles(n):
        row = parts[n]
        T = np.array(row['world_from_stl'])
        return G._stl(plate/row['stl'],row['stl_sha256'])@T[:3,:3].T+T[:3,3]

    # The two cuff screws go back only after the slide. Inserts stay in place throughout.
    unit = {'panel':panel,'grip':triangles('plate_palm_grip')}
    excluded = {'plate_palm','plate_palm_grip','palm_cuff_1_screw','palm_cuff_2_screw'}
    slide = info['slide_mm']
    path = np.array([(0,slide,-z) for z in np.linspace(8,0,17)]+
                    [(0,y,0) for y in np.linspace(slide,0,9)[1:]],float)
    require(excluded<=parts.keys() and len(parts)-len(excluded)==439,'neutral inventory')
    lo,hi = [op(np.concatenate([x.reshape(-1,3) for x in unit.values()]),axis=0)+op(path,axis=0)
             for op in (np.min,np.max)]
    objects = {k:bvh(t) for k,t in unit.items()}
    solids = {k:solid(t) for k,t in unit.items()}
    raw_panel = solid(raw)
    seats = {'palm_frame','palm_cuff_1_insert','palm_cuff_2_insert'}
    controls = []
    near = {}
    driver_boxes = {s:[] for s in info['cuffs']}
    for n,row in parts.items():
        if n in excluded:
            continue
        a,b = np.array(row['bounds_mm'])
        # The frame, grip and new panel already have solid driver checks.
        if n!='palm_frame':
            for screw,tool in info['cuffs'].items():
                xy = np.asarray(tool['axis_xy_mm'])
                bottom,top = tool['driver_z_mm']
                if b[2]>=bottom and a[2]<=top and np.linalg.norm(
                        xy-np.clip(xy,a[:2],b[:2]))<=tool['driver_radius_mm']:
                    driver_boxes[screw].append(n)
        if np.any(a>hi+1) or np.any(b<lo-1):
            continue
        tri = triangles(n)
        obstacle = bvh(tri)
        is_seat = n in seats
        fixed = solid(tri) if is_seat else None
        for key,body in objects.items():
            def gap(t):
                body.setTransform(fcl.Transform(np.eye(3),t))
                d = fcl.distance(body,obstacle,fcl.DistanceRequest(),fcl.DistanceResult())
                require(np.isfinite(d),n+' distance')
                return max(0.,float(d))
            gaps = np.array([gap(step) for step in path])
            idx = int(gaps.argmin())
            result = dict(min_sample_mm=float(gaps[idx]),offset_mm=path[idx].tolist())
            if is_seat:
                volumes = [measure(solids[key].translate(tuple(t)),fixed)['mm3'] for t in path]
                result.update(max_common_mm3=max(volumes),seated_common_mm3=volumes[-1])
                # Coincident tab faces can straddle their original plane after float32 bed placement.
                if key=='panel':
                    local = [measure(raw_panel.translate(tuple(t)),fixed)['mm3'] for t in path]
                    result.update(local_max_common_mm3=max(local),local_seated_common_mm3=local[-1])
                if n=='palm_frame' and key=='panel':
                    for bad in [(0.,0.,-1.5),(0.,0.,-.5)]:
                        controls.append(measure(solids[key].translate(bad),fixed)['mm3'])
            else:
                lower,extra = bound(path,gaps,gap)
                result.update(translation_lower_mm=lower,extra_samples=extra)
            near[n+' / '+key] = result
        del obstacle,tri
    report = dict(plate_manifest_sha256=PLATE,orientation_sha256=sha(output/name),
                  neutral_obstacles=len(parts)-len(excluded),
                  cuff_screws_removed=sorted(n for n in excluded if n.endswith('screw')),
                  path_offsets_mm=path.tolist(),other_boxes_minimum_mm=1,near=near,
                  wrong_way_control_mm3=controls,other_driver_box_candidates=driver_boxes)
    write(proof/'installation.json',report)
    require(len(controls)==2 and min(controls)>1.,'negative control')
    print('Nearby obstacles',len(near)//2,'wrong-way volumes',controls,flush=True)
    for name,row in near.items():
        if row['min_sample_mm']<1:
            print(name,row,flush=True)
    require(all(r['translation_lower_mm']>0 for r in near.values() if 'translation_lower_mm' in r),
            'unresolved translation or non-seat contact')
    require(not any(driver_boxes.values()),'check remaining driver candidates')


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for k in ('plate','output','proof','cache'):
        ap.add_argument('--'+k,type=Path,required=True)
    run(**vars(ap.parse_args()))
