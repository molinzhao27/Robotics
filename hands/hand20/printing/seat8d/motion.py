"""Focused observation of the two 8d articles. No motion commands or guard writes."""
import hashlib
from collections import Counter
import json

import fcl
import numpy as np
import trimesh
from slim.architecture import motion_guard as G
from slim.wiring import routes, shapes

from audit8d import stock_context, CAP, NAIL, PAIR, P, PINS, SKELETON, STAMP, check, read, sha
from meshes import collision_mesh, load_bed


def register(j):
    schedule, targets, viewer = (read(j.input(k)) for k in ('program','contacts','round_ok'))
    check(PINS['guard']==sha(j.input('source/slim/architecture/motion_guard.py')) and
          G.profile_sha()==SKELETON and shapes.stamp()==STAMP, 'unregistered method')
    check(schedule['joints']==list(P.JOINTS) and schedule['geometry_key']==targets['geometry'] and
          schedule['units']==targets['units']=='degrees' and
          viewer['profile_sha256']==PINS['source/slim/architecture/profile.json'] and
          viewer['primary_skeleton_sha256']==SKELETON, 'pose registration')
    poses = {'neutral': P.pose()}
    for name in P.CONFIG['poses']:
        if name != 'pinch':
            poses[name] = P.pose(name,check_limits=True)
    poses['round_ok'] = P.pose(viewer['joint_degrees'], check_limits=True)
    check(P.pose('pinch')==poses['pinch_index']!=poses['round_ok'] and
          poses['open']==viewer['open_degrees'], 'viewer pose must stay independent')
    def flat(t):
        return [v for digit in P.DIGITS for v in t[digit]]
    refs = read(j.input('owner/production.json'))
    check(poses.keys()==refs['poses'].keys() and len(poses)==12, 'pose set')
    for finger in P.FINGERS:
        name = 'pinch_'+finger
        check(flat(targets['poses'][name])==schedule['endpoints']['contact_'+finger] ==
              [poses[name][k] for k in P.JOINTS],name)
    check(flat(targets['hero'])==schedule['endpoints']['hero'], 'hero')
    paths = {}
    for row in schedule['paths']:
        start,end = row['id'].split('>')
        w = row['waypoints']
        check(w[0]['q_deg']==schedule['endpoints'][start] and w[-1]['q_deg']==schedule['endpoints'][end],
              row['id']+' endpoints')
        if start=='open' and end.startswith('contact_') and row['fan']=='slim':
            for point,group in zip(w[1:-1],('pregrasp','near'),strict=True):
                check(point['q_deg']==flat(targets[group][end.replace('contact_', 'pinch_')]),group)
        worst=0.
        for wp in w:
            q = P.pose(dict(zip(P.JOINTS,wp['q_deg'],strict=True)),check_limits=True)
            R = P.frames(q)['thumb_ip'][:3,:3]
            worst = max(worst,np.max(np.abs(R.T@R-np.eye(3))),abs(np.linalg.det(R)-1))
        check(worst<1e-10,'nonrigid frame')
        paths[row['id']]=dict(stations=len(w),max_rotation_error=worst)
    check(len(paths)==len(schedule['paths'])==44, 'path count')
    for name,row in j.parts.items():
        j.stl(name)
        check(row['world_from_stl']==j.manifest['world_from_body'][row['link']] and
              row['body_from_stl']==np.eye(4).tolist(), name+' nonlocal mesh')
    check(len(shapes.world())==25 and
          set(shapes.world())=={n for n,r in j.parts.items() if r['meta'].get('role')=='loom'},'loom set')
    stock = stock_context(j.manifest)
    method = dict(guard_sha256=PINS['guard'], bank=STAMP, plate_manifest=PINS['plate/manifest.json'],
                  skeleton=SKELETON, stock=stock, rigid_mm=G.MESH, moving_loom_mm=G.LOOM_MESH,
                  static_feed_mm=G.FEED_MESH, targets_mm=G.NEED, clearance_scope='two articles only',
                  helper_sha256=sha(j.proof/'meshes.json'))
    key = hashlib.sha256(json.dumps(method,sort_keys=True).encode()).hexdigest()
    print('Registered',len(poses),'poses',len(paths),'paths',sum(r['stations'] for r in paths.values()),
          'waypoint instances',stock["status"])
    j.save('motion/register',dict(method=method, study_sha256=key, inputs={k:PINS[k] for k in
                                  ('program','contacts','round_ok')}, joint_degrees=poses,
                                  waypoint_registration=paths, authorization=False))


def to_local(points, T):
    return points@T[:3,:3].T+T[:3,3]


def sep(a,b):
    return float(np.linalg.norm(np.maximum(0., np.maximum(b[0]-a[1], a[0]-b[1]))))


def proximity(a,b):
    r = fcl.DistanceResult()
    return max(0.,float(fcl.distance(a,b,fcl.DistanceRequest(),r)))


def link_chain(link):
    result=set()
    while link!='palm':
        result.add(link)
        link=P._BY_NAME[link].parent
    return result


def arrays(verts,faces):
    m=fcl.BVHModel()
    m.beginModel(len(faces), len(verts))
    m.addSubModel(verts,faces)
    m.endModel()
    return fcl.CollisionObject(m,fcl.Transform())


def obstacles(j, q):
    F = P.frames(q)
    T = np.linalg.inv(F['thumb_ip'])
    wires = shapes.world(q)
    base = link_chain('thumb_ip')
    for name,row in j.parts.items():
        if name in PAIR:
            continue
        link = row['link']
        wire = name in wires
        if wire:
            moving = row['meta'].get('crosses')
            check(abs(row['meta']['wire_od_mm']-routes.OD)<1e-9,'wire diameter')
            curve = G._moving_curve if moving else G._smooth
            v, f = G._tube([curve(x) for x in wires[name]],routes.OD/2)
            v = to_local(v, T)
            skin = G.LOOM_MESH if moving else G.FEED_MESH
            # A flexing crossing is carried by the parent of its bending joint.
            carrier = P._BY_NAME[moving].parent if moving else 'palm'
            common = link_chain(carrier)&base
            free = (link_chain(carrier)|base|({moving} if moving else set()))-common
        else:
            raw = G._stl(j.path('plate/'+row['stl']),row['stl_sha256'])
            v = to_local(raw.reshape(-1,3), T@F[link])
            f = np.arange(len(v),dtype=np.int32).reshape(-1,3)
            free = link_chain(link)^base
            skin = G.MESH
        kind = ('fixed' if not free else ('loom_hinge' if wire else 'hinge')
                if len(free)==1 else ('loom' if wire else 'rigid'))
        bounds = np.stack((v.min(0),v.max(0)))
        yield name, kind, skin, v, f, bounds


def lift(a, b, A, B, travel):
    """Continuous lower bound for dorsal rigid translation of a tested mesh."""
    union=A.copy()
    union[1,2]+=travel
    d=sep(union,B)
    if d>.6:
        return d
    def at(z):
        a.setTransform(fcl.Transform(np.eye(3),np.asarray([0.,0.,z])))
        return proximity(a,b)
    try:
        work=[(0.,travel,at(0.),at(travel))]
        lower=[]
        while work:
            x,y,u,v=work.pop()
            lo=min(u,v,(u+v-(y-x))/2)
            if lo>.01:
                lower.append(lo)
            else:
                check(min(u,v)>.01 and len(lower)<500,'insufficient neutral mesh lift')
                m=(x+y)/2
                d=at(m)
                work.extend([(x,m,u,d),(m,y,d,v)])
        return min(lower)
    finally:
        a.setTransform(fcl.Transform())


def pose_check(j, register):
    pose=j.pose
    q=register['joint_degrees'][pose]
    bodies={}
    for key in PAIR:
        for version,m in [('stock',trimesh.load_mesh(j.stl(key))), ('trial',load_bed(j,key))]:
            bodies[(key,version)] = (collision_mesh(m),m.bounds)
    best, moving, counts, failures, checks, lifts = {}, {}, Counter(), [], 0, {}
    for name,kind,skin,v,f,bounds in obstacles(j,q):
        counts[kind]+=1
        other = None
        for (k,version),(obj,A) in bodies.items():
            cat = k+'/'+version+'/'+kind
            limit = 0. if kind=='fixed' else G.NEED[kind]+G.MESH+skin
            old = best.get(cat,{}).get('reserve_mm',float('inf'))
            broad = sep(A,bounds)
            if broad-limit < old or broad<=limit:
                if other is None:
                    other = arrays(v,f)
                d = proximity(obj,other)
                checks += 1
                data = dict(part=k, version=version, neighbour=name, kind=kind, gap_mm=d,
                            target_plus_skin_mm=limit, reserve_mm=d-limit)
                if d<=limit:
                    failures.append(data)
                if d-limit < old:
                    best[cat]=data
                if kind!='fixed' and d-limit < moving.get(k+'/'+version,{}).get('reserve_mm',float('inf')):
                    moving[k+'/'+version]=data
            if pose=='neutral' and version=='trial':
                if other is None:
                    union=A.copy()
                    union[1,2]+=12.
                    if sep(union,bounds) <= .6:
                        other=arrays(v,f)
                lb=lift(obj,other,A,bounds,12.)
                if lb<lifts.get(k,{}).get('bound_mm',float('inf')):
                    lifts[k] = dict(neighbour=name,bound_mm=lb)
    check(sum(counts.values())==441 and counts['fixed']==11, 'assembly pair count')
    prior=read(j.input('owner/production.json'))['poses'][pose]
    for name in PAIR:
        row=prior['near'].get(name)
        if row:
            check(abs(row['gap_mm']-moving[name+'/stock']['gap_mm'])<.0001,
                  ('source registration',pose,name,row,moving[name+'/stock']))
    print(pose, 'screen',dict(counts),'narrow',checks,'failures',failures,
          'trial nearest',moving[CAP+'/trial'])
    j.save('motion/'+pose,dict(study_sha256=register['study_sha256'],pose=pose,
                              world_from_thumb_ip=P.frames(q)['thumb_ip'], moving=moving, nearest=best,
                              pairs_per_article=counts, exact_mesh_queries=checks, failures=failures,
                              pose_warnings=list(P.motion_warnings(q))+list(G.plate_warnings(q)),
                              dorsal_12mm_lift_bounds=lifts))
    check(not failures, 'mesh shortfall')


def run(j):
    j.input('source/slim/architecture/motion_guard.py')
    if j.pose=='register':
        return register(j)
    refs=read(j.proof/'motion/register.json')
    check(refs["method"].get("stock")==stock_context(j.manifest), "different registration context")
    check(refs['method']['helper_sha256']==sha(j.proof/'meshes.json'),'renew the mesh register')
    if j.pose=='hinge':
        return hinge(j,refs)
    if j.pose=='summary':
        return summarize(j,refs)
    pose_check(j,refs)


def hinge(j,refs):
    """A separate full-range bound for the corrected mesh against the rigid parent link."""
    fixed={}
    for n,row in j.parts.items():
        if row['link']=='thumb_mcp' and row['meta'].get('role')!='loom':
            tri=G._stl(j.path('plate/'+row['stl']),row['stl_sha256'])
            fixed[n]=arrays(tri.reshape(-1,3),np.arange(tri.size//3,dtype=np.int32).reshape(-1,3))
    check(len(fixed)==16, 'rigid parent inventory')
    lo,hi=P._BY_NAME['thumb_ip'].limits
    grid=np.linspace(lo,hi,int(np.ceil(hi-lo))+1)
    transforms=[]
    for angle in grid:
        F=P.frames({'thumb_ip':float(angle)})
        transforms.append(np.linalg.inv(F['thumb_mcp'])@F['thumb_ip'])
    results={}
    for name in PAIR:
        m=load_bed(j,name)
        article=collision_mesh(m)
        radius=float(np.max(np.linalg.norm(m.vertices,axis=1)))
        travel=2*radius*np.sin(np.radians((grid[1]-grid[0])/4))
        samples=[]
        for theta,M in zip(grid,transforms):
            article.setTransform(fcl.Transform(M[:3,:3],M[:3,3]))
            d,n=min((proximity(article,body),k) for k,body in fixed.items())
            samples.append(dict(angle_deg=theta,nearest=n,mm=d))
        witness=min(samples,key=lambda s:s['mm'])
        lower=witness['mm']-travel
        residual=lower-2*G.MESH-G.NEED['hinge']
        results[name]=dict(radius_bound_mm=radius,between_grid_travel_mm=travel,
                           sample_minimum=witness,continuous_mesh_lower_mm=lower,
                           reserve_after_target_and_skins_mm=residual,grid=samples)
        print('Full IP hinge',name,witness,'conservative reserve',residual)
        check(residual>0, 'hinge bound inconclusive')
    j.save('motion/hinge',dict(study_sha256=refs['study_sha256'],limit_deg=[lo,hi],
                               rigid_parent=sorted(fixed),results=results))


def summarize(j,refs):
    pose_rows,minimum, warnings = {},{}, {}
    counts=Counter()
    for pose in refs['joint_degrees']:
        result=read(j.proof/'motion'/(pose+'.json'))
        check(not result['failures'] and result['study_sha256']==refs['study_sha256'],pose)
        rows=result['moving']
        pose_rows[pose]=rows
        if result['pose_warnings']:
            warnings[pose]=result['pose_warnings']
        counts.update(result['pairs_per_article'])
        for key,row in result['nearest'].items():
            if row['reserve_mm']<minimum.get(key,{}).get('reserve_mm',float('inf')):
                minimum[key]=dict(pose=pose,**row)
    hinge_info=read(j.proof/'motion/hinge.json')
    check(hinge_info['study_sha256']==refs['study_sha256'],'hinge register')
    seat=read(j.proof/'seat.json')
    check(seat['outside_original']['solids']==0, 'continuous envelope inclusion')
    check(len(pose_rows)==12 and sum(counts.values())==12*441, 'incomplete screen')
    j.save('motion/summary',dict(study_sha256=refs['study_sha256'], external_pairs_per_pose=882,
                                 pose_count=len(pose_rows), warnings=warnings, shortfalls=[],
                                 measured_nearest_per_pose=pose_rows, minima=minimum,
                                 all_pose_envelope_inclusion=True, guard_release=False,
                                 limits='Frame containment is continuous. Mesh snapshots do not qualify motion, wiring or adhesion.'))
    print('12 registered poses, two articles against each of the other 441 parts. Warnings:', warnings)
