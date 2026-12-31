"""Pinned inputs and geometry primitives for the R120 +8 degree, five-span investigation."""
from pathlib import Path
import hashlib
import json
import itertools
import numpy as np
import fcl
from slim import profile as P
from slim.wiring import shapes, routes as R, rod, simulate
from slim.architecture import motion_guard as G

HAND=Path(P.__file__).resolve().parents[1]
STAMP='0ba8aacb2a20a409'
MANIFEST='270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d'
PIN={
 'slim/architecture/profile.json':'065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5',
 'slim/architecture/motion_guard.py':'0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9',
 'slim/wiring/routes.py':'cc4f42150e9b3781f9f9a56898d430cd09ea8ae516b93cc598b04eaae03606db',
 'slim/wiring/summary.json':'5d5bf0a7983a2b768193e43ca7cdfaa7afe4363f952027fcf12952a37cc46618',
 'slim/wiring/shapes.npz':'786f0674f5a422d8605882424c5459882338129426352686a28be55ea823e2e5',
 'slim/reach/results/contacts.json':'74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f',
 'slim/reach/results/waypoints.json':'336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8'}
OP='thumb_opposition'
NAMES=('index_spread','middle_spread','ring_spread','little_spread',OP)
PAIRS=list(itertools.combinations(range(4),2))
SAG=.000025
OD=.63
RAD=OD/2


def digest(p):
    with Path(p).open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def require(check,label):
    if not check:
        raise ValueError(label)


def load(p):
    return json.loads(Path(p).read_text())


def save(p,data):
    path=Path(p)
    path.parent.mkdir(exist_ok=True,parents=True)
    path.write_text(json.dumps(data,allow_nan=False,default=lambda x:x.tolist(),indent=2)+'\n')


def identity():
    for f,h in PIN.items():
        require(digest(HAND/f)==h,'different input '+f)
    require(simulate.stamp()==STAMP and R.OD==OD and R.TERM==.50 and abs(R.OUTER_X+10.85)<1.e-12 and not R.INCLUDE_OUTER_X,'fixed layout')
    require(G.profile_sha()=='f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e','wrong skeleton')
    require(R.DEFAULT_TOL==1.e-6 and (G.MESH,G.LOOM_MESH)==(.025,.015),'model settings')
    return dict(stamp=STAMP,skeleton_sha256=G.profile_sha(),input_sha256=PIN,
                solver_sha256=simulate.solver_meta()['algorithm_hashes'],
                electronics_sha256=digest(HAND/'slim/electronics.py'))


def scene(root):
    p=root/'manifest.json'
    require(digest(p)==MANIFEST,'416 digest')
    d=load(p)
    require(len(d['parts'])==416 and not d['diagnostic'] and not d['errors'] and d['skeleton_sha256']==G.profile_sha(),'416 inventory')
    rows={r['name']:r for r in d['parts']}
    require(len(rows)==416,'duplicate part')
    return rows


def poses():
    # Read each canonical file once, de-duplicate coincident full configurations.
    p=load(HAND/'slim/reach/results/waypoints.json')
    c=load(HAND/'slim/reach/results/contacts.json')
    require(p['geometry_key']==c['geometry'] and p['joints']==list(P.JOINTS) and len(p['paths'])==44,'commands')
    table={}
    def add(label,nums):
        q=P.pose(dict(zip(P.JOINTS,nums,strict=True)),check_limits=True)
        table.setdefault(tuple(q[n] for n in P.JOINTS),label)
    for tag in P.POSES:
        add(tag,[P.pose(tag)[n] for n in P.JOINTS])
    for group in ('poses','pregrasp','near'):
        for k,d in c[group].items():
            v=[x for name in P.DIGITS for x in d[name]]
            if group=='poses':
                require(max(abs(x-P.pose(k)[n]) for x,n in zip(v,P.JOINTS,strict=True))<1.e-10,'contact name')
            add(group+'/'+k,v)
    for k,v in p['endpoints'].items():
        add('endpoint/'+k,v)
    for row in p['paths']:
        for i,wp in enumerate(row['waypoints']):
            add(row['id']+'/'+str(i)+'/'+wp['name'],wp['q_deg'])
    return [(k,dict(zip(P.JOINTS,q,strict=True))) for q,k in table.items()]


def other(n):
    return R.following(n)[1].name


def grid(n,poses,step=.5):
    lo,hi=P._BY_NAME[n].limits
    return np.unique(np.r_[np.arange(lo,hi,step),hi,0.,shapes._data()[n+'.angles'],[p[n] for _,p in poses]])


def curves(x,sag=SAG):
    return [G._moving_curve(w,sag=sag) for w in shapes._tails(x)]


def local(lines,T):
    return [(p-T[:3,3])@T[:3,:3] for p in lines]


def move(lines,T):
    return [p@T[:3,:3].T+T[:3,3] for p in lines]


def bvh(v,f):
    m=fcl.BVHModel()
    m.beginModel(len(v),len(f))
    m.addSubModel(np.asarray(v,float),np.asarray(f,np.int32))
    m.endModel()
    return fcl.CollisionObject(m)


def tube_axis(lines):
    a=np.concatenate(lines)
    last=np.cumsum([len(v) for v in lines])-1
    j=np.delete(np.arange(len(a)),last)
    return bvh(a,np.column_stack((j,j+1,j+1)))


def triangulated(v):
    return bvh(v.reshape(-1,3),np.arange(v.size//3).reshape(-1,3))


def dist(a,b,point=False):
    out=fcl.DistanceResult()
    gap=fcl.distance(a,b,fcl.DistanceRequest(enable_nearest_points=point),out)
    return (gap,np.asarray(out.nearest_points)) if point else gap


def pair(lines,diameter=OD):
    models=[tube_axis([p]) for p in lines]
    return min((dist(models[i],models[j])-diameter,[i+1,j+1]) for i,j in PAIRS)


def foil(p,diameter=OD):
    # Exact circular disc profile. A sampled negative is a witness of intersection.
    r=np.linalg.norm(p[:,1:],axis=1)
    x=np.maximum(-R.REAR-R.TERM-p[:,0],p[:,0]+R.REAR)
    return np.hypot(np.maximum(x,0.),np.maximum(r-7.8,0.))-diameter/2


def take(m,key,value,**info):
    if key not in m or m[key]['mm']>value:
        m[key]=dict(mm=float(value),**info)


def plane(lines,diameter=OD):
    lane=min(range(len(lines)),key=lambda i:lines[i][:,0].min())
    v=lines[lane]
    p=v[v[:,0].argmin()]
    return p[0]-diameter/2-R.OUTER_X,lane+1,p


def seat(root,row):
    T=np.linalg.inv(P.drive_frame(row['meta']['joint']))@np.asarray(row['world_from_stl'])
    v=G._stl(root/row['stl'],row['stl_sha256'])
    return triangulated(v@T[:3,:3].T+T[:3,3])

