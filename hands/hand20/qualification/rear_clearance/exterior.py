"""Local separation on the portions which spend the rear allowance. Never a move approval."""
from functools import lru_cache
import numpy as np
from pathlib import Path
import fcl
from core import (
    G, HAND, MANIFEST, NAMES, OD, P, R, RAD, SAG, curves, digest, dist, grid, identity,
    load, move, other, poses, require, save, scene, shapes, take, triangulated, tube_axis
)
import argparse


def excursion(n,q,x):
    T=R._relative(n,q)
    parts=[]
    for p in curves(x):
        mask=np.minimum(p[:,0],(p-T[:3,3])@T[:3,0]) <= R.OUTER_X+RAD+SAG
        # Keep complete boundary chords, an overestimate of the excursion subset.
        active=mask[1:]|mask[:-1]
        for a,b in np.flatnonzero(np.diff(np.r_[False,active,False])).reshape(-1,2):
            parts.append(p[a:b+1])
    return parts


def bounds(lines):
    v=np.concatenate(lines)
    return np.array([v.min(0),v.max(0)])


def separation(a,b):
    return np.linalg.norm(np.maximum(np.maximum(a[0]-b[1],b[0]-a[1]),0.),axis=-1)


class Local:
    def __init__(self,root):
        self.root=root
        self.parts=scene(root)
        self.pin=load(HAND/'tools/working_hand/motion_inventory.json')
        self.skins=self.pin['mesh_allowance_mm']
        base=G.inventory(load(root/'manifest.json'))
        full={k:[*base[k],r['process'],r['material'],r['sku']] for k,r in self.parts.items()}
        require(self.pin['parts']==full and self.pin['manifest_sha256']==MANIFEST,'working inventory')
        self.wires={k:r for k,r in self.parts.items() if r['meta'].get('role')=='loom'}
        self.bodies={k:r for k,r in self.parts.items() if k not in self.wires}
        require(len(self.bodies)==391 and len(self.wires)==25,'body types')
        require(set(shapes.world())==self.wires.keys(),'wire set')
        self.names=list(self.bodies)
        self.links=list(dict.fromkeys(r['link'] for r in self.bodies.values()))
        self.link_id=np.array([self.links.index(r['link']) for r in self.bodies.values()])
        box=np.array([r['bounds_mm'] for r in self.bodies.values()])
        self.ctr=box.mean(1)
        self.half=(box[:,1]-box[:,0])/2+.00001
        self.pad=np.array([G.LOOM_MESH+max(G.MESH,self.skins.get(k,0))+SAG for k in self.names])
        self.seen=set()

    def boxes(self,q):
        D=P.delta(q)
        T=np.array([D[k] for k in self.links])[self.link_id]
        c=(T[:,:3,:3]@self.ctr[:,:,None])[:,:,0]+T[:,:3,3]
        h=(np.abs(T[:,:3,:3])@self.half[:,:,None])[:,:,0]
        return D,np.stack((c-h,c+h))

    @lru_cache(maxsize=32)
    def mesh(self,key):
        r=self.bodies[key]
        T=np.array(r['world_from_stl'])
        v=G._stl(self.root/r['stl'],r['stl_sha256'])@T[:3,:3].T+T[:3,3]
        require(np.max(abs(bounds(v)-r['bounds_mm']))<1.e-5,'bounds '+key)
        self.seen.add(key)
        return triangulated(v)

    def rigid(self,world,n,p):
        D,box=self.boxes(p)
        lb=separation(bounds(world),box)-RAD-self.pad
        a=tube_axis(world)
        best=np.inf
        for i in np.argsort(lb):
            key=self.names[i]
            if lb[i]>=best:
                break
            if key in ('tap_'+n,'tap_'+other(n)):
                # Only the two integral terminals, reported separately against the whole wire.
                continue
            T=D[self.bodies[key]['link']]
            b=self.mesh(key)
            b.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
            gap=dist(a,b)-RAD
            if gap-self.pad[i]<best:
                best=gap-self.pad[i]
                who=key
                raw=gap
        return best,who,raw

    def wires_near(self,world,n,p):
        neighbors=shapes.world(p)
        a=tube_axis(world)
        best=np.inf
        for key,row in self.wires.items():
            if key=='loom_'+other(n):
                continue
            moving=row['meta']['crosses'] is not None
            allowance=G.LOOM_MESH+SAG+(G.LOOM_MESH+SAG if moving else G.FEED_MESH)
            pts=neighbors[key]
            # Exact guard cubic on fixed feeds. All other moving wires use the same G1 law.
            lines=[G._moving_curve(v,sag=SAG) if moving else G._smooth(v) for v in pts]
            if separation(bounds(world),bounds(lines))-OD-allowance >= best:
                continue
            gap=dist(a,tube_axis(lines))-OD
            if gap-allowance<best:
                best,who,raw=gap-allowance,key,gap
        return best,who,raw

    def measure(self,n,p,x,tag,result):
        parts=excursion(n,p[n],x)
        if not parts:
            return False
        world=move(parts,P.drive_frame(n,p))
        for name,fn in [('rigid',self.rigid),('other_loom',self.wires_near)]:
            mm,key,raw=fn(world,n,p)
            take(result,name,mm,raw_mm=raw,at=p[n],part=key,case=tag)
        return True


def run(root):
    s=identity()
    loc=Local(root)
    cmds=poses()
    result={}
    for n in NAMES:
        worst={}
        checks=0
        for q in grid(n,cmds):
            p=P.pose({n:q})
            checks+=loc.measure(n,p,shapes.crossing(n,q),'isolated',worst)
        commanded={}
        named_checks=0
        for tag,p in cmds:
            named_checks+=loc.measure(n,p,shapes.crossing(n,p[n]),tag,commanded)
        print(n,checks,worst,named_checks,commanded,flush=True)
        result[n]=dict(isolated_worst=worst,isolated_with_excursion=checks,
                       snapshots_worst=commanded,snapshots_with_excursion=named_checks)
    return dict(source=s,manifest_sha256=MANIFEST,
                inventory_sha256=digest(HAND/'tools/working_hand/motion_inventory.json'),
                scope='Only complete chords that may breach either rear plane. All 389 other bodies and 24 adjacent or distant loom groups considered. Both own taps separate.',
                rigid_STLs_narrow_phase=sorted(loc.seen),sag_mm=SAG,snapshots=len(cmds),
                allowances_mm=dict(moving=G.LOOM_MESH,fixed=G.FEED_MESH,rigid_at_least=G.MESH,custom=loc.skins),
                by_span=result)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('working',type=Path)
    p.add_argument('result',type=Path)
    a=p.parse_args()
    save(a.result,run(a.working))

