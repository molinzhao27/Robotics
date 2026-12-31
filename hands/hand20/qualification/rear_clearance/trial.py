"""Reject-only, local trials. No changes to route constants or to the solved bank."""
import math
import argparse
import numpy as np
import itertools
from pathlib import Path
from core import (
    NAMES, OD, OP, P, R, curves, dist, foil, identity, local, other, pair, plane, require,
    rod, save, scene, seat, shapes, tube_axis
)


def lengths(n):
    return np.array([R.wire_length(n,R.route(n),o) for o in R.OFFSETS])


def required_radius(n):
    return 5.3 if n==OP else 6.9


def opening(yaw=0.,side=0.,lift=0.,d=OD):
    # Rigid parallel row through both edges of the fixed 1.90 mm bar.
    # side is at bar centre, pivoting the free mark as well as the landing.
    a=math.radians(yaw)
    side_gap=1.49-abs(side)-.95*abs(math.tan(a))-(1.125+d/2)/math.cos(a)
    head=.68-d-lift
    return side_gap,head,lift


def row(n,arrival,yaw,side,lift,diameter):
    r=R.route(n)
    pins=R.strip(r.y,r.z,r.enter) if arrival else R.start_strip(r)
    p0=np.mean([p for p,t in pins],axis=0)
    base=r.enter if arrival else r.exit
    normal=R.heading(base+90.)
    angle=np.deg2rad(yaw)
    slope=np.tan(angle)
    sign=-1 if arrival else 1
    p0[0]=-R.REAR-R.TERM-diameter/2-lift
    p0+=normal*(side+sign*slope)
    return [(p0+normal*(o/np.cos(angle)),R.heading(base+yaw)) for o in R.OFFSETS]


def problem(n,q,case,nodes=44):
    yaw=case.get('yaw',[0.,0.])
    side=case.get('side',[0.,0.])
    lift=case.get('lift',[0.,0.])
    d=case.get('od',OD)
    require(d<=OD and d>=.60,'outside OD input screen')
    for i in range(2):
        require(min(opening(yaw[i],side[i],lift[i],d))>=-1.e-12,'bar overlap')
    a=row(n,False,yaw[0],side[0],lift[0],d)
    b=row(n,True,yaw[1],side[1],lift[1],d)
    T=R._relative(n,q)
    b=[(T[:3,:3]@v+T[:3,3],T[:3,:3]@t) for v,t in b]
    h=(lengths(n)+case.get('trim',0.))/(nodes-1)
    return a,b,h,d


def prepared(n,q,case,nodes=44,seed=None):
    a,b,h,d=problem(n,q,case,nodes)
    x=shapes.crossing(n,q) if seed is None else seed.copy()
    if nodes!=x.shape[1]:
        y=np.linspace(0,1,nodes)
        z=np.linspace(0,1,x.shape[1])
        x=np.array([[np.interp(y,z,c) for c in p.T] for p in x]).transpose(0,2,1)
    return rod.pin(x,a,b,h),h,d


def solve(n,q,case,nodes=44,extra=(),seed=None,iterations=500):
    x,h,d=prepared(n,q,case,nodes,seed)
    walls=[*R.obstacles(n,q),*extra]
    y,info=rod.relax(x,h,d,walls,iterations,R.DEFAULT_TOL)
    return y,info['residual']


def circle_metrics(x):
    # Same tangent/biarc construction as electronics._moving_arcs, but preserve
    # each radius and the physical arc length rather than summing the input chords.
    v=np.diff(x,axis=1)
    ll=np.linalg.norm(v,axis=2)
    tt=v/ll[:,:,None]
    mid=(x[:,1:]+x[:,:-1])/2
    a,b=mid[:,:-1],mid[:,1:]
    ta,tb=tt[:,:-1],tt[:,1:]
    dot=lambda x,y:(x*y).sum(-1)
    v=b-a
    split=(abs(np.diff(ll,axis=1))>1.e-4*np.maximum(ll[:,:-1],ll[:,1:]))|(np.linalg.norm(v,axis=2)>2.6)
    k=2*(1-dot(ta,tb))
    h=dot(v,ta+tb)
    vv=dot(v,v)
    t=vv/(h+np.sqrt(np.maximum(h*h+k*vv,0.)))
    ca,cb=a+t[...,None]*ta,b-t[...,None]*tb
    m=(ca+cb)/2
    tm=(cb-ca)/np.linalg.norm(cb-ca,axis=2)[:,:,None]
    def eval_arc(p,d,q):
        chord=q-p
        along=dot(chord,d)
        normal=chord-d*along[...,None]
        off=np.linalg.norm(normal,axis=2)
        r=dot(chord,chord)/(2*np.maximum(off,1.e-16))
        arc=off>=1.e-5
        length=np.where(arc,r*2*np.arctan2(off,along),np.linalg.norm(chord,axis=2))
        return np.where(arc,r,np.inf),length
    r1,l1=eval_arc(a,ta,np.where(split[...,None],m,b))
    r2,l2=eval_arc(m,tm,b)
    radius=np.minimum(r1,np.where(split,r2,np.inf)).min(1)
    length=(ll[:,0]+ll[:,-1])/2+(l1+np.where(split,l2,0.)).sum(1)
    return radius,length


def assess(n,q,x,res,case,extra=(),loc=None):
    d=case.get('od',OD)
    T=R._relative(n,q)
    lines=curves(x)
    views=[lines,local(lines,T)]
    radii,arc_lengths=circle_metrics(x)
    ideal=lengths(n)+case.get('trim',0.)
    planes=[plane(v,d) for v in views]
    motor=rod.Can(np.eye(4),-R.REAR,9.45,8.)
    sep,lanes=pair(lines,d)
    mesh={}
    if loc:
        for k,v in zip([n,other(n)],views):
            distance,pt=dist(tube_axis(v),loc[k],True)
            mesh[k]=distance-d/2
    foil_gaps=[min(foil(p,d).min() for p in v) for v in views]
    result=dict(q=q,case=case,residual=res,converged=bool(res<=R.MAX_RESIDUAL),
                plane_mm=[p[0] for p in planes],plane_lane=[p[1] for p in planes],
                seated_foil_mm=foil_gaps,own_mesh_mm=mesh,
                pair_mm=sep,pair_lanes=lanes,
                motor_mm=min(motor.gap(np.concatenate(v))[0].min()-d/2 for v in views),
                minimum_R_mm=radii.min(),minimum_rod_R_mm=1/np.linalg.norm(rod.curvature(x),axis=2).max(),
                max_abs_g1_vs_assigned_mm=max(abs(arc_lengths-ideal)),
                max_strain=max(abs(np.linalg.norm(np.diff(x,axis=1),axis=2).sum(1)/ideal-1)))
    if extra:
        result['rail_gap_mm']=[o.gap(np.concatenate(lines))[0].min()-d/2 for o in extra]
    return result


def control_grid():
    for start,end in itertools.product((-2.,0.,2.),repeat=2):
        yield dict(yaw=[start,end])
    for s,e in itertools.product((-.035,.035),repeat=2):
        yield dict(side=[s,e])
    for lift in ([.04,0.],[0.,.04],[.04,.04]):
        yield dict(lift=lift)



def stations(n):
    # Both ends, plus the interior governing stations found by the dense nominal screen.
    return sorted(set([*P._BY_NAME[n].limits,*([65.,67.5] if n==OP else [6.5] if n=='little_spread' else [])]))


def taps(root,n):
    rows=scene(root)
    return {k:seat(root,rows['tap_'+k]) for k in [n,other(n)]}


def cuts():
    return [[s*.10 for s in pattern] for pattern in
            [(1,1,1,1),(-1,-1,-1,-1),(1,-1,1,-1),(-1,1,-1,1)]]


def separated(v):
    # Reject-only screen. Calling any result a pass also needs full coverage,
    # material data, fixture tolerances, new motion proof and physical testing.
    return min(*v['plane_mm'],v['pair_mm'],*v['own_mesh_mm'].values(),*v['seated_foil_mm'])


def evaluate(n,case,loc,qs):
    trial=[]
    for angle in qs:
        x,res=solve(n,angle,case)
        trial.append(assess(n,angle,x,res,case,loc=loc))
    return dict(case=case,worst_plane_mm=min(min(t['plane_mm']) for t in trial),
                worst_local_mm=min(separated(t) for t in trial),
                converged=all(r['converged'] for r in trial),
                min_radius_mm=min(t['minimum_R_mm'] for t in trial),
                stations=trial)


def investigate(root,n):
    source=identity()
    loc=taps(root,n)
    qs=stations(n)
    first=[evaluate(n,c,loc,qs) for c in control_grid()]
    # Only compare candidates where every solve converged to the original residual threshold.
    eligible=[i for i,v in enumerate(first) if v['converged'] and v['min_radius_mm']>=required_radius(n)]
    best=max(eligible,key=lambda i:first[i]['worst_local_mm'])
    print(n,'eligible',len(eligible),'selected',best,first[best]['case'],first[best]['worst_local_mm'],flush=True)
    sensitivity=[]
    for d in (OD,.60):
        for trim in cuts():
            c=dict(first[best]['case'],od=d,trim=trim)
            sensitivity.append(evaluate(n,c,loc,qs))
    print('stress:',[(round(v['worst_local_mm'],4),v['converged']) for v in sensitivity],flush=True)
    return dict(source=source,n=n,stations=qs,required_R_mm=required_radius(n),
                method='Equal priority to both planes, both taps and four-lane separation. Trial at most 500 iterations, original tolerance and maximum residual. Stop at counterexamples. No command or physical cut specification.',
                initial=first,eligible=eligible,best_index=best,stress=sensitivity)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('working',type=Path)
    p.add_argument('joint',choices=NAMES)
    p.add_argument('result',type=Path)
    a=p.parse_args()
    save(a.result,investigate(a.working,a.joint))

