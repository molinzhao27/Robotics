"""Finite, idealised foil-backed restraint challenge. No fasteners or guide recommendation."""
import argparse
import numpy as np
from pathlib import Path
from core import NAMES, OP, P, R, identity, rod, save
from trial import assess, cuts, solve, stations, taps


class Shoe:
    # Physical sheet is a radius-.025 offset of a bounded circular mid-surface.
    # Capped to its finite angle and axial width, including round edges and corners.
    def __init__(self,n,q,arrival=False):
        base=R.route(n)
        self.T=R._relative(n,q) if arrival else np.eye(4)
        self.forward=R.heading(base.enter+180 if arrival else base.exit)
        self.cross=np.cross([1.,0.,0.],self.forward)
        self.u=15.5 if arrival else (6.2 if n==OP else 6.7)
        self.v=0. if n==OP else -.50
        self.b=5.
        self.a=3.
        self.r=80.
        self.half=.025
        self.crest=-10.735
        self.radius=self.r-self.half
        self.max_angle=np.arcsin(self.a/self.radius)
        self.origin=(self.crest-self.r)*np.array([1.,0.,0.])+self.u*self.forward+self.v*self.cross

    def backing(self):
        # Optimistic placement stroke, putting the wires on the correct side.
        # This temporary continuation is removed before measuring any candidate.
        f=np.eye(4)
        f[:3,:3]=np.stack((self.cross,np.array([1.,0.,0.]),self.forward),axis=1)
        f[:3,3]=self.origin
        return rod.Can(self.T@f,-self.b,self.b,self.r)

    def gap(self,x):
        p=(x-self.T[:3,3])@self.T[:3,:3]-self.origin
        a=np.clip(np.arctan2(p@self.forward,p[:,0]),-self.max_angle,self.max_angle)
        v=np.clip(p@self.cross,-self.b,self.b)
        nearest=np.outer(self.radius*np.sin(a),self.forward)+np.outer(v,self.cross)
        nearest[:,0]=self.radius*np.cos(a)
        delta=p-nearest
        radius=np.linalg.norm(delta,axis=1)
        direction=delta/np.maximum(radius[:,None],1.e-14)
        return radius-self.half,direction@self.T[:3,:3].T

    def reserve(self):
        return self.origin[0]+self.radius*np.cos(self.max_angle)-self.half-R.OUTER_X



def shoes(n,q):
    return [Shoe(n,q)]+([Shoe(n,q,True)] if n==OP else [])


def caught(n,q,c,loc=None):
    guide=shoes(n,q)
    press=[g.backing() for g in guide]
    x,pre=solve(n,q,c,extra=press)
    y,res=solve(n,q,c,extra=guide,seed=x)
    full=assess(n,q,y,res,c,extra=guide,loc=loc)
    full['placement_residual']=pre
    full['placement_converged']=bool(pre<=R.MAX_RESIDUAL)
    full['min_hardware_plane_gap_mm']=min(o.reserve() for o in guide)
    return y,full


def release(n,q,c,x):
    y,res=solve(n,q,c,seed=x)
    a=assess(n,q,y,res,c)
    a['max_change_from_held_mm']=np.linalg.norm(x-y,axis=2).max()
    return a


def run(root,n):
    loc=taps(root,n)
    results=[]
    for q in stations(n):
        x,hold=caught(n,q,{},loc)
        row=dict(held=hold,released=release(n,q,{},x))
        print(n,q,hold['converged'],np.round(hold['plane_mm'],5),np.round(hold['rail_gap_mm'],5),
              np.round(hold['seated_foil_mm'],5),round(hold['pair_mm'],6),round(hold['minimum_R_mm'],4),flush=True)
        results.append(row)
    # Even an optimistically captured row must tolerate simultaneous errors at a governing station.
    worst=P._BY_NAME[n].limits[0 if n=='index_spread' else 1]
    stress=[]
    for d in (.63,.60):
        for trim in cuts():
            _,entry=caught(n,worst,dict(trim=trim,od=d),loc)
            stress.append(entry)
    return dict(source=identity(),joint=n,
                note='Frictionless unilateral contact only. Sheet, backing and reaction are hypothetical. Final solves use only the finite sheet. No attachments, part, or exemptions added to the hand.',
                captures=results,stress=stress)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('working',type=Path)
    p.add_argument('joint',choices=NAMES)
    p.add_argument('result',type=Path)
    a=p.parse_args()
    save(a.result,run(a.working,a.joint))

