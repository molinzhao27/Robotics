"""Numerical checks at selected rejection witnesses. Extra nodes, lengths and release."""
import argparse
import numpy as np
from pathlib import Path
from core import NAMES, R, identity, save
from trial import assess, circle_metrics, lengths, solve, taps
from shoe import shoes


def run(root,n,q):
    src=identity()
    loc=taps(root,n)
    rows=[]
    for count in (44,87):
        g=shoes(n,q)
        x,z=solve(n,q,{},nodes=count,iterations=750)
        free=assess(n,q,x,z,{},loc=loc)
        w,init=solve(n,q,{},nodes=count,extra=[o.backing() for o in g],seed=x,iterations=750)
        y,z=solve(n,q,{},nodes=count,extra=g,seed=w,iterations=750)
        clipped=assess(n,q,y,z,{},extra=g,loc=loc)
        clipped['placement_residual']=init
        clipped['placement_converged']=bool(init<=R.MAX_RESIDUAL)
        for kind,r in [('free',free),('held',clipped)]:
            print(n,q,count,kind,r['residual'],np.round(r['plane_mm'],6),round(r['minimum_R_mm'],5),
                  np.round(r['seated_foil_mm'],6),round(r['pair_mm'],6),flush=True)
        rows.append(dict(nodes=count,free=free,held=clipped))
    # Correct the small difference between free mark-to-mark G1 arc and assigned rod length.
    # No physical cut is being changed. Compare with ordinary model to gauge the approximation.
    x,z=solve(n,q,{})
    target=lengths(n)
    correction=np.zeros(4)
    for _ in range(3):
        correction+=target-circle_metrics(x)[1]
        x,z=solve(n,q,dict(trim=correction),seed=x)
        if max(abs(target-circle_metrics(x)[1]))<1.e-5:
            break
    corrected=assess(n,q,x,z,{},loc=loc)
    print('arc correction',corrected['max_abs_g1_vs_assigned_mm'],corrected['residual'],corrected['plane_mm'],flush=True)
    return dict(source=src,joint=n,q=q,tests=rows,physical_arc_length_match=corrected)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('working',type=Path)
    p.add_argument('joint',choices=NAMES)
    p.add_argument('angle',type=float)
    p.add_argument('result',type=Path)
    a=p.parse_args()
    save(a.result,run(a.working,a.joint,a.angle))

