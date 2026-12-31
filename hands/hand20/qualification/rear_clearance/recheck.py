"""Repeat only initially unresolved solves at the source iteration cap."""
import argparse
from pathlib import Path
from core import OP, R, identity, load, require, save
from trial import assess, solve, taps
from shoe import caught, shoes


def retest(root,n,proof):
    src=identity()
    loc=taps(root,n)
    results=[]
    trials=load(proof/('trial-'+n+'.json'))
    guide=load(proof/('shoe-'+n+'.json'))
    for item in trials['stress']:
        for row in item['stations']:
            if row['converged']:
                continue
            q,c=row['q'],row['case']
            x,z=solve(n,q,c,iterations=R.DEFAULT_ITERS)
            data=assess(n,q,x,z,c,loc=loc)
            print(n,'slot stress',q,z,data['plane_mm'],flush=True)
            results.append(dict(mode='slot stress',test=data))
    for entry in guide['captures']:
        row=entry['released']
        if row['converged']:
            continue
        q,c=row['q'],row['case']
        held,v=caught(n,q,c,loc)
        require(v['converged'] and v['placement_converged'],'holding')
        x,z=solve(n,q,c,seed=held,iterations=R.DEFAULT_ITERS)
        data=assess(n,q,x,z,c,loc=loc)
        print(n,'release',q,z,data['plane_mm'],flush=True)
        results.append(dict(mode='release',test=data))
    for row in guide['stress']:
        if row['converged'] and row['placement_converged']:
            continue
        q,c=row['q'],row['case']
        g=shoes(n,q)
        y,placement=solve(n,q,c,extra=[o.backing() for o in g],iterations=R.DEFAULT_ITERS)
        x,z=solve(n,q,c,extra=g,seed=y,iterations=R.DEFAULT_ITERS)
        data=assess(n,q,x,z,c,extra=g,loc=loc)
        data.update(placement_residual=placement,placement_converged=bool(placement<=R.MAX_RESIDUAL))
        print(n,'held stress',q,placement,z,data['plane_mm'],flush=True)
        results.append(dict(mode='held stress',test=data))
    return dict(source=src,joint=n,iteration_limit=R.DEFAULT_ITERS,retests=results)


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('working',type=Path)
    a.add_argument('joint',choices=['little_spread',OP])
    a.add_argument('proof',type=Path)
    z=a.parse_args()
    save(z.proof/('recheck-'+z.joint+'.json'),retest(z.working,z.joint,z.proof))

