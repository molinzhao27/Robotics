"""A one-sided bound on rigid re-seating, independent of the elastic solver.
This test applies to unchanged shape and the stated registration strip only.
"""
import argparse
import numpy as np
import itertools
from pathlib import Path
from core import NAMES, OD, R, RAD, identity, load, require, save
from trial import opening
from scipy.optimize import brentq
from slim.wiring import wrist_feed


def rigid_bound(n,q,p,slip):
    # Two material stations on each straight clamped tail at .20 and 1.80 mm.
    # .10 registration error still keeps both under the actual .05..1.95 bar.
    a=R.route(n)
    pa=R.start_strip(a)
    pb=R.ends(n,q,a)
    T=R._relative(n,q)
    require(abs(T[0,0])<1.e-10,'planes must be orthogonal')
    t=pa[0][1]
    v=np.cross([1.,0.,0.],t)
    bt=pb[0][1]
    bv=np.cross(T[:3,0],bt)
    height=.68-OD
    L=1.6
    width=2.25
    min_axial=np.sqrt(1-(height/L)**2)
    # The outside lane in the +parent-X direction cannot move further out
    # by more than the .05 side gap. No bound on inward lateral drift is needed.
    which_b=3 if bv[0]>=0 else 0
    x_b=abs(bt[0])*slip+abs(bv[0])*.05
    # Entire slot must have foil underneath and be inside the unclipped tap bore here.
    max_r=0.
    for pins,sign,tr in [(pa,-1,np.eye(4)),(pb,1,T)]:
        base=np.mean([z[0] for z in pins],axis=0)
        u=pins[0][1]
        cross=np.cross(tr[:3,0],u)
        for station,side in itertools.product((.2-slip,1.8+slip),(-1.49,1.49)):
            c=(base+u*sign*station+side*cross-tr[:3,3])@tr[:3,:3]
            max_r=max(max_r,np.linalg.norm(c[1:]))
    require(max_r<7.8,'station partly outside foil')
    options=[]
    for which_a,s0,s1 in itertools.product([0,3],[.2,1.8],[.2,1.8]):
        A=pa[which_a][0]-s0*t
        B=pb[which_b][0]+s1*bt
        # Any single convex weight is a certificate. No continuous search needed.
        lam=np.arange(1001)/1000
        w=(p-A)[None,:]-lam[:,None]*(B-A)
        tilt=height*np.maximum(abs(w@t)/L,abs(w@v)/width)
        axial=(1-min_axial)*np.maximum(0.,-w[:,0])
        cap=lam*x_b+tilt+axial
        j=cap.argmin()
        options.append(dict(inward_upper_mm=cap[j],weight_B=lam[j],A_lane=which_a+1,B_lane=which_b+1,
                            A_station_mm=s0,B_station_mm=s1,child_term_mm=lam[j]*x_b,
                            tilt_term_mm=tilt[j],axial_term_mm=axial[j]))
    bound=min(options,key=lambda v:v['inward_upper_mm'])
    return dict(bound,station_slip_mm=slip,max_slot_r_mm=max_r,
                unmet_lower_mm=R.OUTER_X+RAD-p[0]-bound['inward_upper_mm'])


def result(root):
    data=load(root/'nominal.json')
    require(data['source']==identity(),'different nominal evidence')
    out={}
    for n in NAMES:
        pp=data['arms'][n]['minima']['parent_plane']
        p=np.array(pp['xyz'])
        rows=[rigid_bound(n,pp['q'],p,d) for d in (0.,.05,.10)]
        out[n]=dict(q=pp['q'],lane=pp['lane'],required_mm=-pp['mm'],bounds=rows)
        print(n,round(-pp['mm'],6),[round(v['unmet_lower_mm'],6) for v in rows])
    yaw_limit=lambda a:brentq(lambda x:1.44/np.cos(np.deg2rad(x))+a*np.tan(np.deg2rad(x))-1.49,0.,5.)
    return dict(source=data['source'],rigid=out,
                assumed_cap_opening_mm=[1.90,2.98,.68],spare_height_mm=.68-OD,
                free_layer_mm=R.LANE-OD,
                tilt_bar_center_limit_deg=yaw_limit(.95),tilt_edge_limit_deg=yaw_limit(1.95),
                two_degree_bar_pivot_spare_side_mm=opening(yaw=2.)[0],
                stretch_over_cap_mm=-(opening(lift=.10)[1]),
                existing_tape_mm=[wrist_feed.TAPE_T_MIN,wrist_feed.TAPE_T_NOM,wrist_feed.TAPE_T_MAX],
                tape_min_excess_over_seated_row_mm=wrist_feed.TAPE_T_MIN+OD-R.LANE)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('proof',type=Path)
    a=p.parse_args()
    save(a.proof/'bounds.json',result(a.proof))

