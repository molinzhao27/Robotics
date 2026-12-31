"""Native drop control and a distinct supported placement continuation."""
from __future__ import annotations
from hashlib import sha256
import os
from scipy.spatial.transform import Rotation
import numpy as np

from scene import Scene, OUT, doc, write, check, rss
from verify import recipe, with_mass, trial, cases, g
from screen import measure


def run(scene,name,grams,mode):
    check(name in ('fit_wrapstop','fit_strip','fit_stop'),'not a selected placement')
    spec=with_mass(recipe(name),grams)
    tr=trial(spec)
    place=mode!='release'
    observe=3. if place and os.getenv('R120_SETTLE')=='1' else 0.
    phase='settle' if observe else ('place' if place else 'drop')
    hist={}
    r=measure(scene,spec,mode,hist,place=place,observe_s=observe)
    if observe:
        prev=OUT/'paths_data'/f'{name}_{grams:g}_{mode}.npz'
        with np.load(prev) as p:
            for k in ('t','q','controls','wrist','center','rotation','supported','normal'):
                check(np.array_equal(p[k],hist[k][:len(p[k])]),'changed placement '+k)
    t=hist['t']
    dt=r['dt_s']
    center=hist['center']*1000
    tau=np.abs(hist['torque'])
    tilt=np.degrees(np.arccos(np.clip(Rotation.from_quat(hist['rotation'],scalar_first=True).as_matrix()[:,2,2],-1.,1.)))
    up=hist['supported']
    fn=hist['normal'].sum(axis=1)
    touch=np.flatnonzero(fn>1e-4)
    start=g.END if place else g.RELEASE_START
    open_t=g.END+1. if place else g.RELEASE_START
    end_open=open_t+.45
    after=t>=start
    supp=np.flatnonzero(after & (up>.02))
    end=t>=t[-1]-.25
    first_support=float(t[supp[0]]) if len(supp) else None
    n=round(g.END/dt)
    phash=sha256(hist['controls'][:n].tobytes()).hexdigest()
    initial=OUT/'screen'/f'{name}_{grams:g}_{mode}.json'
    check(initial.is_file(),'record the corresponding pickup or drop first')
    original=doc(initial)
    check(original['manifest_sha256']==scene.meta['manifest_sha256'],'manifest changed')
    check(phash==original['controls_sha256'] and r['shape_sha256']==original['shape_sha256'],'command/geometry drift')
    check(r['score']==original['score'],'pickup or native release changed')
    safe=np.rad2deg(hist['q'])
    lo,hi=np.rad2deg(scene.rig.limits).T
    excess=np.maximum(np.maximum(lo-safe,safe-hi),0.)
    metric=dict(phase=phase,observe_s=observe,last_sample_s=t[-1],prefix_sha256=phash,matched_reference=initial.is_file(),dt_s=dt,
        start_s=start,open_s=open_t,open_end_s=end_open,retreat_end_s=g.END+2. if place else None,
        first_support_s=first_support,supported_before_open=bool(np.min(up[(t>=open_t-.05)&(t<open_t)])>.02),
        last_hand_touch_s=t[touch[-1]] if len(touch) else None,end_hand_normal_N=fn[-1],
        peak_hand_normal_after_open_N=float(fn[t>=end_open].max()),end_support_N=up[-1],weight_N=tr.mass_g*.00981,
        last_quarter_mean_support_N=up[end].mean(),end_center_mm=center[-1],end_rise_mm=center[-1,2]-center[0,2],
        end_shift_xy_mm=np.linalg.norm(center[-1,:2]-center[0,:2]),tilt_at_open_deg=tilt[t.searchsorted(open_t)],
        end_tilt_deg=tilt[-1],max_tilt_from_lower_or_release_deg=tilt[after].max(),
        last_quarter_center_motion_mm=np.linalg.norm(center[end]-center[-1],axis=1).max(),
        peak_support_N=up[after].max(),peak_torque_Nm=tau.max(),peak_joint=scene.rig.sk.JOINTS[tau.max(axis=0).argmax()],
        stage_retraction_mm=np.linalg.norm(hist['wrist'][-1]-hist['wrist'][t.searchsorted(end_open)])*1000,
        profile_excess_deg=excess.max(),peak_hand_rpm=np.max(np.abs(hist['speed']))*30/np.pi,
        clean_end_release=bool(fn[-1]<.02 and r['end_clearance']['final_mj_gap_mm']>0 and center[-1,2]-center[0,2]<15),
        object_peak_overlap_mm=1000*hist['object_depth'].max(),**r['end_clearance'])
    metric['upright_within_5deg']=bool(tilt[end].max()<5.)
    metric['settled_within_1mm']=bool(metric['last_quarter_center_motion_mm']<1.)
    metric['end_supported']=bool(abs(up[end].mean()/metric['weight_N']-1.)<.05)
    metric['post_open_clear']=bool(metric['peak_hand_normal_after_open_N']<.02)
    out=OUT/phase/f'{name}_{grams:g}_{mode}.json'
    write(out,dict(metrics=metric,result=r))
    log=OUT/('settled_data' if observe else 'paths_data')
    log.mkdir(exist_ok=True)
    np.savez_compressed(log/(out.stem+'.npz'),**{k:hist[k] for k in ('t','wrist','q','q_final','center','rotation','controls','normal','supported',
           'palm_quat','wrist_final','center_final','rotation_final')})
    print(out.name,phase,{k:round(float(metric[k]),5) for k in ('end_tilt_deg','end_shift_xy_mm','end_hand_normal_N',
       'end_support_N','final_mj_gap_mm','peak_torque_Nm','profile_excess_deg')},metric['supported_before_open'],
       metric['clean_end_release'],r['forbidden'],r['fixture_contacts'],r['self_contacts'],r['soft_pad_over_screen'],flush=True)


if __name__=='__main__':
    todo=list(cases())
    scene=Scene()
    for c in todo:
        run(scene,*c)
    print('RSS KiB',rss())
