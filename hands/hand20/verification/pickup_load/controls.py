"""Collect a native control verdict only from complete, matching 416 replay rows."""
from __future__ import annotations
import argparse
from dataclasses import asdict
from scene import BANK, OUT, doc, write, check, inputs, frozen
from verify import trial, recipe, with_mass, held, challenge, cyl, w


def collect(name,grams):
    spec=with_mass(recipe(name),grams)
    cylinder=trial(spec).shape=='cylinder'
    modes=['held_open','unpowered','release','slick' if cylinder else 'near_zero','half_step']
    pins=inputs()[1]
    rows={}
    for mode in ['nominal',*modes]:
        key=f'{name}_{grams:g}_{mode}'
        full=doc(OUT/'full'/(key+'.json'))
        screen=doc(OUT/'screen'/(key+'.json'))
        check(full['manifest_sha256']==screen['manifest_sha256']==pins['working'],'hand')
        check(full['wire_stamp']==screen['wire_stamp']==BANK,'bank')
        check(full['mode']==mode and full['mass_g']==grams and full['name']==name,'recipe')
        check(full['settings']==screen['settings']==challenge(trial(spec),mode),'control options')
        import json
        expect=json.loads(json.dumps(asdict(held(spec) if mode=='held_open' else spec)))
        check(full['spec']==screen['spec']==expect,'changed geometry or grip')
        s,r=screen['score'],full['result']
        check(r['sim_retained']==s['retained'],'retention')
        for k in ('max_slip_mm','max_rotation_deg','end_lift_mm','peak_torque_Nm','end_normal_N'):
            check(abs(s[k]-r[k])<=.00006,f'{key} {k} differs across replays')
        rows[mode]=r
    controls=[rows[m] for m in modes]
    verdict=cyl.evaluate_cylinder_controls(controls) if cylinder else w._controls_verdict(controls)
    drop=doc(OUT/'drop'/f'{name}_{grams:g}_release.json')['metrics']
    extra=dict(held_open_dropped=not rows['held_open']['sim_retained'] and rows['held_open']['end_lift_mm']<5.,
          release_dropped=not rows['release']['sim_retained'] and rows['release']['end_lift_mm']<15.
          and rows['release']['end_normal_N']<.02 and drop['clean_end_release'] and drop['matched_reference'])
    record=dict(recipe=name,mass_g=grams,manifest_sha256=pins['working'],wire_stamp=BANK,
        nominal_hold_ok=rows['nominal']['power_wrap_safe_retained' if cylinder else 'clean_working_416'],
        native_controls=verdict,extra_checks=extra,
        pickup_controls_ok=bool(verdict['controls_ok'] and all(extra.values())),native_cases=[v['case'] for v in controls],
        note='A negative drop is an expected control outcome. Unpowered drift or contact does not confer motor safety.')
    write(OUT/'controls'/f'{name}_{grams:g}.json',record)
    print(name,grams,verdict,extra,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('cases',nargs='+')
    args=p.parse_args()
    frozen()
    for case in args.cases:
        name,grams=case.split(',')
        collect(name,float(grams))
