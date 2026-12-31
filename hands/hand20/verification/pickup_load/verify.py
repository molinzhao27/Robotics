"""Independent complete pickup replay using the R120 L8 inputs and original verifier."""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from scene import Scene, GID, OUT, BANK, doc, check, write, rss
from slim.simulation import grasp as g
from slim.simulation.search.card_balance import search as block
from slim.simulation.search.ball_oblique import search as ball
from tools.working_grip import cylinder as cyl, replay as w


def recipe(name):
    if name == 'cylinder':
        # Use only the 10 degree command schedule as a proposed motion on the selected hand.
        base = cyl.build_locked_cylinder_spec()
        trial = replace(base.trial, geometry_id=GID)
        return replace(base, name='r120_cyl10', trial=trial)
    check(name in ('fit_stop','fit_strip','fit_wrapstop'),'unsupported load case')
    return unpack(doc(Path(__file__).with_name(name+'.json')))


def unpack(d):
    if 'oblique' in d:
        ob = d['oblique']
        spec = block._bs_from_dict({**d,**ob})
    else:
        kw = dict(d)
        kw['trial'] = g.Trial(**{k:g._tuple(x) for k,x in kw['trial'].items()})
        spec = ball.ObliqueBallSpec(**kw) if 'early_power' in d else cyl.CylSpec(**kw)
    check(trial(spec).geometry_id == GID, 'wrong recipe')
    return spec


def trial(s):
    return (s.oblique if hasattr(s,'oblique') else s).trial


def with_mass(spec, grams):
    if hasattr(spec,'oblique'):
        return replace(spec,oblique=with_mass(spec.oblique, grams))
    return replace(spec,trial=replace(spec.trial,mass_g=float(grams)))


def held(spec):
    if hasattr(spec,'oblique'):
        return replace(spec,oblique=held(spec.oblique))
    return replace(spec,trial=replace(spec.trial,grip=spec.trial.pre))


def challenge(tr, mode):
    kw = {'nominal':{}, 'held_open':{},'half_step':{'dt':.0005},'release':{'release':True},
          'unpowered':{'unpowered':True}, 'near_zero':{'mu':.001}, 'mu20':{'mu':.20},
          'mu15':{'mu':.15}, 'slick':{'mu':.08}}
    if mode in kw:
        return kw[mode]
    offs = {'left':-1.2,'right':1.2,'closer':-1.,'further':1.}
    d = offs[mode]
    if tr.shape=='box':
        return dict(world_offset_mm=(d,0.,0.) if mode in ('left','right') else (0.,d,0.))
    return dict(off_kw={'along' if mode in ('left','right') else 'depth':d})


def run(scene, name, grams, mode):
    spec = with_mass(recipe(name), grams)
    if mode=='held_open':
        spec=held(spec)
    tr = trial(spec)
    kw = challenge(tr,mode)
    g.check(scene.rig,tr)
    label={'unpowered':'unpowered_limp','near_zero':'zero_friction_mu0.001','slick':'low_friction_mu0.08',
           'half_step':'half_step_dt0.0005'}.get(mode,mode)
    common = dict(cad=scene.cad,solids=scene.refs[2].begin(),case_label=label,**kw)
    args = scene.rig,scene.inertials,scene.data,spec
    if tr.shape == 'box':
        row = w.simulate_block_416(*args,ref_loom_ctx=scene.ctx(tr),**common)
    elif tr.shape == 'cylinder':
        row = cyl.simulate_cylinder_416(*args,ref_ctx=scene.ctx(tr),**common)
    else:
        raise ValueError('sphere verification is a separate study')
    record = dict(name=name,mass_g=grams,mode=mode,settings=kw,spec=asdict(spec),
                  result=row,verification='361 solid contact bodies and sampled 55 rigid references',
                  references_built=scene.refs[2].created,peak_cached_triangles=scene.refs[2].peak_tris)
    record.update(wire_stamp=BANK,manifest_sha256=scene.meta['manifest_sha256'])
    record.update(cache_policy='wrist-first' if scene.refs[2].prefer_wrist_eviction else 'least-recent',
                  reference_requests_cumulative=scene.refs[2].requests.copy())
    output = OUT/'full'/f'{name}_{grams:g}_{mode}.json'
    write(output, record)
    print(output.name, {k:row.get(k) for k in ('sim_retained','clean_working_416','power_wrap_safe_retained','end_lift_mm',
        'max_slip_mm','max_rotation_deg','peak_torque_Nm','motion_min_loom_mm','no_go_reasons') if k in row}, 'KiB',rss(),flush=True)
    return row


def cases():
    p = argparse.ArgumentParser()
    p.add_argument('cases', nargs='+',help='name,grams[,mode] for each case')
    for c in p.parse_args().cases:
        name,grams,*modes=c.split(',')
        yield name,float(grams),modes[0] if modes else 'nominal'


if __name__=='__main__':
    todo=list(cases())
    scene=Scene()
    scene.full()
    for c in todo:
        run(scene,*c)
