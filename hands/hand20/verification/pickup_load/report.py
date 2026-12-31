"""Assemble a relative ledger without promoting a dynamics screen to a clearance pass."""
from __future__ import annotations
import csv
import hashlib
import json
import os
from pathlib import Path

HERE=Path(__file__).resolve().parent
OUT=Path(os.environ.get('R120_OUT',HERE.parents[2]/'proof'))
LADDER={'fit_stop':[32,50,75,95,105,115,125],
        'fit_strip':[32,40,50,95,125,150,200,250,300,400,500]}


def read(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def profile_check(root,phase,key):
    p=read(root/'profile_trace'/phase/(key+'.json'))
    if not p:
        return None
    pin=read(root/'inputs.json')
    log='traces' if phase=='screen' else 'paths_data'
    if (p['case']!=key or p['phase']!=phase or p['manifest_sha256']!=pin['working']
            or p['wire_stamp']!=pin['wire_stamp'] or p['trace_sha256']!=digest(root/log/(key+'.npz'))
            or p['input_sha256']!=digest(root/phase/(key+'.json'))):
        raise ValueError('stale profile '+key)
    return bool(p['warning_states']==0 and p['command_residual_deg']<1e-9
                and p['minimum_limit_reserve_deg']>=-1e-9 and p['max_cmc_deg']<=60.
                and all(s['mm']>=.5 for s in p['strip'].values()))


def guard_identity(root,p,key,phase):
    method=read(root/'paths/method.json')
    pin=read(root/'inputs.json')
    if not method or not pin:
        raise ValueError('missing production motion provenance '+key)
    folder='traces' if phase=='screen' else 'paths_data'
    if (p['manifest_sha256']!=pin['working'] or p['wire_stamp']!=pin['wire_stamp']
            or method['manifest_sha256']!=pin['working'] or method['method']!=p['method']
            or method['method']!='166c4117d7058d1bfa3507548890986188dce09f4821f2969efbd5b555b07a59'
            or method['scene']!='5b63a88b6dd3c76dfe92732b7817c44fc3d0c0e4086afbb5ee78637da8bf73c1'
            or method['allowlist']!='51c9f62bbb9c1e419bc4cd48a70728741cf1418ca8ad4c6d9f268b279426f099'
            or method['inventory']!='71d07a1f01666f4a07bf4c2ec65be07531f3fcea36b0f6877e2bbfc4969b4d00'
            or method['wire_stamp']!=pin['wire_stamp'] or method['parts']!=416
            or method['hinges']!=20 or p['trace_sha256']!=digest(root/folder/(key+'.npz'))):
        raise ValueError('stale guard evidence '+key)
    reports=([entry['report'] for entry in p['checks'].values()] if phase=='screen'
             else [p['command'],p['achieved']])
    for r in reports:
        if not r:
            continue
        if (r['accepted']!=(r['verdict']=='clear' and bool(r['legs']) and not r['reasons'])
                or r['motor_approval'] or (r['accepted'] and
                (r['scene_sha256']!=method['scene'] or r['skeleton_sha256']!=pin['skeleton']
                 or r['parts_checked']!=416))):
            raise ValueError('invalid guard report '+key)


def gate(root,key):
    p=read(root/'paths'/(key+'.json'))
    if not p:
        return None
    if root==OUT:
        guard_identity(root,p,key,'screen')
    states={k:v['report']['accepted'] for k,v in p['checks'].items()}
    return bool((states.get('open_to_pre') or states.get('staged_to_pre')) and states.get('command')
                and states.get('achieved') and not p.get('achieved_limit_excess_deg',{}))


def row(root,path):
    key=path.stem
    name,grams,mode=key.split('_',2) if not key.startswith('fit_') else key[4:].split('_',2)
    name=('fit_'+name) if key.startswith('fit_') else name
    r=read(path)
    if 'score' not in r:
        return None
    s=r['score']
    raw=read(root/'full'/path.name)
    if raw and root==OUT:
        if (raw['manifest_sha256']!=r['manifest_sha256'] or raw['wire_stamp']!=r['wire_stamp']
                or raw['spec']!=r['spec'] or raw['mode']!=mode or raw['settings']!=r['settings']):
            raise ValueError('stale native replay '+key)
    full=raw.get('result',{})
    hold=full.get('clean_working_416',full.get('power_wrap_safe_retained'))
    controls=read(root/'controls'/f'{name}_{grams}.json')
    state=gate(root,key)
    moving=read(root/'moving'/'screen'/path.name)
    wire=bool(moving['meets_loom_margin_at_samples'] and not moving['warnings']) if moving else None
    if root==OUT and moving:
        refs=read(root/'moving'/'reference_bounds.json')
        extra=refs.get('results',{}).get(key)
        if not extra or 'positive_all' not in refs:
            wire=None
        else:
            if (refs['working_sha256']!=r['manifest_sha256'] or extra['trace_sha256']!=moving['trace_sha256']
                    or refs['wire_stamp']!=r['wire_stamp'] or moving['bank']!=r['wire_stamp']
                    or len(extra['parts'])!=55 or moving['wires']!=100):
                raise ValueError('stale or incomplete reference evidence '+key)
            wire=wire and all(x[0]>0 for x in extra['minimum'].values())
    mode_ok=mode=='nominal'
    cl=controls.get('pickup_controls_ok') if mode_ok else None
    if controls and root==OUT and (controls['manifest_sha256']!=r['manifest_sha256']
            or controls['wire_stamp']!=r['wire_stamp'] or controls['recipe']!=name
            or controls['mass_g']!=float(grams)):
        raise ValueError('stale controls '+key)
    profile=profile_check(root,'screen',key)
    critical=[r['dynamics_candidate'],hold,cl,state,wire,profile]
    if not mode_ok:
        verdict='sensitivity_or_control'
    elif any(x is False for x in critical):
        verdict='failed'
    elif all(x is True for x in critical):
        verdict='checked_pickup'
    else:
        verdict='incomplete'
    return dict(recipe=name,mass_g=float(grams),mode=mode,mu=r['friction'],dynamic_candidate=r['dynamics_candidate'],
        native_416_hold=hold,negative_controls_and_half_step=cl,guard=state,wire_samples=wire,profile_samples=profile,verdict=verdict,
        hold_clearance_mm=s['min_hold_clearance_mm'],end_lift_mm=s['end_lift_mm'],slip_mm=s['max_slip_mm'],
        first_5mm_s=r.get('first_5mm_slip_s'),turn_deg=s['max_rotation_deg'],opposed_fraction=s['opposed_fraction'],
        mean_hold_squeeze_N=s['mean_hold_squeeze_N'],mean_up_N=s['mean_up_N'],end_normal_N=s['end_normal_N'],
        lost_opposition_or_fell_behind_s=s['first_drop_s'],
        peak_Nm=s['peak_torque_Nm'],peak_joint=s['peak_torque_joint'],hold_peak_Nm=r.get('hold_peak_torque_Nm'),
        hold_peak_joint=r.get('hold_peak_joint'),at_cap_s=s['at_cap_s'],max_cmc_deg=r['max_cmc_deg'],
        failure=s['failed'],forbidden=' '.join(r['forbidden']),fixture_hits=len(r['fixture_contacts']),
        self_hits=len(r['self_contacts']),pad_screen=' '.join(r['soft_pad_over_screen']),
        reference_gap_mm=full.get('motion_min_loom_mm'),nearest_reference=full.get('motion_min_loom_part'),
        approach_reference_gap_mm=full.get('approach_min_loom_mm'),
        reference_to_table_mm=full.get('wire_table_min_mm'),native_pad_only=full.get('pad_only_clean'),
        native_pad_impulse_share=full.get('pad_load_share'),
        moving_wire_lower_mm=moving.get('minimum',{}).get('object',{}).get('lower_mm'),
        controls_sha256=r['controls_sha256'],normalized_xml_sha256=r['shape_sha256'],
        evidence=path.relative_to(OUT).as_posix())


def write_rows(path,records):
    if not records:
        return
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(records)


def build(root):
    rows=[]
    for path in sorted((root/'screen').glob('*.json')):
        if not path.stem.startswith(('fit_','cylinder_')):
            continue
        info=row(root,path)
        if info:
            rows.append(info)
    rows.sort(key=lambda r:(r['recipe'],r['mass_g'],r['mode']))
    write_rows(root/'trials.csv',rows)
    fixed={}
    for k,required in LADDER.items():
        family=[r for r in rows if r['recipe']==k and r['mode']=='nominal']
        if not family:
            continue
        hashes={f:sorted({r[f] for r in family}) for f in ('controls_sha256','normalized_xml_sha256','mu')}
        if not all(len(v)==1 for v in hashes.values()):
            raise ValueError(k+' changed motion, scene other than mass, or friction')
        tested=[r['mass_g'] for r in family]
        fixed[k]=dict(masses_g=tested,untested_g=sorted(set(required)-set(tested)),
             dynamics_only_successes_g=[r['mass_g'] for r in family if r['dynamic_candidate']],
             full_native_hold_g=[r['mass_g'] for r in family if r['native_416_hold'] is True],
             native_controls_g=[r['mass_g'] for r in family if r['negative_controls_and_half_step'] is True],
             recorded_motion_guard_g=[r['mass_g'] for r in family if r['guard'] is True],
             checked_pickup_g=[r['mass_g'] for r in family if r['verdict']=='checked_pickup'],**hashes)
    placements=[]
    for phase in ('drop','place','settle'):
        for path in sorted((root/phase).glob('*.json')):
            result=read(path)
            m=result['metrics']
            p=read(root/'clearance'/phase/path.name)
            g=read(root/'paths'/phase/path.name)
            w=read(root/'moving'/phase/path.name)
            continuation=None
            whole=None
            if g:
                if root==OUT:
                    guard_identity(root,g,path.stem,phase)
                continuation=bool(g['command']['accepted'] and (g['achieved'] or {}).get('accepted')
                                  and not g.get('achieved_limit_excess_deg',{}))
                prefix=gate(root,path.stem.replace('_release','_nominal'))
                whole=bool(continuation and prefix) if prefix is not None else None
            if p and root==OUT:
                if (p['trace_sha256']!=digest(root/'paths_data'/(path.stem+'.npz'))
                        or p['manifest_sha256']!=result['result']['manifest_sha256']
                        or p['counts']!=dict(reference=55,solid=361)):
                    raise ValueError('stale release proof '+path.stem)
            placements.append(dict(evidence=path.relative_to(OUT).as_posix(),phase=phase,
                mass_g=result['result']['score']['mass_g'],prefix_matched=m['matched_reference'],
                supported_before_open=m['supported_before_open'],end_hand_N=m['end_hand_normal_N'],
                min_final_geom_gap_mm=m['final_mj_gap_mm'],support_N=m['last_quarter_mean_support_N'],
                tilt_deg=m['end_tilt_deg'],offset_mm=m['end_shift_xy_mm'],rise_mm=m['end_rise_mm'],
                movement_final_250ms_mm=m['last_quarter_center_motion_mm'],
                contacts_clear=m['clean_end_release'],rigid_clear=p.get('all_positive'),
                min_final_stl_gap_mm=p.get('minima',{}).get('final_solid_object',{}).get('gap_mm'),
                min_reference_gap_mm=p.get('minima',{}).get('reference_object',{}).get('gap_mm'),
                first_support_s=m.get('first_support_s'),peak_support_N=m.get('peak_support_N'),
                last_hand_touch_s=m.get('last_hand_touch_s'),profile_samples=profile_check(root,phase,path.stem),
                end_supported=m.get('end_supported'),upright_last_quarter=m.get('upright_within_5deg'),
                settled_last_quarter=m.get('settled_within_1mm'),post_open_clear=m.get('post_open_clear'),
                no_fixture_or_self_hits=not (result['result']['fixture_contacts'] or result['result']['self_contacts']),
                peak_Nm=m['peak_torque_Nm'],joint_limit_excess_deg=m['profile_excess_deg'],
                continuation_guard=continuation,guard=whole,
                moving_clear=bool(w['meets_loom_margin_at_samples'] and not w['warnings']) if w else None))
    write_rows(root/'placement.csv',placements)
    return fixed


def motion_ledger():
    rows=[]
    for phase in ('screen','place','drop'):
        home=OUT/'paths'
        if phase!='screen':
            home=home/phase
        for path in sorted(home.glob('fit*.json')):
            x=read(path)
            guard_identity(OUT,x,path.stem,phase)
            start=None
            if phase=='screen':
                checks=x['checks']
                start=any(checks.get(k,{}).get('report',{}).get('accepted')
                          for k in ('open_to_pre','staged_to_pre'))
                cmd=checks.get('command',{}).get('report',{})
                act=checks.get('achieved',{}).get('report',{})
                error=checks.get('achieved',{}).get('max_sample_error_deg')
            else:
                cmd=x['command']
                act=x['achieved'] or {}
                error=x['max_sample_error_deg']
            legs=act.get('legs',[])
            tight={}
            for key in ('rigid','loom'):
                r=min((leg['tight'][key] for leg in legs if key in leg['tight']),
                      key=lambda row:row['gap_mm'],default={})
                tight[key+'_tight_mm']=r.get('gap_mm')
                tight[key+'_tight_pair']=' '.join(r.get('pair',[]))
            rows.append(dict(phase=phase,case=path.stem,approach=start,command=cmd.get('verdict'),
                achieved=act.get('verdict'),achieved_legs=len(legs),max_sample_error_deg=error,
                legs_with_deficits=sum(bool(leg['below_target']) for leg in legs),
                **tight,evidence=path.relative_to(OUT).as_posix()))
    write_rows(OUT/'motion.csv',rows)
    return {phase:dict(cases=len([r for r in rows if r['phase']==phase]),
                achieved_legs=sum(r['achieved_legs'] for r in rows if r['phase']==phase),
                clear_cases=sum(r['phase']==phase and r['command']=='clear' and r['achieved']=='clear'
                   and r['approach'] is not False and r['achieved_legs']>0 and r['legs_with_deficits']==0
                   for r in rows)) for phase in ('screen','place','drop')}


def main():
    old=OUT/'preliminary'
    prior=build(old) if old.is_dir() else {}
    fixed=build(OUT)
    guarded=read(OUT/'paths/method.json')
    mapped=read(OUT/'mapped_prior/reference_bounds.json')
    summary=dict(bare_manifest_sha256=read(OUT/'terminals.json').get('bare_manifest_sha256'),
        prior_mapped_55=bool(mapped.get('positive_all') and len(mapped.get('reference_sha256',{}))==55),
        working_method_sha256=guarded.get('method'),working_hinges=guarded.get('hinges'),
        motion_guard=motion_ledger(),
        scope='R120 L8, computer simulation only. Every pass is specific to the trial and contact assumptions.',
        external_load_rating=False,physical_clearance_or_motor_approval=False,
        wire_stamp=read(OUT/'frozen.json')['wire_stamp'],working_manifest_sha256=read(OUT/'model.json').get('manifest_sha256'),
        frozen_ladders=fixed,archived_study_ladders=prior,
        assumptions=dict(model_cap_Nm=.21,catalog_rated_Nm=.35,instantaneous_excluded_Nm=.90,
            nominal_sliding_mu=.25,table_mu=.65,measured_friction=False,minimum_finger_strip_mm=.50,
            approach_mm=45,lift_mm=60,hold_s=2,dt_s=.001,half_step_s=.0005),
        unpowered_reference_intersections=[dict(case=f.stem,part=r['motion_min_loom_part'],
            gap_mm=r['motion_min_loom_mm'],evidence=f.relative_to(OUT).as_posix())
            for f in sorted((OUT/'full').glob('*_unpowered.json'))
            if (r:=read(f)['result'])['motion_min_loom_mm']<0.],
        scope_notes=['The limp control disables the fingers from the start while the external carriage still moves.',
        'Unloaded pad contact, block pinch and the structural cylinder wrap are separate experiments.',
        'A cylinder needs the bare palm-side finger structure. A grasp on the palm plate itself was not demonstrated.',
        'Blank ledger checks are unavailable. A candidate has passed only the screen.',
        'Pickup, deliberate airborne drop and supported placement are separate motions.',
        'A static reference attached to a link and a solved moving wire are different checks.',
        'The release control for the archived sphere remains outside the scope of this replay.'])
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print('working manifest',summary['working_manifest_sha256'])
    for k,v in fixed.items():
        print(k,'dynamic',v['dynamics_only_successes_g'],'all pickup checks',v['checked_pickup_g'])


if __name__=='__main__':
    main()
