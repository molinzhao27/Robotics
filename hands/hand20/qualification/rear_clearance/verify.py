"""Self-check for this rejection study. Fails closed on mismatches. No approval path."""
import argparse
import numpy as np
from pathlib import Path
from core import (
    HAND, MANIFEST, NAMES, OD, OP, R, RAD, digest, dist, identity, load, other, require,
    save, scene, shapes, tube_axis
)
from trial import prepared, problem, separated, stations
from shoe import Shoe
from bounds import rigid_bound


def controls():
    values={}
    n=NAMES[0]
    for label,case in [('raised_solder',dict(lift=[.1,0.])),('over_OD',dict(od=.65)),('yaw_three',dict(yaw=[3.,0.]))]:
        try:
            problem(n,-15.,case)
        except ValueError as e:
            values[label]=str(e)
        else:
            raise ValueError('negative control accepted '+label)
    x,h,d=prepared(n,-15.,{})
    require(np.allclose(x,shapes.crossing(n,-15.),atol=1.e-10,rtol=0.),'fixed row coordinates')
    # FCL must resolve an interior skew intersection rather than just vertices.
    a=tube_axis([np.array([[0,0,0],[0,0,2.]])])
    for delta in (-.01,.01):
        b=tube_axis([np.array([[-1,OD+delta,1.],[1,OD+delta,1.]])])
        require(abs(dist(a,b)-OD-delta)<1.e-10,'skew-line control')
    o=Shoe(n,-15.)
    x=o.origin+np.array([o.r,0.,0.])
    m=o.gap(np.stack((x,x+[RAD,0,0],x+[RAD-.01,0,0],x+10*o.cross)))[0]
    require(max(abs(m[:3]-[0.,RAD,RAD-.01]))<1.e-9 and m[3]>4.9,'finite restraint')
    values.update(unchanged_pin=True,two_signed_segment_controls=True,finite_sheet_edge=True)
    return values


def run(root,folder):
    src=identity()
    def read(tag):
        data=load(folder/(tag+'.json'))
        require(data['source']==src,tag+' sources')
        return data
    scene_rows=scene(root)
    require(all(digest(root/r['stl'])==r['stl_sha256'] for r in scene_rows.values()),'416 file registration')
    nom=read('nominal')
    bound=read('bounds')
    ext=read('exterior')
    require(digest(HAND/'tools/working_hand/motion_inventory.json')==ext['inventory_sha256'],'inventory')
    require(nom['manifest_sha256']==ext['manifest_sha256']==MANIFEST,'roots')
    require(nom['unique_snapshots']==ext['snapshots']==36,'configuration count')
    out=dict(source=src,manifest_sha256=MANIFEST,verified_STL_count=len(scene_rows),controls=controls(),
             benchmark='All five remain on HOLD. Counterexamples are evidence against the tested cases only.',
             spans={})
    out['input_files_sha256']={p:digest(HAND/p) for p in [
        'slim/architecture/contract.md','slim/profile.py','slim/palm.py','slim/links.py',
        'slim/wiring/wrist_feed.py','slim/tests/test_moving_wire_cad.py',
        'tools/working_hand/motion_inventory.json','tools/working_hand/motion_allowlist.json',
        'electronics/wiring_schedule.md','electronics/limits.md','verification/working_envelope/check.py']}
    out['samples']=sum(v['samples'] for v in nom['arms'].values())
    require(out['samples']==390,'nominal coverage')
    for k in ('rigid','other_loom'):
        entries=[v[k] for row in ext['by_span'].values() for v in [row['isolated_worst'],row['snapshots_worst']] if v]
        out['least_external_'+k]=min(entries,key=lambda r:r['mm'])
        require(min(v['mm'] for v in entries)>.4,'excursion interference')
    for n in NAMES:
        arm=nom['arms'][n]
        trial=read('trial-'+n)
        rail=read('shoe-'+n)
        cad=read('cad-'+n)
        near=read('near-'+n)
        q=arm['minima']['parent_plane']['q']
        x=shapes.crossing(n,q)
        a,b,_,_=problem(n,q,{})
        require(max(np.linalg.norm(x[:,i]-np.array([z[0] for z in s]),axis=1).max()
                    for i,s in ((0,a),(-1,b)))<1.e-9,'bank release marks')
        for i,s in [(0,a),(-1,b)]:
            tangent=x[:,i+1]-x[:,i] if i==0 else x[:,i]-x[:,i-1]
            tangent/=np.linalg.norm(tangent,axis=1)[:,None]
            require(max(np.linalg.norm(tangent-[z[1] for z in s],axis=1))<1.e-9,'bank grip direction')
        p=arm['minima']['parent_plane']['xyz']
        proof=rigid_bound(n,q,np.array(p),.10)
        untouched=bound['rigid'][n]['bounds'][-1]['unmet_lower_mm']
        require(abs(proof['unmet_lower_mm']-untouched)<1.e-12 and untouched>.001,'rigid bound')
        require(len(trial['initial'])==16 and len(trial['eligible'])==16,'slot coverage')
        require(max(v['worst_plane_mm'] for v in trial['initial'])<-.03,'unexpected slot result')
        best=trial['initial'][trial['best_index']]
        require(near['slot_case']==cad['slot_case']==best['case'],'slot identity')
        require(len(near['stations'])==3*len(stations(n)),'full span coverage')
        measures=cad['measures']
        require(all(v['checks']['closed_valid_pipes']==4 and v['checks']['max_jump_deg']<.05 for v in measures),'CAD')
        baseline=[v for v in measures if v['mode']=='bank']
        hits={}
        for key in (n,other(n)):
            v=min(baseline,key=lambda row:row['terminals'][key]['CAD_axis_minus_radius_mm'])
            entry=v['terminals'][key]
            common=entry['intersection']
            require(common and common['valid'] and common['volume_mm3']>0 and entry['production_mesh_axis_minus_radius_mm']<0,'foil')
            hits[key]=dict(q=v['q'],lane=entry['closest_lane'],gap_mm=entry['CAD_axis_minus_radius_mm'],
                           volume_mm3=common['volume_mm3'])
        row=min(baseline,key=lambda v:v['jackets']['axis_minus_diameter_mm'])
        j=row['jackets']
        require(j['intersection']['valid'] and j['intersection']['volume_mm3']>0,'missing same-bundle overlap')
        redo=read('recheck-'+n)['retests'] if n in (OP,'little_spread') else []
        def final(row,mode):
            if row['converged'] and row.get('placement_converged',True):
                return row
            found=[v['test'] for v in redo if v['mode']==mode and v['test']['q']==row['q'] and v['test']['case']==row['case']]
            require(len(found)==1,'retry match')
            return found[0]
        cut=[[final(v,'slot stress') for v in row['stations']] for row in trial['stress']]
        require(len(cut)==8 and all(r['converged'] for v in cut for r in v),'trim solves')
        worst=[min(min(v['plane_mm']) for v in scenario) for scenario in cut]
        shots=[row['held'] for row in rail['captures']]
        release=[final(row['released'],'release') for row in rail['captures']]
        stress=[final(row,'held stress') for row in rail['stress']]
        held=[row for row in stress if row['converged'] and row['placement_converged']]
        require(all(row['converged'] and row['placement_converged'] for row in shots),'held solutions')
        require(all(row['converged'] for row in release),'release solutions')
        require(len(held)==(7 if n==OP else 8),'held stress count')
        # Two .60 OD combinations fit the planes at the tested angles but
        # both still intersect their own taps. Keep each criterion explicit.
        fits=[i for i,mm in enumerate(worst) if mm>=0]
        require(fits==([5] if n in ('middle_spread','ring_spread') else []),'cut plane classifications')
        require(all(min(separated(v) for v in group)<0. for group in cut),'no combined counterexample')
        for i in fits:
            require(all(v['case']['od']==.60 for v in cut[i]) and
                    min(min(v['own_mesh_mm'].values()) for v in cut[i])<-.02,'thin sensitivity')
        require(all(min(r['plane_mm'])>0 for r in shots),'unexpected placement')
        out['spans'][n]=dict(bank_plane_mm=arm['minima']['parent_plane']['mm'],
            bank_angle=q,min_rigid_unmet_mm=untouched,
            taps=hits,CAD_jackets_mm=j['axis_minus_diameter_mm'],CAD_jackets_deg=row['q'],
            best_slot=best['case'],best_plane_mm=best['worst_plane_mm'],
            cut_cases_inside_planes_only=fits,cut_solve_count=sum(map(len,cut)),cut_case_worst_planes_mm=worst,
            nominal_held=len(shots),held_stress_usable=len(held),
            held_min_plane_mm=min(min(r['plane_mm']) for r in shots),
            held_stress_min_plane_mm=min(min(r['plane_mm']) for r in held),
            held_R_mm=min(r['minimum_R_mm'] for r in shots),
            held_stress_R_mm=min(r['minimum_R_mm'] for r in held),
            released_min_plane_mm=min(min(r['plane_mm']) for r in release),
            sheet_min_plane_mm=min(r['min_hardware_plane_gap_mm'] for r in shots))
    press=read('pressure')['comparisons']
    require(all(max(v['initial_residual'],v['placement_residual'],v['residual'])<=R.MAX_RESIDUAL for v in press),'pressure accuracy')
    require(press[1]['palm_common']['volume_mm3']>0 and press[1]['palm_common']['valid'] and
            press[1]['minimum_R_mm']<5.3 and press[0]['palm_CAD_mm']>.8,'refined palm check')
    require(all(min(v['plane_mm'])<0 for v in press[2:]),'end isolation')
    for n in ('middle_spread',OP):
        d=read('contact-'+n)['tests']
        require(d[1]['intersection']['valid'] and d[1]['intersection']['volume_mm3']>0,'body witness')
        require(not d[3]['intersection'] and d[3]['mesh_signed_mm']>.30,'command comparison')
    for tag in ('ring_spread-8','thumb_opposition-65','thumb_opposition-85'):
        d=read('refine-'+tag)
        require(all(r['free']['converged'] and r['held']['converged'] and r['held']['placement_converged']
                    for r in d['tests']),'node sensitivity')
        require(d['physical_arc_length_match']['max_abs_g1_vs_assigned_mm']<1.e-5 and
                d['physical_arc_length_match']['converged'],'length sensitivity')
    print('Verified',out['samples'],'nominal stations and',len(out['spans']),'rejection groups.')
    for name,v in out['spans'].items():
        print(name,'best trim witness',round(max(v['cut_case_worst_planes_mm']),5),
              'min held',v['held_min_plane_mm'],'held stress R',v['held_stress_R_mm'])
    return out


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('working',type=Path)
    a.add_argument('proof',type=Path)
    z=a.parse_args()
    save(z.proof/'summary.json',run(z.working,z.proof))

