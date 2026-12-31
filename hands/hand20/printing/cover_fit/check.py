"""Check the scope, placements, project identities and holds of the focused Plate report."""
import argparse
from pathlib import Path
from xml.etree.ElementTree import Element

import numpy as np

from evidence import ACTIVE, BARE, CHECK, P, PLATE, REPLACED, SKELETON, THUMB, read, require, sha
from placement import BANK, CONTACTS, WAYPOINTS
from projects import transform

HELD = {
    '7a6568a852cb3fc1e4e0e13e2fd994dbaacc2b827b8ec2b8a84fdc3a8318a89f':{'plate_thumb_mcp_back'},
    '98cb180097d35f330cde670dcc9c2a16e99c97f12d1cf64ea8535d1e6d28dbb1':
        {'plate_thumb_mcp_clamp','plate_little_mcp_clamp'},
}


def check_screen(s,names,total,joints):
    require(sum(s[k] for k in ('fixed_pairs','hinge_pairs','other_moving_pairs'))==total,'pair coverage')
    require(s['nested_moving_part_at_neutral'] is None and set(s['poses'])==names,'station coverage')
    require(all(not p['shortfalls'] and not p['broad'] for p in s['poses'].values()),'pose rejected')
    routes = {'open>contact_'+d:3 for d in P.FINGERS}|{'open>hero':1,'open>fist':2}
    require({k:len(v) for k,v in s['approaches'].items()}==routes,'path coverage')
    require(len(s['hinges'])==joints,'hinge coverage')
    for r in list(s['hinges'].values())+[leg for route in s['approaches'].values() for leg in route]:
        require(r['state']=='clear' and r['samples'] and not r['below_target'] and not r.get('broad')
                and not r.get('contact') and not r.get('left'),'unresolved interval')


def check_panel(proof,panel,local):
    from installation import bound
    r = read(proof/'panel8b.json')
    job = read(proof/'installation.json')
    require(job['plate_manifest_sha256']==r['plate_manifest_sha256']==PLATE and
            sha(Path(__file__).with_name('panel8b.py'))==r['generator_sha256'],'standalone source')
    files = r['artifacts_sha256']
    require(len(files)==2 and all(sha(panel/name)==digest for name,digest in files.items()) and
            job['orientation_sha256']==files['plate_palm_8b_relief_distal_down.stl'],'artifact identity')
    require(np.array_equal(np.array(r['bed_from_palm'])[:3,:3],[[1,0,0],[0,0,1],[0,-1,0]]) and
            r['step']['solids']==1 and r['subset'] and not r['published_assembly_changed'] and
            not r['slicing_verified'] and not r['physical_test'],'scope or axes')
    original = local['exact']['palm panel and frame']['overlap_mm3']
    require(abs(original-r['baseline_overlap_mm3'])<1e-7 and original>0 and r['relieved_overlap_mm3']==0
            and r['cove_gap_mm']>=r['target_clearance_mm']-1e-6 and
            min(r['lip_overlap_at_0p5_mm_drop_mm3'])>1 and len(r['cuffs'])==2 and
            all(t['tool_hit_mm3']==t['screw_hit_mm3']==0 for t in r['cuffs'].values()),'panel relief')
    require(job['neutral_obstacles']==439 and len(job['path_offsets_mm'])==25 and
            job['path_offsets_mm'][0]==[0,r['slide_mm'],-8] and job['path_offsets_mm'][-1]==[0,0,0]
            and not any(job['other_driver_box_candidates'].values())
            and min(job['wrong_way_control_mm3'])>1,'insertion path')
    for name,row in job['near'].items():
        if 'translation_lower_mm' in row:
            require(row['translation_lower_mm']>0,name+' unresolved translation')
    # Both ends can be clear while the middle collides. Also check subdivision with a small positive gap.
    path = np.array([[0.,0.,0.],[1.,0.,0.]])
    for offset in (0.,.0625):
        def gap(t):
            return max(0.,abs(t[0]-.5)-.1)+offset
        lower,count = bound(path,list(map(gap,path)),gap)
        require(count and (lower>0)==(offset>0) and lower<=offset,'translation bound control')


def check(proof,panel=None):
    p,j = [read(proof/(n+'.json')) for n in ('placement','projects')]
    require(p['plate']['artifacts_sha256']['manifest.json']==j['plate_manifest_sha256']==PLATE and
            p['bare']['artifacts_sha256']['manifest.json']==BARE and p['profile_sha256']==ACTIVE and
            p['skeleton_sha256']==SKELETON and p['wiring_stamp']==BANK and p['contacts_sha256']==CONTACTS
            and p['waypoints_sha256']==WAYPOINTS and not p['production_release'] and not p['physical_test']
            and not p['motion_pins_used'],'input or scope')
    require(len(j['parts'])==27 and len(j['files_sha256'])==13 and len(j['alternate_meshes'])==8 and
            set(j['local_mesh_differences'])==THUMB and set(p['cast_cups'])==
            {f'plate_{d}_dip_cup' for d in P.FINGERS} and set(p['changed'])==j['parts'].keys()|REPLACED
            and p['additions'].keys()==j['parts'].keys()|set(p['cast_cups']),'inventory')
    require(len(j['reviewed_holds'])==2 and {j['files_sha256'][f]:
        {n for n,r in j['parts'].items() if r['file']==f} for f in j['reviewed_holds']}==HELD,'held projects')
    for n,r in j['parts'].items():
        R = np.array(r['source_to_bed'])[:3,:3]
        require(np.allclose(R.T@R,np.eye(3),rtol=0,atol=1e-8) and np.linalg.det(R)>0 and
                p['additions'][n]==dict(link=r['link'],mesh_sha256=r['local_sha256']) and
                np.allclose(P.frames()[r['link']],p['frames'][r['link']],rtol=0,atol=1e-10),n+' placement')
        if r['same_connectivity']:
            require(r['source_faces']==r['project_faces'] and r['max_vertex_to_nearest_mm']<2e-5,n)
        else:
            require(r['common_landmarks']>=4 and n in j['alternate_meshes'] and
                    all(r[k]['samples']>0 and np.isfinite(r[k]['maximum_mm'])
                        for k in ('local_to_project','project_to_local')),n)
    for reflected_or_scaled in (-1,2):
        try:
            transform(Element('item',transform=f'{reflected_or_scaled} 0 0 0 1 0 0 0 1 0 0 0'))
        except ValueError:
            continue
        raise ValueError('invalid project transform accepted')
    names = (set(P.CONFIG['poses'])-{'pinch'})|{'neutral','round_ok'}
    primary,alternate = [read(proof/(k+'.json')) for k in ('production','projects_fit')]
    check_screen(primary,names,13237,19)
    check_screen(alternate,names,3508,10)
    require(alternate['anchors']['touching']==[['plate_thumb_ip_nail','plate_thumb_ip_shell']],
            'unexpected fixed touch')
    for field in HELD.values():
        for n in field:
            a,b = [r['anchors']['nearest'][n] for r in (primary,alternate)]
            require(a['part']==b['part'] and min(a['mm'],b['mm'])>0 and
                    abs(a['mm']-b['mm'])<j['landmark_match_mm'],n+' seat')
    contact = primary['poses']['pinch_index']['bare_pad_to_cup_mm']
    require(contact!=primary['poses']['round_ok']['bare_pad_to_cup_mm'],'inspection alias')
    local = read(proof/'local.json')
    require(local['plate_manifest_sha256']==PLATE and set(local['parts'])==CHECK|REPLACED,'local scope')
    for n,r in local['parts'].items():
        require(r['source_sha256']==r['production_sha256'] and
                r['coincident_vertices'] and r['triangles']==r['production_triangles'] and
                abs(r['volume_delta_mm3'])<1e-5 and np.isfinite(r['sampled_sag_mm']),n+' regeneration')
    exact = local['exact']
    require(exact['nail and cap']['solids']==2 and exact['nail and cap']['overlap_mm3']>0
            and exact['palm panel and frame']['overlap_mm3']>0 and
            all(exact[n+' and shield']['overlap_mm3']==0 for n in REPLACED),'fixed seat decisions')
    # Apply the existing motion_audit.pin sampling margin to the measured back.
    # This verifies the reported samples only. The interval screen used the default.
    back = 'plate_thumb_mcp_back'
    changed = {n:round(r['sampled_sag_mm']*1.1,4) for n,r in local['parts'].items()
               if r['sampled_sag_mm']*1.1>p['default_mesh_mm']}
    require(set(changed)=={back},'review mesh deviations')
    extra = changed[back]-p['default_mesh_mm']
    for report in (primary,alternate):
        for sample in report['poses'].values():
            row = sample['near'].get(back)
            require(row is None or row['reserve_mm']>extra,'back station with measured allowance')
        hinge = report['hinges']['thumb_mcp']['tight']['hinge']
        require(set(hinge['pair'])=={back,'thumb_cmc_yoke'} and
                hinge['gap_mm']>changed[back]+p['default_mesh_mm']+p['need_mm']['hinge'],'back hinge')
    seats = read(proof/'contacts.json')['plate_mesh']
    require([r['pair'] for r in seats]==primary['anchors']['touching'],'fixed contacts')
    if panel is not None:
        check_panel(proof,panel,local)
    print('Coverage, rigid registration, negative controls and all selected moving pairs verified.')


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('proof',type=Path)
    ap.add_argument('--panel',type=Path,help='Also verify the optional, separate panel and installation')
    check(**vars(ap.parse_args()))
