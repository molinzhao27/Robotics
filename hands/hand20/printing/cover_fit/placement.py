"""Verify both current production exports and attach local Plate parts to the active R120 L8 frames."""
import numpy as np
from slim.architecture import motion_guard as G, motion_sources
from slim.wiring import shapes, simulate

from evidence import ACTIVE, BARE, P, PLATE, REPLACED, SKELETON, STEP, read, require, rows, sha

BANK = '0ba8aacb2a20a409'
REGISTER = 'd459883dee7a8f7fd82655151aed9b6d3086a0cd737e59e3b924d80486f99f54'
WAYPOINTS = '336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8'
CONTACTS = '74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f'
SUMMARY = '5d5bf0a7983a2b768193e43ca7cdfaa7afe4363f952027fcf12952a37cc46618'
PROOFS = {
    'bare':'ff53f64619085c222e1b18bcce355165ce6c2fdbee3059e17eef21f5e73977cb',
    'plate':'f9196c0030f34f56fba17befc70e16cebd36c4f05347dadc773f467d29f86430',
}


def angles(waypoints, contacts, register):
    schedule = read(waypoints,WAYPOINTS)
    touch = read(contacts,CONTACTS)
    viewer = read(register,REGISTER)
    require(schedule['joints']==list(P.JOINTS) and schedule['geometry_key']==touch['geometry']
            and schedule['units']=='degrees' and viewer['profile_sha256']==ACTIVE
            and viewer['primary_skeleton_sha256']==SKELETON and viewer['selected_step_sha256']==STEP,
            'pose register')

    def pose(v):
        return P.pose(dict(zip(P.JOINTS,v,strict=True)),check_limits=True)

    def flatten(q):
        return [x for d in P.DIGITS for x in q[d]]

    source = P.CONFIG['poses']
    require(all(touch['poses'][n]==source[n] for n in touch['poses']) and
            source['hero']==touch['hero'] and source['pinch']==source['pinch_index'],'contact aliases')
    poses = dict(neutral=P.pose(),**{k:pose(flatten(v)) for k,v in source.items() if k!='pinch'})
    poses['round_ok'] = P.pose(viewer['joint_degrees'],check_limits=True)
    require(poses['round_ok']!=poses['pinch_index'] and poses['open']==viewer['open_degrees'],
            'inspection pose')
    targets = {'contact_'+d:'pinch_'+d for d in P.FINGERS}
    targets.update(fist='fist',hero='hero')
    paths = {}
    for row in schedule['paths']:
        start,end = row['id'].split('>')
        if start!='open' or row['fan']!='slim' or end not in targets:
            continue
        samples = row['waypoints']
        q = [pose(p['q_deg']) for p in samples]
        require(q[0]==poses['open'] and q[-1]==poses[targets[end]],row['id'])
        if end.startswith('contact_'):
            for station,group in zip(samples[1:-1],('pregrasp','near'),strict=True):
                require(station['q_deg']==flatten(touch[group][targets[end]]),station['name'])
        paths[row['id']] = q
    require(len(poses)==12 and len(paths)==6,'coverage')
    return poses,paths


def components(bare,plate):
    left = read(bare/'manifest.json',BARE)
    right = read(plate/'manifest.json',PLATE)
    ldoc = read(bare.parent/'proof/final412_259_proof.json',PROOFS['bare'])
    rdoc = read(plate.parent/'proof/neutral_proof.json',PROOFS['plate'])
    wire = read(simulate.SUMMARY,SUMMARY)
    require(simulate.stamp()==wire['stamp']==ldoc['wiring_stamp']==rdoc['wiring_stamp']==BANK
            and G.profile_sha()==wire['sources']['skeleton_sha256']==SKELETON
            and wire['sources']['profile_sha256']==rdoc['profile_sha256']==ACTIVE
            and wire['sources']==simulate.sources() and wire['solver']==simulate.solver_meta(),
            'production profile or wires')
    require(not motion_sources.changed(right['sources_sha256']),'export source mismatch')
    F = P.frames()
    report = {}
    for name,path,m,pins,count,var,solids in (
            ('bare',bare,left,ldoc['exports']['neutral']['sha256'],412,'mechanism',627),
            ('plate',plate,right,rdoc['artifacts_sha256'],443,'mechanical',658)):
        require(m['variant']==var and m['units']=='mm' and m['module']=='all' and not m['errors']
                and not m['diagnostic'] and m['pose']=='neutral' and m['joint_degrees']==P.pose()
                and m['joint_limits_degrees']=={j.name:list(j.limits) for j in P.joints()}
                and m['skeleton_sha256']==SKELETON and m['step_readback']['solids']==solids,
                name+' metadata')
        require(F.keys()==m['world_from_body'].keys() and len(F)==21 and all(
            np.allclose(f,m['world_from_body'][n],rtol=0,atol=1e-10) for n,f in F.items()),name+' frames')
        for file,stamp in pins.items():
            require(sha(path/file)==stamp,name+' '+file)
        for n,p in rows(m,count).items():
            require(p['link']==p['body'] and p['body_from_stl']==np.eye(4).tolist() and
                    np.allclose(p['world_from_stl'],F[p['link']],rtol=0,atol=1e-10),n+' frame')
            if name=='bare':
                require(sha(path/p['stl'])==p['stl_sha256'],n+' bare mesh')
        report[name] = dict(parts=count,solids=solids,artifacts_sha256=pins)
    basic, full = rows(left,412),rows(right,443)
    covers = full.keys()-basic.keys()
    changed = {n for n in basic if basic[n]['stl_sha256']!=full[n]['stl_sha256']}
    require(len(covers)==31 and changed==REPLACED and covers=={n for n in full if n.startswith('plate_')},
            '412 to 443 delta')
    for n in changed:
        require(basic[n]['sku']=='ISO 14581 M2x6' and full[n]['sku']=='ISO 14581 M2x8'
                and basic[n]['link']==full[n]['link']=='palm',n)
    cups = {n for n in covers if full[n]['process']=='cast'}
    require(cups=={f'plate_{d}_dip_cup' for d in P.FINGERS} and
            all(full[n]['printable']==(n not in cups) for n in covers),'four cast cups')
    report.update(skeleton_sha256=SKELETON,profile_sha256=ACTIVE,wiring_stamp=BANK,
                  bank_sha256=sha(simulate.SHAPES),wire_summary_sha256=SUMMARY,proof_sha256=PROOFS,
                  register_sha256=REGISTER,waypoints_sha256=WAYPOINTS,contacts_sha256=CONTACTS,
                  cast_cups=sorted(cups),replace_with_m2x8=sorted(changed),
                  frames={k:F[k].tolist() for k in sorted({full[n]['link'] for n in covers})},
                  additions={n:dict(link=full[n]['link'],mesh_sha256=full[n]['stl_sha256'])
                             for n in sorted(covers)})
    return {n:(plate/p['stl'],p) for n,p in sorted(full.items())},(covers-cups)|changed, report
