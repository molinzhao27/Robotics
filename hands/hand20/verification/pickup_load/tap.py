"""Contact and release at the registered active index pinch. This is the unloaded pad test."""
import mujoco as mj
import numpy as np
from scene import Scene, OUT, write, check
import trimesh
from tools.working_grip import pinch_tap as tap


def test(model):
    pads={}
    for p in model.data['parts']:
        if p['name'] in ('plate_index_dip_cup','thumb_ip_pad'):
            mesh=trimesh.load_mesh(p['stl'],force='mesh')
            mesh.apply_transform(np.asarray(p['body_from_stl']))
            pads[p['name']]=tap._make_bvh(mesh)
    rig = model.rig
    pose = 'pinch_index'
    plan = tap._compute_closure_plan(rig,pose,'index_dip',pads['plate_index_dip_cup'],pads['thumb_ip_pad'])
    row = dict(plan=plan,manifest_sha256=model.meta['manifest_sha256'],wire_stamp=model.meta['wire_stamp'],pose=pose,profile=model.meta['canonical_profile'],q=rig.pose(pose),
               note='Unloaded contact and release only. Round OK is a separate inspection endpoint.',sim={})
    out = OUT/'tap.json'
    for k,kw in [('nominal',{}),('half_step',dict(dt_s=.0005)),('open_only',{}),('limp',dict(unpowered=True))]:
        text, names = tap._build_full_cad_self_contact_xml(rig,model.inertials,model.pieces,**kw)
        check(len(set(names.values()))==361, 'tap coverage')
        m = mj.MjModel.from_xml_string(text)
        data,frames = tap._simulate_tap_case(rig,m,names,pose,plan['q_tap_deg'],
             q_release_deg_dict=plan['q_open_deg'],hold_open=k=='open_only',unpowered=k=='limp',
             record_fps=30. if k=='nominal' else None)
        if frames is not None:
            write(OUT/'tap_trace.json',frames)
        row['sim'][k] = data
        write(out,row)
        print(k,data['steady_hold_fn_N'],data['peak_intended_fn_N'],data['clean_release_ok'],
              data['forbidden_contact_count'],data['peak_torque_Nm'],flush=True)
    for k in ('nominal','half_step'):
        x=row['sim'][k]
        check(x['clean_release_ok'] and x['within_2N_target'] and x['steady_hold_fn_N'] > 0.02
            and not x['forbidden_contact_count'] and not x['torque_sat_s'] and x['thumb_cmc_reserve_ok']
            and x['curl_stats']['curl_rule_2_2mm_ok'],k+' failed')
    for k in ('open_only','limp'):
        check(row['sim'][k]['steady_hold_fn_N']<=1e-4,k+' unexplained force')


if __name__=='__main__':
    test(Scene())
