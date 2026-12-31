"""Reproduce the R120 L8 prefeed dimensions from a neutral 412 and prior local gauges.

Read-only. Uses only Python and NumPy. Outputs measurements and conditional
examples, never motor approval. No unsized OEM plug is inserted into the model.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from math import hypot, radians, sin, cos
from pathlib import Path

import numpy as np

INPUTS = {
    'manifest.json': '39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816',
    'metal.json': 'f7f21d41c693ad908a0d5e9f26c94d35646e577dbb293968c52f1d06dda90eb0',
    'lanes.json': '91f3d42d59e53f46a3daf452aedff4f02566bc15a82626acbbf47494150f4845',
}
SKELETON = 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'


def need(test, reason):
    if not test:
        raise ValueError(reason)


def read(path):
    data = path.read_bytes()
    need(sha256(data).hexdigest() == INPUTS[path.name], path.name)
    return json.loads(data)


def radial_minimum(tris):
    """Minimum distance to X via projected triangle interiors and closed edges."""
    a = tris[:,:,1:]
    b = np.roll(a,-1,axis=1)
    cross = a[:,:,0]*b[:,:,1]-a[:,:,1]*b[:,:,0]
    need(not np.any((cross.min(1)>0)|(cross.max(1)<0)), 'triangle crosses X')
    d = b-a
    dd = (d*d).sum(2)
    t = np.clip(-(a*d).sum(2) / np.where(dd>0,dd,1.),0.,1.)
    return float(np.min(np.linalg.norm(a + t[:,:,None]*d,axis=2)))


def run(root, metal, lanes):
    doc, gauges, tests = read(root/'manifest.json'), read(metal), read(lanes)
    need(doc['variant']=='mechanism' and doc['pose']=='neutral' and not doc['errors']
         and not doc['diagnostic'] and doc['skeleton_sha256']==SKELETON, 'neutral 412 only')
    rows = {r['name']:r for r in doc['parts']}
    need(len(rows)==len(doc['parts'])==412, 'part count')
    need(tests['sources_sha256']['metal.json']==INPUTS['metal.json'], 'unmatched rigid gauges')
    t = np.asarray(doc['world_from_body']['thumb_mcp'])
    parent = np.asarray(doc['world_from_body']['thumb_cmc'])
    m = np.linalg.inv(parent)@t
    need(np.allclose(m, gauges['drive_local_target'], atol=1.e-10, rtol=0.), 'MCP seat registration')
    hashes = {}
    def mesh(name):
        row = rows[name]
        data = (root/row['stl']).read_bytes()
        hashes[name] = sha256(data).hexdigest()
        need(hashes[name]==row['stl_sha256'] and row['link']=='thumb_cmc', name)
        dtype = np.dtype([('normal','<3f4'),('xyz','<9f4'),('attr','<u2')])
        xyz = np.frombuffer(data, offset=84,dtype=dtype)['xyz'].reshape(-1,3,3).astype(float)
        need(len(xyz)==row['triangles'], 'triangle count')
        f = np.linalg.inv(t)@row['world_from_stl']
        return xyz@f[:3,:3].T + f[:3,3]
    y = mesh('thumb_cmc_yoke')
    v = y.reshape(-1,3)
    tap = mesh('tap_thumb_mcp').reshape(-1,3)
    can = mesh('drive_thumb_mcp_stator').reshape(-1,3)
    need(rows['loom_thumb_mcp']['meta']['drawn_length_mm']==[58.47,60.46,62.48,64.54], 'wrong B1-S3')
    need(rows['tap_thumb_mcp']['meta']['tap']=='T19', 'wrong tap')
    i = doc['drive_interface']
    seat = i['seat_x']
    rear = i['rear_keepout_x'][1]
    crown = seat[0]-i['head_height']
    r = np.linalg.norm(v[:,1:],axis=1)
    bore = i['bore_diameter']/2
    rim = v[abs(r-bore)<.0001,0]
    need(np.allclose([min(rim),max(rim)],seat,atol=.00001,rtol=0.), 'bore faces')
    need(np.allclose([can[:,0].min(),can[:,0].max()],[rear,9.45],atol=.00001,rtol=0.), 'fixed housing')
    need(abs(gauges['factory_prelead']['centered_empty_corridor_radius_mm']-bore)<1.e-8, 'throat')
    need(abs(gauges['seat']['yoke_volume_mm3']-rows['thumb_cmc_yoke']['volume_mm3'])<.0001, 'wrong yoke')
    stations = [a['travel_mm'] for a in gauges['drive_slide'] if a['intersection_mm3']==0]
    need(stations==list(np.arange(0.,24.5,.5)), 'slide')
    ears = {a['screw']:a for a in tests['result'] if a['screw'].startswith('thumb_mcp_ear_screw_')}
    need(len(ears)==4, 'ear station count')
    axes = []
    for num, angle in enumerate(i['stator_angles'],1):
        name = f'thumb_mcp_ear_screw_{num}'
        xyz = mesh(name).reshape(-1,3)
        centre = .5*(xyz.min(0)+xyz.max(0))
        target = .5*i['stator_pcd']*np.array([cos(radians(angle)),sin(radians(angle))])
        need(abs(xyz[:,0].min()-crown)<.00001 and np.linalg.norm(centre[1:]-target)<.005, name)
        a = ears[name]
        axes.append(dict(name=name, axis_yz_mm=target.tolist(), measured_crown_x_mm=float(xyz[:,0].min()),
                         rigid_tool_2p5_mm=a['states']['bench']['blade']['gap_mm'],
                         rigid_tool_3_mm=a['oversize_shaft_3mm_from_crown']['gap_mm']))
    margin = i['tail']['running_gap']
    park = -12.50
    tail = float(min(v[:,0]))
    need(park+margin<tail, 'parking plane intersects yoke')
    handle = crown-tests['handle_extent_from_crown_mm'][0]
    forward = handle+margin
    cases = []
    for s in [12.50,24.]:
        near = s+rear-park
        far = rear-forward
        cases.append(dict(start_mm=s, starting_rear_x_mm=s+rear, start_max_boot_to_front_seat_mm=s+rear-1.30-seat[1],
                          minimum_projected_rear_to_near_plug_mm=near, maximum_projected_rear_to_far_plug_mm=far,
                          max_plug_length_if_near_at_limit_mm=far-near))
    trial = []
    for w,h,e,mode in [(12.,8.,.25,'centred'), (12.,9.,.25,'centred'), (12.,7.,1.0,'inline')]:
        diagonal = hypot(w,h)
        rad = .5*diagonal + e
        trial.append(dict(wh_e_mm=[w,h,e],mode=mode,diagonal_mm=diagonal,radial_gap_mm=bore-rad,
                          transverse_only=diagonal<=(14.80 if mode=='centred' else 13.94) and rad<=bore-margin))
    return dict(qualification='HOLD. Nominal detached passage only. No sample, OEM geometry, load or installed route approved.',
                frame='T19 MCP stator. X toward output. Rear observer looks along +X with +Y left, +Z up.',
                inputs=INPUTS, skeleton_sha256=SKELETON, active_mesh_sha256=hashes,
                world_from_mcp=t.tolist(), cmc_from_mcp=m.tolist(), bore_faces_x_mm=seat,
                bare_yoke_rear_x_mm=tail, analytic_throat_radius_mm=bore,
                triangle_throat_radius_mm=radial_minimum(y), nominal_seated_radial_annulus_mm=bore-.5*i['motor_diameter'],
                model_tap_only=dict(x_range_mm=[float(tap[:,0].min()),float(tap[:,0].max())],
                                    r_mm=float(np.linalg.norm(tap[:,1:],axis=1).max())),
                source_slide_stations=len(stations), rigid_only_ear_gauges=axes, handle_first_x_mm=handle,
                bare_yoke_plug_park_high_x_mm=park, seated_plug_park_low_x_mm=forward,
                temporary_straight_prefeed_without_take_up=cases,
                illustrative_controls_only=trial, fixed_exit_controls_mm=dict(axial=1.30, radius=7.60, rear_from_ear=11.60),
                limits='Stage geometry assumes a seated standard head, measured shank reach and constant cable shape. Check initial feed, moving lead, true tool profile, retrieval and actual exit separately.')


if __name__ == '__main__':
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('neutral412',type=Path)
    a.add_argument('metal',type=Path)
    a.add_argument('lanes',type=Path)
    opts=a.parse_args()
    print(json.dumps(run(opts.neutral412,opts.metal,opts.lanes),allow_nan=False,indent=2))
