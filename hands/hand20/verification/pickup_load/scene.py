"""Fail closed on any mismatch in the frozen hand, wire bank, 416 export or parent proofs."""
from __future__ import annotations
from hashlib import sha256
import json
import os
from pathlib import Path
import resource

import mujoco as mj
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G
from slim.simulation import inertia, replay, rig as rigs
from slim.wiring import shapes, simulate
from tools.working_grip.manifest import load_verified_working_416

SOURCE = Path(os.environ['R120_SOURCE']).resolve()
OUT = Path(os.environ['R120_OUT']).resolve()
GID = '05953e067ed0c01603e18401624ce82c737734d52a6dfa555577b779a32854e1'
BANK = '0ba8aacb2a20a409'
BARE = '39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816'
SKELETON = 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'
CANONICAL = {
    'slim/architecture/motion_guard.py':'0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9',
    'slim/reach/results/waypoints.json':'336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8',
    'slim/reach/results/contacts.json':'74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f',
    'slim/architecture/profile.json':'065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5',
    'slim/profile.py':'85401675aad6b11430091d92f962a61e7e2d0baa33983d4d9cdffbec99c4dad1',
    'slim/thumb.py':'c62b3e0c058dc9abf371126fabf0ef564e41d4e6a8c562e538b28abfc81c8817',
    'slim/wiring/routes.py':'cc4f42150e9b3781f9f9a56898d430cd09ea8ae516b93cc598b04eaae03606db',
    'slim/wiring/shapes.npz':'786f0674f5a422d8605882424c5459882338129426352686a28be55ea823e2e5',
    'slim/wiring/summary.json':'5d5bf0a7983a2b768193e43ca7cdfaa7afe4363f952027fcf12952a37cc46618',
}


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def doc(p):
    return json.loads(Path(p).read_text(encoding='utf8'))


def digest(p):
    h = sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def write(p, x):
    p.parent.mkdir(exist_ok=True, parents=True)
    tmp = p.with_suffix(f'.{os.getpid()}.tmp')
    tmp.write_text(json.dumps(x, indent=2, allow_nan=False, default=lambda a:a.tolist())+'\n')
    tmp.replace(p)


def rss():
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss


def frozen():
    rig=rigs.load('slim')
    check(Path(P.__file__).resolve()==SOURCE/'slim/profile.py','profile import')
    for path,h in CANONICAL.items():
        check(digest(SOURCE/path)==h,path)
    bank=doc(SOURCE/'slim/wiring/summary.json')
    w=doc(SOURCE/'slim/reach/results/waypoints.json')
    c=doc(SOURCE/'slim/reach/results/contacts.json')
    for k in ('pinch_index','pinch_middle','pinch_ring','pinch_little'):
        a=P.pose(k)
        check(list(P.JOINTS)==w['joints'] and [a[j] for j in P.JOINTS]==w['endpoints'][k.replace('pinch_', 'contact_')],k+' waypoints')
        check([a[j] for j in P.JOINTS]==[v for d in P.DIGITS for v in c['poses'][k][d]],k+' contacts')
    check(P.pose('pinch')==P.pose('pinch_index'),'active pinch')
    check(G.profile_sha()==bank['sources']['skeleton_sha256']==SKELETON,'skeleton')
    check(simulate.stamp()==bank['stamp']==BANK and len(shapes.world())==25,'wire model')
    check(rig.geometry_id()==GID,'geometry')
    check(rigs.DRIVE['rated_torque_Nm']==.35 and rigs.DRIVE['max_torque_Nm']==.9,'actuator evidence')
    check(rigs.SERVO['torque_cap_Nm']==.21 and rigs.CONTACT['sliding_friction']==.25,'simulation assumptions')
    check(not any(len(lanes)!=4 for lanes in shapes.world().values()),'four lanes per span')
    meta=dict(source_sha256=CANONICAL,canonical_profile=SKELETON,geometry_id=GID,wire_stamp=BANK,
              active_pinch_index_deg=P.pose('pinch_index'),joints=P.JOINTS,
              assumptions=dict(servo=rigs.SERVO,contact=rigs.CONTACT,drive={k:rigs.DRIVE[k] for k in
                   ('rated_torque_Nm','max_torque_Nm','rated_speed_rpm','status')}),
              solver=bank['solver'],mujoco=mj.__version__,numpy=np.__version__)
    write(OUT/'frozen.json',meta)
    return rig,meta


def inputs():
    path=Path(os.environ.get('R120_PINS',Path(__file__).with_name('inputs.json')))
    pins=doc(path)
    check(pins['bare']==BARE,'bare 412 fingerprint')
    check(pins['wire_stamp']==BANK and pins['skeleton']==SKELETON,'input pins')
    roots={k:Path(os.environ['R120_'+k.upper()]).resolve() for k in ('working','bare','plate')}
    for name,root in roots.items():
        check(digest(root/'manifest.json')==pins[name],name+' manifest')
    for key,expected in pins['files'].items():
        part,filename=key.split('/')
        check(digest(roots[part]/filename)==expected,key)
    return roots,pins


class Scene:
    def __init__(self):
        self.rig,meta=frozen()
        roots,pins=inputs()
        self.data,self.pieces,cov,proof=load_verified_working_416(self.rig,roots['working']/'manifest.json',
            expected_manifest_sha256=pins['working'],expected_skeleton_sha256=SKELETON,expected_wire_stamp=BANK,
            bare_parent=roots['bare'],bare_sha256=pins['bare'],plate_parent=roots['plate'],plate_sha256=pins['plate'])
        check(len(self.data['parts'])==416 and cov['covered_solid_part_count']==361
              and cov['omitted_reference_count']==55 and not cov['missing_solid_parts'],'coverage')
        self.inertials=inertia.resolve(self.rig,self.data)
        self.cad=replay.contacts(self.rig,self.pieces)
        self.meta=dict(**meta,manifest_sha256=pins['working'],parents=proof['parents'],
              meshes_verified=416,contact_solids=361,reference_count=55,slabs=len(self.pieces),
              inertia=self.inertials['info'],proof=proof['proof'])
        check(proof['proof']['identical_to_bare']==412 and proof['proof']['identical_to_plate']==4,'parent identity')
        check(self.meta['parents']['bare_manifest_sha256']==BARE and
              self.meta['parents']['plate_manifest_sha256']==pins['plate'],'parent hashes')
        write(OUT/'model.json',self.meta)
        write(OUT/'inputs.json',pins)
        print('R120 L8',pins['working'],len(self.pieces),'slabs, peak RSS KiB',rss(),flush=True)

    def full(self):
        from references import make_refs
        self.refs=make_refs(self.data)
        print('FCL ready, peak RSS KiB',rss(),flush=True)

    def ctx(self,tr):
        from slim.simulation.search.geometry import object_fcl
        return (*self.refs,object_fcl(tr),float(np.linalg.norm(tr.size_mm)))


if __name__=='__main__':
    import sys
    if sys.argv[1:]==['--source-only']:
        frozen()
        print('Frozen R120 source and bank verified. No export tested.')
    elif sys.argv[1:]:
        raise SystemExit('scene.py [--source-only]')
    else:
        Scene()
