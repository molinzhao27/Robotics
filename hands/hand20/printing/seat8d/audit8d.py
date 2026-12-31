"""Run one bounded, offline stage of the independent 8d seat check."""
from __future__ import annotations

import argparse
import hashlib
import importlib
import json
from pathlib import Path
import sys

if __name__=="__main__":
    here=Path(__file__).resolve().parent
    sys.path.insert(0,str(here))
    if (here.parents[1]/"slim/profile.py").is_file():
        sys.path.insert(1,str(here.parents[1]))

import cadquery as cq
import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from slim import profile as P

NAIL = 'plate_thumb_ip_nail'
CAP = 'plate_thumb_ip_shell'
PAIR = (NAIL, CAP)
SKELETON = 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'
STAMP = '0ba8aacb2a20a409'
PINS = json.loads(Path(__file__).with_name('pins.json').read_text())


def check(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def read(path):
    return json.loads(path.read_text())


def write(path, obj):
    path.parent.mkdir(exist_ok=True, parents=True)
    path.write_text(json.dumps(obj, indent=2, allow_nan=False, sort_keys=True,
                               default=lambda x: x.tolist())+'\n')


def box(shape):
    """Tight underlying geometry, no triangulation or tolerance enlargement."""
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, b, False, False)
    return np.asarray(b.Get()).reshape(2, 3)


def one(s, label):
    check(s.isValid() and len(s.Solids()) == 1 and s.Solids()[0].Volume(1e-6) > 0, label)
    return s.Solids()[0]


def material(s):
    check(s.isValid(), 'invalid boolean')
    regions = [{'mm3': a.Volume(1e-6), 'box_mm': box(a)} for a in s.Solids()]
    regions.sort(key=lambda r: r['box_mm'][0, 0])
    return dict(solids=len(regions), mm3=sum(r['mm3'] for r in regions), regions=regions)


def info(s):
    out = material(s)
    out.update(extents_mm=box(s), faces=len(s.Faces()), edges=len(s.Edges()))
    return out


def closest(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped, 1e-7)
    check(d.IsDone() and d.NbSolution() > 0, 'OCCT distance')
    return dict(mm=d.Value(), a_mm=list(d.PointOnShape1(1).Coord()),
                b_mm=list(d.PointOnShape2(1).Coord()))


def gap(a, b):
    ix = material(a.intersect(b))
    check(ix['solids'] == 0, ('solid interference', ix))
    d = closest(a, b)
    check(d['mm'] > 0, ('zero gap', d))
    return dict(common=ix, closest=d)


# The original trial was made on a different source snapshot. Only these exact stock
# inventory/allowlist pairs are recognized. Neither pair signs the revised cap.
FROZEN_REVISION = '2ea33e2619b7d2ff340abb14a1233abcb64d5e72'
ARCHIVED = ('004b0e016a6a6e18c118786a10047536f1fce2eda4a713e9fe88c1409be9e0f9',
            '096db3197b76292596b79be9c4e87d98273137319b5a8eeb5d8df8f0ccc2f055')
ACTIVE = ('70651fc6d7816723a3a92538cdae4f7d8f4bb44651e0ae6941eda622ed2d14db',
          'fe3359d2205c80b3e2556978fe1a6f6bceed13c7149ad5b3464f218adfc34f06')
STOCK_READBACK = '69ebd77334db407f01abebee97337b0f1f5a95af2c0c32a77e7e36dc5d70b54f'
FROZEN_REPORT = '4f0ba88f84cde45250b542c8023a28d8d03e6c3ffaad20ff3415052ae37eedb0'
FROZEN_PINS = '14f4effaae373938a14b82a36c3f9fbfc4df4f4ff6b5a3b8bbc4b370ef9c920f'
ROOT = Path(P.__file__).resolve().parents[1]
IN_TREE = {'guard':'slim/architecture/motion_guard.py', 'program':'slim/reach/results/waypoints.json',
           'contacts':'slim/reach/results/contacts.json', 'round_ok':'verification/working416/round_ok.json'}


def input_paths(config):
    paths = {k: (config.parent/v).resolve() for k, v in read(config).items()}
    paths['source'] = ROOT
    for key, rel in IN_TREE.items():
        paths.setdefault(key, ROOT/rel)
    return paths


def stock_context(manifest):
    """Read the unmodified guard. A matching result applies to the 443 stock meshes only."""
    from slim.architecture import motion_guard as G, motion_sources
    check(sha(Path(__file__).with_name('pins.json')) == FROZEN_PINS, 'changed 8d pins')
    check(sha(Path(G.__file__)) == PINS['guard'] and G.profile_sha() == SKELETON and
          manifest['skeleton_sha256'] == SKELETON and len(manifest['parts'])==443 and
          motion_sources.table(ROOT)==manifest['sources_sha256'], 'Plate source or guard mismatch')
    pair = sha(G.INVENTORY), sha(G.ALLOWLIST)
    check(pair in (ARCHIVED,ACTIVE), 'unknown or mixed stock inventory and allowlist')
    inv = read(G.INVENTORY)
    info = dict(inventory_sha256=pair[0], allowlist_sha256=pair[1],
                skeleton_sha256=inv['skeleton_sha256'], trial_signed=False,
                guard_sha256=PINS['guard'], motor_approval=False)
    if pair == ARCHIVED:
        try:
            G.pinned()
        except G.SceneError as e:
            check(str(e)=='inventory was pinned for another skeleton, pin and audit again'
                  and inv['skeleton_sha256']!=SKELETON, 'unexpected archived guard response')
            return dict(info, status='archived_refusal', refusal=str(e))
        raise ValueError('expected archived stock refusal')
    check(G.pinned()['parts']==G.inventory(manifest), 'stock part identity')
    listed = G.allowlist()
    check(listed['parts']==443 and len(listed['hinges'])==20 and len(listed['moves'])==44
          and all(r['state']=='clear' for r in listed['hinges'].values())
          and all(r['verdict']=='clear' for r in listed['moves'].values()), 'stock verdicts')
    return dict(info, status='stock_443_only', method_sha256=listed['method_sha256'],
                scene_sha256=listed['scene_sha256'], clear_hinges=20, clear_moves=44)


def diagnose(argv):
    """A read-only comparison. No geometry generation, motion sweep or archived tree required."""
    parser=argparse.ArgumentParser(description=diagnose.__doc__)
    parser.add_argument('plate',type=Path,help='production 443 neutral export directory')
    parser.add_argument('--trial',type=Path,help='optional frozen dry-fit package root')
    parser.add_argument('--readback',type=Path,help='optional production 443 readback JSON')
    parser.add_argument('--inputs',type=Path,help='also check all 27 original inputs from a full audit map')
    parser.add_argument('--report',type=Path,help='new JSON file, default is standard output')
    opt=parser.parse_args(argv)
    if opt.report is not None:
        check(not opt.report.exists() and not opt.report.is_symlink(), 'new report file required')
    manifest=opt.plate/'manifest.json'
    check(sha(manifest)==PINS['plate/manifest.json'],'wrong 443 manifest')
    m=read(manifest)
    state=stock_context(m)
    rows={p['name']:p for p in m['parts']}
    for k,p in rows.items():
        check(sha(opt.plate/p['stl'])==p['stl_sha256'],k+' STL')
    same={}
    for k in PAIR:
        p=rows[k]
        check(p['stl_sha256']==PINS['plate/'+p['stl']] and p['link']=='thumb_ip'
              and p['world_from_stl']==P.frames()['thumb_ip'].tolist(),k+' registration')
        same[k]=p['stl_sha256']
    source_pins={k:v for k,v in PINS.items() if k.startswith('source/')}
    for k,v in source_pins.items():
        check(sha(ROOT/k.split('/',1)[1])==v,k)
    for k in ('program','contacts'):
        check(sha(ROOT/IN_TREE[k])==PINS[k],k)
    check(read(ROOT/'slim/wiring/summary.json')['stamp']==STAMP,'wire bank')
    result=dict(scope='Read-only registration check. No geometry or movement replay.',
                plate_manifest_sha256=sha(manifest), stock=state, plate_meshes_verified=len(rows),
                geometry_source_count=len(m['sources_sha256']), original_pair_stl_sha256=same,
                wire_bank=STAMP, program=PINS['program'], contacts=PINS['contacts'],
                trial_signed=False, assembly_release=False, print_authorization=False,
                retention_qualified=False, motor_approval=False)
    if opt.readback:
        check(state['status']=='stock_443_only' and sha(opt.readback)==STOCK_READBACK,
              'wrong stock readback')
        report=read(opt.readback)
        check(report['manifest_sha256']==sha(manifest) and report['method']==state['method_sha256']
              and report['scene']==state['scene_sha256'] and report['inventory_file_sha256']==ACTIVE[0]
              and report['allowlist_file_sha256']==ACTIVE[1] and report['motor_approval'] is False
              and report['readbacks']==88 and report['waypoints_sha256']==PINS['program'],
              'readback mismatch')
        result.update(stock_readback_sha256=STOCK_READBACK,stock_ordered_readbacks=88)
    if opt.inputs:
        paths=input_paths(opt.inputs)
        check(paths['plate']==opt.plate.resolve(),'different Plate input')
        for k,v in PINS.items():
            root,_,suffix=k.partition('/')
            check(sha(paths[root]/suffix)==v,'original pin '+k)
        result['full_input_pins_verified']=len(PINS)
    if opt.trial:
        base=opt.trial/'proof'
        check(sha(base/'verify.json')==FROZEN_REPORT, 'wrong frozen report')
        v=read(base/'verify.json')
        for file,digest in v['proofs'].items():
            check(sha(base/file)==digest,'trial proof '+file)
        for file,digest in v['geometric_files'].items():
            check(sha(opt.trial/'geometry'/file)==digest,'trial artifact '+file)
        prior=read(base/'baseline.json')
        old=read(base/'preflight.json')
        check(prior['pins']==PINS and prior['source_commit']==FROZEN_REVISION and
              prior['plate_source_table']==m['sources_sha256'] and
              all(prior['parts'][k]['stl_sha256']==same[k] for k in PAIR) and
              old['archived_inventory_sha256']==ARCHIVED[0] and not old['guard_approved']
              and not v['assembly_release'] and not v['motor_approval'], 'trial provenance')
        result['frozen_trial']=dict(source_commit=FROZEN_REVISION, verified_report_sha256=FROZEN_REPORT,
            archived_inventory_sha256=ARCHIVED[0], archived_skeleton=old['archived_skeleton'],
            historical_refusal=old['observed_refusal'], unchanged_original_inputs=len(PINS),
            archive_only=True, trial_was_rerun=False)
    payload=json.dumps(result,indent=2,sort_keys=True)+'\n'
    if opt.report is None:
        print(payload,end='')
    else:
        with opt.report.open('x',encoding='utf-8') as stream:
            stream.write(payload)


class Job:
    def __init__(self, config, work, out):
        self.source = Path(P.__file__).resolve().parents[1]
        self.paths = input_paths(config)
        self.work, self.out = work, out
        self.proof, self.geo = out/'proof', out/'geometry'
        for folder in (self.work, self.proof, self.geo):
            folder.mkdir(exist_ok=True, parents=True)
        self.manifest = read(self.input('plate/manifest.json'))
        self.parts = {p['name']: p for p in self.manifest['parts']}
        self.F = P.frames()['thumb_ip']
        check(len(self.parts) == 443 and self.manifest['skeleton_sha256'] == SKELETON, 'Plate identity')
        for name in PAIR:
            row = self.parts[name]
            check(row['pose_mode'] == 'rigid' and row['body'] == row['link'] == 'thumb_ip'
                  and row['body_from_stl'] == np.eye(4).tolist()
                  and row['world_from_stl'] == self.F.tolist(), 'thumb_ip registration')

    def path(self, key):
        root, _, suffix = key.partition('/')
        return self.paths[root]/suffix

    def input(self, key):
        path = self.path(key)
        check(sha(path) == PINS[key], 'unrecognized input '+key)
        return path

    def stl(self, name):
        row = self.parts[name]
        path = self.path('plate/'+row['stl'])
        check(sha(path) == row['stl_sha256'], name+' mesh mismatch')
        return path

    def native(self, name):
        path = self.input('native/'+name+'.brep')
        return one(cq.Shape.importBrep(str(path)), name)

    def candidate(self):
        path = self.geo/'cap_local.brep'
        check(sha(path) == read(self.proof/'seat.json')['files']['cap_local.brep'], 'candidate hash')
        return one(cq.Shape.importBrep(str(path)), 'corrected TPU cap')

    def save(self, key, data):
        write(self.proof/(key+'.json'), data)


if __name__ == '__main__':
    if len(sys.argv)>1 and sys.argv[1]=="diagnose":
        diagnose(sys.argv[2:])
        raise SystemExit(0)
    parser = argparse.ArgumentParser(description=__doc__, epilog="For the stock comparison run audit8d.py diagnose --help.")
    parser.add_argument('stage', choices=['baseline', 'exchange', 'seat', 'access', 'localfit',
                                          'meshes', 'motion', 'sections', 'sheet8d', 'verify'])
    parser.add_argument('--pose', default='register')
    parser.add_argument('config', type=Path)
    parser.add_argument('work', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    for directory in (args.work,args.output):
        previous=directory/"proof"/"verify.json"
        check(not previous.exists() or sha(previous)!=FROZEN_REPORT,"frozen trial must remain read-only")
    job = Job(args.config, args.work, args.output)
    job.pose = args.pose
    importlib.import_module(args.stage).run(job)
