"""Only R120 L8 owns placement. The Plate archive supplies local parts."""
from pathlib import Path
import hashlib
import json

from slim import profile as P

REFERENCE = 'e2617170ce5ed310caf93b4e93b0d004529de5ea123a38cace0368162c9bf458'
PLATE = 'a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f'
BARE = '39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816'
STEP = '0febdece51c3c6b12e24ea10410f43aae3e6113ed990a2c5782cf61840da1f55'
ACTIVE = '065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5'
SKELETON = 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'
PROFILE = ACTIVE
REPLACED = {f'palm_guard_{i}_screw' for i in range(1,5)}
THUMB = {'plate_thumb_'+n for n in ('mcp_clamp','mcp_back','ip_shell','ip_nail')}
CHECK = THUMB | {'plate_little_mcp_clamp','plate_palm','plate_shield','plate_palm_grip'}
PINS = {
    'slim/profile.py':'85401675aad6b11430091d92f962a61e7e2d0baa33983d4d9cdffbec99c4dad1',
    'slim/thumb.py':'c62b3e0c058dc9abf371126fabf0ef564e41d4e6a8c562e538b28abfc81c8817',
    'slim/architecture/profile.json':PROFILE,
}
SAME = ['handcad/core.py','handcad/export_mesh.py','slim/architecture/stack.py','slim/assembly.py',
        'slim/links.py','slim/mechanical.py','slim/mechanical_digits.py','slim/mechanical_palm.py',
        'slim/mechanical_shell.py','slim/mechanical_sweep.py','slim/palm.py','slim/tipshape.py']


def require(test, label):
    if not test:
        raise ValueError(label)


def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def read(path, pin=None):
    if pin:
        require(sha(path)==pin, path.name+' changed')
    return json.loads(path.read_text())


def write(path, data):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')


def rows(manifest, count):
    r = {v['name']:v for v in manifest['parts']}
    require(len(r)==len(manifest['parts'])==count, 'part inventory')
    return r


def published(directory):
    manifest = read(directory/'manifest.json',PLATE)
    src = Path(P.__file__).resolve().parents[1]
    pins = {**PINS, **{k:manifest['sources_sha256'][k] for k in SAME}}
    for key, expected in pins.items():
        require(sha(src/key)==expected,'unexpected source '+key)
    return rows(manifest,443), pins
