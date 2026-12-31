"""Verify actual JS-decoded positions and transforms against the pinned production STLs."""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import working as X
from r120l8 import require

NODE = r"""
const fs = require('node:fs'), vm = require('node:vm'), zlib = require('node:zlib'), crypto = require('node:crypto')
const {meshes,chunk} = JSON.parse(fs.readFileSync(0, 'utf8'))
const ctx = {console, document:{getElementById:()=>({textContent:'{}'})}}
ctx.window = ctx.self = ctx.globalThis = ctx
vm.createContext(ctx)
vm.runInContext(fs.readFileSync('vendor/three.min.js', 'utf8'),ctx)
vm.runInContext(fs.readFileSync('src/working/mesh.js','utf8'),ctx)
const data = zlib.inflateSync(Buffer.from(chunk,'base64'))
const rows = []
let offset = 0
for (const m of meshes) {
  if (m.at !== offset) throw Error('incorrect payload offset')
  const g = ctx.decodeMesh(m,data)
  const pos = g.getAttribute('position').array
  const n = g.getAttribute('normal').array
  const faces = g.index.array
  if(!n.every(Number.isFinite) || !pos.every(Number.isFinite)) throw Error('nonfinite mesh data')
  const xyz = new Float32Array(3*faces.length)
  for(let i=0;i<faces.length;i++)for(let k=0;k<3;k++)xyz[i*3+k]=pos[3*faces[i]+k]
  const sha = crypto.createHash('sha256').update(Buffer.from(xyz.buffer)).digest('hex')
  if(sha!==m.corners_sha256) throw Error('changed triangle corners')
  rows.push({sha,triangles:faces.length/3})
  offset += m.size
}
if(offset !== data.length)throw Error('trailing data')
process.stdout.write(JSON.stringify(rows))
"""


def verify(rows, meshes, parts, chunk):
    job = subprocess.run(["node","--single-threaded","--v8-pool-size=1","-e",NODE], cwd=HERE, check=True,
        timeout=90, input=json.dumps(dict(meshes=meshes, chunk=chunk)).encode(), stdout=subprocess.PIPE)
    decoded = json.loads(job.stdout)
    require(len(decoded) == len(meshes), "unverified geometry")
    verified = {}
    cables = 0
    for item, p in zip(rows, parts, strict=True):
        require(p["l"] == item["link"] and p["n"] == item["name"], "wrong link or part order")
        if p["n"].startswith("loom_"):
            cables += 1
            require(bool(item["meta"]["crosses"]) == (p["m"] == -1), "different cable role")
            continue
        require(0 <= p["m"] < len(meshes), "no rigid geometry")
        m = decoded[p["m"]]
        raw = X.exact.read_rigid(item)
        matrix = np.eye(4) if p["t"] is None else np.asarray(p["t"]).reshape(4,4).T
        require(m["sha"] == sha256(raw.astype("<f4").tobytes()).hexdigest() and
                len(raw) == m["triangles"] and np.array_equal(matrix, item["body_from_stl"]),
                "changed mesh or placement "+p["n"])
        verified[p["n"]] = dict(stl=item["stl_sha256"], link=p["l"], transform=matrix.tolist(), **m)
    require(len(verified)+cables == len(rows) and cables == 25, "incomplete part verification")
    return dict(rigid_parts=len(verified), wire_bundles=cables, encoded_meshes=len(meshes),
                rigid_triangles=sum(m["triangles"] for m in verified.values()),
                distinct_streams=len({m["sha"] for m in verified.values()}),
                exact_stl_corner_order=True, exact_body_matrices=True, variable_geometry="25 nominal cable bundles",
                decoder_sha256=sha256((HERE/"src/working/mesh.js").read_bytes()).hexdigest(),
                decoded_rigid_sha256=sha256(X.V.inline(verified).encode()).hexdigest(),
                rigid_thumb_parts={n:v for n,v in verified.items() if n in X.audit.THUMB_PARTS})


def check_export(folder):
    """Read all production sources independently. This check never reads paths or issues clearance."""
    R = X.audit
    poses = R.endpoints()
    manifest = R.read_export(folder, R.PRODUCTION)
    R.pinned_inventory(folder, manifest)
    rows = manifest["parts"]
    require(len(rows) == 416 and sum(p["solids"] for p in rows) == 631, "wrong part or solid count")
    require(R.shapes.stamp() == R.simulate.stamp() == R.STAMP, "unregistered wire solve")
    source = dict(**R.PRODUCTION, roll_deg=-120, lift_deg=8, wires=R.STAMP, bank=R.WIRES["slim/wiring/shapes.npz"],
                  profile=R.PROFILE, skeleton=R.SKELETON, visual=R.VISUAL, guard_sha256=R.GUARD, motor_approval=False,
                  physical_release=False, load_qualified=False, strict_pad_qualified=False, playback=False)
    for label, wanted in R.ASSEMBLIES.items():
        path = folder/("assembly."+label)
        require(path.is_file() and not path.is_symlink(), "missing assembly "+label)
        digest = sha256()
        with path.open("rb") as stream:
            for block in iter(lambda:stream.read(1024*1024), b""):
                digest.update(block)
        require(digest.hexdigest() == wanted, "changed assembly "+label)
        source[label+"_sha256"] = wanted
    source.update(R.pair_index(rows))
    require(source["counts"] == dict(parts=416, bodies=112, looms=25, flexible=15, multi=5010, hinges=20,
                                    hinge_pairs=820, factory_exemptions=50), "unexpected collision schedule")
    scene = [[p["name"],p["link"],p["stl_sha256"],np.round(p["world_from_stl"],9).tolist()]
             for p in rows] + [source["bank"]]
    source["scene"] = R.G._sha([R.SKELETON,scene])
    require(source["scene"] == R.SCENE, "incorrect parent scene")
    motion = dict(schema="hand20.r120l8.paths.v1", paths=[], samples=[], summary=dict(total=0,staged_pass=0,direct_fail=None))
    spec,chunks = X.pack(manifest, poses, motion, source)
    checked = verify(rows, spec["meshes"], spec["parts"], chunks["mechanism"])
    require(checked["rigid_parts"] == 391 and checked["wire_bundles"] == 25 and
            checked["rigid_triangles"] == 1050628 and checked["distinct_streams"] == 307,
            "wrong geometry totals")
    checked.update(schema="hand20.viewer.production_meshes.v1", source=source, poses=list(poses), solids=631,
                   coverage="416 part neutral export. Checks geometry only. No motion approval.")
    return checked


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", type=Path)
    args = parser.parse_args()
    print(json.dumps(check_export(args.export), indent=2))


if __name__ == "__main__":
    main()
