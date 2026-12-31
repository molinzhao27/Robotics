"""Compare the actual offline viewer with working_program.reader.transforms, without playing routes.

A numeric display regression is independent of route permissions. Call from an integrated hand20
tree containing the program reader, production wire bank and the full-precision joint profiles.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from verify_wires import P, G, shapes, working, endpoints, native_table, require, distance
from tools.working_program import reader
from slim.reach import paths

NODE = r"""
const fs = require('node:fs'), vm = require('node:vm'), zlib = require('node:zlib')
const {SPEC, raw, poses} = JSON.parse(fs.readFileSync(0, 'utf8'))
const context = {SPEC, poses, data: zlib.inflateSync(Buffer.from(raw, 'base64')), console}
context.window = context.self = context.globalThis = context
vm.createContext(context)
const code = s => fs.readFileSync(s,'utf8')
vm.runInContext(code('vendor/three.min.js'), context)
const setup = 'const {Matrix4, Vector3} = THREE\nfunction studioMaterial() {return new THREE.MeshStandardMaterial()}\n'
const check = [
  'const parts = SPEC.wireRig.bundles.map((b,i)=>({lr:i, base:new THREE.Color(0x223438)}))',
  'const rig = createWireRig(SPEC.wireRig, data, parts, null)',
  'const base = solve(poses.neutral), out = {}',
  'for(const [name,q] of Object.entries(poses)){',
  '  if (!rig.update(q)) throw Error("unavailable pose")',
  '  const F = solve(q), D = {}, a = new Matrix4()',
  '  for(const [n,m] of Object.entries(F)) D[n]=a.copy(base[n]).invert().premultiply(m).toArray()',
  '  const control = rig.worldCenterlines(q), ref = rig.worldCenterlines(q,"program"), gpu = rig.worldCenterlines(q,true)',
  '  if(!rig.update(q) || !rig.allValid) throw Error("cable refresh failed")',
  '  const pos = rig.batch.geometry.attributes.position.array, v = new Vector3(), w = new Vector3(), center = new Vector3()',
  '  let err = 0',
  '  for (const r of rig.ranges) {',
  '    const b=r.bundle, j=jointByName[b.joint], T=a.multiplyMatrices(F[j.parent],j.D)',
  '    for(let c=0;c<WIRE_COUNT;c++) for(let i=0;i<WIRE_RINGS;i++){',
  '      const first=3*(r.range.vertexStart+c*WIRE_VERTS_PER_COND+i*WIRE_SIDES)',
  '      v.fromArray(pos,first).add(w.fromArray(pos,first+3*WIRE_SIDES/2)).multiplyScalar(.5).applyMatrix4(T)',
  '      err = Math.max(err, v.distanceTo(center.fromArray(gpu[b.name][c][i])))',
  '    }',
  '  }',
  '  out[name]={control,ref,gpu,D,err}',
  '}',
  'out'
].join('\n')
const out = vm.runInContext([setup,code('src/hand.js'),code('src/working/wires.js'),check].join('\n'),context)
process.stdout.write(JSON.stringify(out))
"""


def check():
    table = native_table()
    poses = endpoints()
    program = working.audit.receipt(working.audit.CHECKS/"program256.json", working.audit.PROGRAM)
    package = working.audit.receipt(working.audit.CHECKS/"release.json", working.audit.PROGRAM_RELEASE)
    working.audit.file_bytes(Path(reader.__file__),package["software"]["reader.py"])
    for n in ("ready_ok","fold","fold+fan"):
        poses[n] = program["positions"][n]
    require(all(poses["ready_ok"][n] == poses["round_ok"][n] for n in P.JOINTS[16:]),
            "different thumb staging")
    # Interior samples check the reader at noninteger angles, without asserting any motion clearance.
    for i in (0, 7, 11, 19, 22, 31, 42, 43):
        row = table["paths"][i]
        poses[row["id"]+"@0.37"] = paths.sample(row, .37)
    for q in poses.values():
        working.audit.valid_q(q)
    names = [n for n in shapes.world() if n.startswith("loom_") and n[5:] in P.JOINTS]
    rows = [dict(group="electronics", name=n, meta=dict(crosses=True)) for n in names]
    spec, chunk, live = working.V.wire_rig_data(P, HERE.parent, {"mechanism":rows}, None, verified_poses=poses)
    require(len(live) == 15 and spec["curve"] == "g1-midpoint-v1", "missing live cables")
    skeleton = working.V.pack_skeleton(P, poses, exact=True)
    payload = dict(SPEC=dict(wireRig=spec, skeleton=skeleton), raw=chunk, poses=poses)
    job = subprocess.run(["node", "--single-threaded", "--v8-pool-size=1", "-e", NODE],
                         cwd=HERE, check=True, timeout=120, input=json.dumps(payload).encode(), stdout=subprocess.PIPE)
    decoded = json.loads(job.stdout)
    require(list(decoded) == list(poses), "missing JS poses")
    scale = np.diag([-.001, .001, -.001, 1.])
    inv = np.diag([-1000., 1000., -1000., 1.])
    mm = inv.diagonal()[:3]
    maximum = dict(control_mm=0., arc_vertices_mm=0., tail_mm=0., gpu_to_reader_mm=0.,
                   ring_center_mm=0., fixed_feed_mm=0., rigid_rotation=0., rigid_translation_mm=0.)
    def observe(key, value):
        value = float(value)
        require(np.isfinite(value), "nonfinite error")
        maximum[key] = max(maximum[key], value)
    vertices = rings = 0
    neutral = shapes.world()
    for label,q in poses.items():
        ref = reader.transforms(q)
        actual = decoded[label]
        require(ref["wire_stamp"] == working.audit.STAMP and ref["joints_deg"] == q and ref["wire_od_m"] == .00063,
                "different motion reader inputs")
        require(set(ref["moving_looms"]) == set(actual["ref"]) == set(live) == set(actual["gpu"]) == set(actual["control"])
                and set(ref["wire_centerlines_gltf"]) == set(neutral) and
                set(ref["rigid_delta_gltf"]) == set(actual["D"]) and len(actual["D"]) == 21,
                "different cable or frame names")
        observe("ring_center_mm", actual["err"])
        for link, delta in ref["rigid_delta_gltf"].items():
            difference = inv @ np.asarray(delta) @ scale - np.asarray(actual["D"][link]).reshape(4,4).T
            observe("rigid_rotation", np.abs(difference[:3,:3]).max())
            observe("rigid_translation_mm", np.abs(difference[:3,3]).max())
        for name, strands in ref["wire_centerlines_gltf"].items():
            controls = np.asarray(ref["solved_loom_nodes_gltf"][name])*mm
            if name not in live:
                require(np.max(np.abs(controls-neutral[name])) < 1e-9, "fixed feed moved")
                if label == "neutral":
                    for strand, nodes in zip(strands, controls, strict=True):
                        line = np.asarray(strand)*mm
                        displayed = working.fixed_feed(nodes)
                        observe("fixed_feed_mm", max(distance(line,displayed), distance(displayed,line)))
                continue
            require(controls.shape == (4,46,3) and len(strands) == 4, "wrong station count")
            observe("control_mm", np.max(np.abs(controls - actual["control"][name])))
            for c, strand in enumerate(strands):
                line = np.asarray(strand)*mm
                exact = np.asarray(actual["ref"][name][c])
                displayed = np.asarray(actual["gpu"][name][c])
                require(exact.shape == line.shape and displayed.shape == (255,3), "different arc sample count")
                vertices += len(line)
                rings += len(displayed)
                observe("arc_vertices_mm", np.max(np.abs(line-exact)))
                observe("tail_mm", np.max(np.abs(displayed[[0,-1]]-line[[0,-1]])))
                observe("gpu_to_reader_mm", max(distance(line,displayed), distance(displayed,line)))
    require(all(maximum[k] < 1e-8 for k in ("control_mm","arc_vertices_mm","tail_mm","rigid_rotation","rigid_translation_mm"))
            and maximum["ring_center_mm"] < 5e-6 and maximum["gpu_to_reader_mm"] <= .0021
            and maximum["fixed_feed_mm"] < .06, f"reader and display disagree {maximum}")
    digest = lambda path: hashlib.sha256(Path(path).read_bytes()).hexdigest()
    return dict(schema="hand20.viewer.transforms.v1", profiles=list(poses), moving_looms=15, fixed_feeds=10,
                rigid_frames=21, controls_per_strand=46, moving_strands_tested=len(poses)*60,
                reference_vertices=vertices, gpu_rings=rings, max_error=maximum,
                program_sha256=working.audit.PROGRAM, reader_sha256=digest(reader.__file__), viewer_wires_sha256=digest(HERE/"src/working/wires.js"),
                guard_sha256=digest(G.__file__), bank_sha256=digest(shapes.SHAPES), stamp=shapes.stamp(),
                description="Exact variable-length program samples and fixed-topology GPU rings on the same G1 arcs. "
                            "Fixed feeds follow CAD biarcs. Display check only, no motion permission.")


if __name__ == "__main__":
    print(json.dumps(check(),indent=2))
