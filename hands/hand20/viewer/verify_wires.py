"""Offline numerical check of the actual viewer cable renderer against the production bank.

Run beside working.py with Node and the existing viewer dependencies. This reads the guard's
moving centerline only. It makes no contact, collision or motor approval claim.
"""
from __future__ import annotations

import base64
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import working
from r120l8 import G, P, endpoints, native_table, require, shapes

# Evaluate the very same decoder, carry, tangent construction and jacket generator used by the page.
# One result per solved station, halfway between stations and at every registered endpoint.
NODE = r"""
const fs = require('node:fs'), vm = require('node:vm'), zlib = require('node:zlib')
const {spec, raw, inputs} = JSON.parse(fs.readFileSync(0, 'utf8'))
const sandbox = { SPEC: { wireRig: spec }, raw: zlib.inflateSync(Buffer.from(raw, 'base64')), console, inputs }
sandbox.window = sandbox.self = sandbox.globalThis = sandbox
vm.createContext(sandbox)
vm.runInContext(fs.readFileSync('vendor/three.min.js', 'utf8'), sandbox)
sandbox.Vector3 = sandbox.THREE.Vector3
const check = `
const lines = decodeWireLUT(SPEC.wireRig, raw)
const pos = new Float32Array(WIRE_VERTS_PER_BUNDLE * 3), norm = new Float32Array(pos.length)
const idx = buildWireIndices()
const results = []
for (const b of lines) for (const angle of inputs[b.joint]) {
  if (!evalWireBundle(b, angle, SPEC.wireRig.end)) throw Error('unavailable cable shape')
  const sag = wireArcCenters(b.centerlines, b.curve, b.directions)
  let maxRadiusError = 0
  if (angle === 0) {
    sweepWireBundle(b.curve, SPEC.wireRig.od / 2, pos, norm, 0, b.directions)
    const v = new Vector3(), n = new Vector3(), r = new Vector3(), d = new Vector3()
    for (let c = 0; c < WIRE_COUNT; c++) for (let i = 0; i < WIRE_RINGS; i++) {
      const j = 3*(c*WIRE_RINGS+i)
      r.fromArray(b.curve, j)
      d.fromArray(b.directions, j)
      for (let k = 0; k < WIRE_SIDES; k++) {
        const o = 3*(c*WIRE_VERTS_PER_COND+i*WIRE_SIDES+k)
        v.fromArray(pos,o).sub(r)
        n.fromArray(norm,o)
        if (Math.abs(n.dot(d)) > 1e-6 || v.dot(n) < .31499) throw Error('invalid sweep normal')
        maxRadiusError = Math.max(maxRadiusError, Math.abs(v.length() - .315))
      }
    }
    const a = new Vector3(), e = new Vector3(), f = new Vector3()
    for (let i = 0; i < idx.length; i += 3) {
      a.fromArray(pos,3*idx[i])
      e.fromArray(pos,3*idx[i+1]).sub(a)
      f.fromArray(pos,3*idx[i+2]).sub(a)
      if (!(e.cross(f).dot(n.fromArray(norm,3*idx[i])) > 0)) throw Error('reversed jacket triangle')
    }
  }
  results.push([b.joint, angle, sag, maxRadiusError, b.centerlines.slice(), b.curve.slice()])
}
if (lines.some(b => evalWireBundle(b, b.angles.at(-1) + .1, SPEC.wireRig.end))) throw Error('bank extrapolation')
results
`
const out = vm.runInContext(fs.readFileSync('src/working/wires.js','utf8') + '\n' + check, sandbox)
process.stdout.write(JSON.stringify(out.map(([name,angle,sag,err,...rest])=>
  [name,angle,sag,err,...rest.map(a=>Buffer.from(a.buffer).toString('base64'))])))
"""


def distance(x, line):
    """Point to nearby polyline segments. A restricted candidate set only overestimates distance."""
    _, idx = cKDTree(line).query(x, k=6, workers=1)
    i = np.clip(np.hstack((idx-1, idx)), 0, len(line)-2)
    a = line[i]
    v = line[i+1]-a
    d = x[:, None, :]-a
    along = np.clip((v*d).sum(-1)/(v*v).sum(-1), 0, 1)
    return np.linalg.norm(d-v*along[..., None], axis=2).min(1).max().item()


def check():
    poses = endpoints()
    table = native_table()
    names = [n for n in shapes.world() if n.startswith("loom_") and n[5:] in P.JOINTS]
    parts = [dict(group="electronics", name=n, meta=dict(crosses=True)) for n in names]
    spec, chunk, mapping = working.V.wire_rig_data(P, HERE.parent, {"mechanism":parts}, None, verified_poses=poses)
    require(len(mapping)==15 and spec["curve"]=="g1-midpoint-v1", "missing moving shape")
    inputs = {}
    for bundle in spec["bundles"]:
        j = bundle["joint"]
        ang = bundle["angles"]
        named = {q[j] for q in poses.values()}
        ends = {v[P.JOINTS.index(j)] for v in table["endpoints"].values()}
        inputs[j] = sorted(set(ang) | {(a+b)*.5 for a,b in zip(ang, ang[1:])} | named | ends)
    job = subprocess.run(["node","--single-threaded","--v8-pool-size=1","-e",NODE], cwd=HERE, check=True, timeout=90,
        input=json.dumps(dict(spec=spec, raw=chunk, inputs=inputs)).encode(), stdout=subprocess.PIPE)
    checks = json.loads(job.stdout)
    require(len(checks)==sum(map(len,inputs.values())), "missing cable check")
    max_control = max_error = max_sag = max_tube = 0.
    rings = 0
    for j, angle, sag, radius_error, raw, curve in checks:
        controls = np.frombuffer(base64.b64decode(raw), dtype="<f8").reshape(4,46,3)
        rings = np.frombuffer(base64.b64decode(curve), dtype="<f8").reshape(4,-1,3)
        expected = shapes._tails(shapes.crossing(j, angle))
        max_control = max(max_control, np.max(np.abs(controls-expected)).item())
        max_sag = max(max_sag, sag)
        max_tube = max(max_tube, radius_error)
        for center, drawn in zip(expected, rings):
            reference = G._moving_curve(center, sag=.00015)
            max_error = max(max_error, distance(reference,drawn), distance(drawn,reference))
    require(max_control < 1e-8 and max_error < .002 and max_sag < .002 and max_tube < .00001,
            f"cable discrepancy {max_control=} {max_error=} {max_sag=} {max_tube=}")
    return dict(schema="hand20.viewer.wire-parity.v1", bundles=len(mapping), bundle_angles=len(checks),
                conductor_angles=4*len(checks), rings_per_conductor=len(rings[0]),
                bank_sha256=G._sha(shapes.SHAPES.read_bytes()), stamp=shapes.stamp(),
                guard_sha256=G._sha(Path(G.__file__).read_bytes()), max_control_error_mm=max_control,
                max_arc_sag_mm=max_sag, reference_sag_mm=.00015, max_vertex_to_polyline_mm=max_error,
                neutral_max_radius_error_mm=max_tube, nominal_diameter_mm=spec["od"], units="mm",
                description="Bank knots, midpoints, profile, Round OK and reach endpoints. Checks display geometry only.")


if __name__ == "__main__":
    print(json.dumps(check(),indent=2))
