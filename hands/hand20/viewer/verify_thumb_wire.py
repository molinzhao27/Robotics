"""Check the 416 manual diagnostic against the archived pair study and Chrome readback.
Use the prepared working tree. Inputs are the study's proof folder and the browser
results from frames-warn and/or frames-warnphone. No geometry or motion is generated.
"""
from __future__ import annotations

import argparse
import collections
import csv
import gzip
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from slim import profile as P
from slim.architecture import motion_guard as G
from slim.wiring import shapes

PINS = {
    "samples.csv.gz": "cc5b2cf2b52bc238bde018235fb900033fa771b2a1e669aca7ccae81a267c3c0",
    "brackets.csv": "077bb8d5aba1dbda6b53f77ff2367f2118ea7fb57bfa2cc61f45924d9227dea5",
    "report.json": "f4492593b2f07839c0ed4ece5cf4a2c86ea4550d3bfd1d92857bf6720d8bf046",
    "witnesses.json": "b2d510f9bc0aa93a667758eebcd92025edce1eb2d60deaaca7655159e4cef2d2",
    "positive.json": "40a03d8133a1c3af61c1dbf92b04eea6ebbb36b821fcb993bdb0f4875aa303aa",
    "geometry.json": "a49f263c5be41c6e0a8ce47a244ad4efd6197bd68c6328077a75d3ec1d2ffc23",
}
MANIFEST = "270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d"
C, M, WIRE = "thumb_cmc", "thumb_mcp", "loom_thumb_mcp"
FIXTURES = {(-15, 0), (-11, 0), (-8.5, 0), (1, 75), (3.15234375, 75)}
# Exercise the exact JS used by the offline page, including both sides of every
# half-degree sample at a distance smaller than the source proof's sampling pitch.
READBACK = """
const src = require('node:fs').readFileSync(0, 'utf8')
const test = require('node:vm').runInNewContext(src + '\\nthumbWireRisk', {}, {timeout:1000})
const at=(c,m)=>test({thumb_cmc:c,thumb_mcp:m})||'.', output=[]
for(let j=0;j<=150;j++){
  const m=j/2
  let observed=''
  for(let i=-30;i<=130;i++){
    const c=i/2
    observed+=at(c,m)
    for(const d of [-1,1]) {
      if(at(c+d/512,m)!=='?' || at(c,m+d/512)!=='?')throw Error('rounded angle')
    }
  }
  let edge
  for(let i=-15*256;i<=65*256;i++) {
    if(i%128 && at(i/256,m)!=='?'){
      if(edge!==undefined || at(i/256,m)!=='y')throw Error('extra contact claim')
      edge=i
    }
  }
  output.push([observed,edge])
}
if(at(6.000000000000001,75)!=='?'||at(0,5.000000000000001)!=='?')throw Error('rounded near-grid input')
process.stdout.write(JSON.stringify(output))
"""


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def check_table(folder, page):
    for name, pin in PINS.items():
        require(digest(folder / name) == pin, "Changed proof " + name)
    report = json.loads((folder / "report.json").read_bytes())
    require(report["manifests"]["416"] == MANIFEST and report["wire"] == WIRE
            and report["wire_stamp"] == "0ba8aacb2a20a409" and report["span"] == "B1-S3"
            and report["profile"] == "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"
            and report["radius_mm"] == .315 and report["angles_deg"] == [C, M], "Wrong wire or hand")
    allowance = report["wire_skin_mm"] + report["body_skin_mm"]["416"] + report["sag_mm"] + report["required_mm"]
    require(abs(allowance - .14015) < 1e-12, "Wrong allowance")
    source = HERE / "src/working/app.js"
    js = source.read_text()
    code = js[js.index("const thumbWireRows = "):js.index("// Keep this visible above")]
    require(page.read_text().count(code) == 1, "Runtime does not match the source diagnostic")
    run = subprocess.run(["node", "--single-threaded", "--v8-pool-size=1", "-e", READBACK],
                         check=True, timeout=30, input=code.encode(), stdout=subprocess.PIPE)
    observed = json.loads(run.stdout)
    codes = {"thumb_mcp_yoke": "y", "thumb_mcp_rotor_screw_3": "3", "thumb_mcp_rotor_screw_4": "4"}
    totals, entries = collections.Counter(), set()
    with gzip.open(folder / "samples.csv.gz", "rt") as samples:
        for row in csv.DictReader(samples):
            i, j = int(float(row["mcp_deg"]) * 2), int(float(row["cmc_deg"]) * 2) + 30
            require(0 <= i < 151 and 0 <= j < 161 and (i, j) not in entries, "Unexpected grid index")
            require(float(row["mcp_deg"]) == i / 2 and float(row["cmc_deg"]) == j / 2 - 15, "Different grid")
            raw, screen = float(row["raw416"]), float(row["screen416"])
            require(raw == min(float(row[k]) for k in ("yoke", "ears", "screw3", "other"))
                    and abs(raw - allowance - screen) < 1e-12, "Inconsistent 416 gap")
            code = codes[row["limiting416"]] if raw <= 0 else "!" if screen <= 0 else "."
            require(observed[i][0][j] == code, f"Wrong player response at {row['cmc_deg']}, {row['mcp_deg']}")
            totals[code] += 1
            entries.add((i, j))
    require(len(entries) == 161 * 151, "Missing samples")
    edges = 0
    for row in csv.DictReader((folder / "brackets.csv").read_text().splitlines()):
        if row["test"] != "raw416":
            continue
        edge = float(row["held_cmc"]) * 256
        require(float(row["mcp_deg"]) == edges / 2 and edge.is_integer()
                and row["held_part"] == "thumb_mcp_yoke" and float(row["held_mm"]) <= 0 < float(row["opposite_mm"])
                and float(row["opposite_cmc"]) * 256 == edge + 1, "Unverified contact bracket")
        grid, extra = observed[edges]
        require((extra == edge if edge % 128 else extra is None and grid[int(edge // 128) + 30] == "y"),
                "Wrong contact-side observation")
        edges += 1
    require(edges == 151, "Missing bracket")
    return dict(half_degree_grid=len(entries), counts=dict(totals), held_witnesses=edges,
                source_sha256=digest(source), input_sha256=PINS, manifest_sha256=MANIFEST,
                radius_mm=.315, allowance_mm=.14015, extrapolation=False, plate_clamp=False)


def check_frames(folder, result, page_sha):
    proof = json.loads(result.read_bytes())
    require(proof["html_sha256"] == page_sha and proof["stage"] in ("warn", "warnphone")
            and proof["external_requests"] == 0, "Browser record for a different file")
    records = json.loads((folder / "witnesses.json").read_bytes()) + [json.loads((folder / "positive.json").read_bytes())]
    expected = {(v["q_deg"][C], v["q_deg"][M]): v for v in records
                if all(not x for k, x in v["q_deg"].items() if k not in (C, M))}
    require({(b["cmc"], b["mcp"]) for b in proof["thumbFrames"]} == FIXTURES, "Missing control positions")
    checks = []
    for b in proof["thumbFrames"]:
        c, m = b["cmc"], b["mcp"]
        w = expected[c, m]
        q = w["q_deg"]
        drive, link = P.drive_frame(C, q), P.frames(q)[M]
        relative = np.linalg.inv(drive) @ link
        local = shapes._tails(shapes.crossing(C, c))
        world = local @ drive[:3, :3].T + drive[:3, 3]
        require(world.shape == (4, 46, 3), "Missing solved nodes")
        errors = [np.max(abs(x - w[k])) for x, k in (
            (drive, "T_world_T18"), (link, "T_world_MCP"), (relative, "T_T18_MCP"))]
        errors.append(np.max(abs(world - shapes.world(q)[WIRE])))
        # The same opposition frame is applied to the crossing and its rigid target.
        # The IP joint is further down the chain. Neither changes MCP-relative nodes.
        changed = dict(q, thumb_opposition=15, thumb_ip=35)
        other = np.linalg.inv(P.drive_frame(C, changed)) @ P.frames(changed)[M]
        errors.append(np.max(abs(relative - other)))
        require(max(errors) < 1e-9, "CAD frame mismatch")
        js_drive, js_link = (np.array(b[k]).reshape(4, 4).T for k in ("drive", "link"))
        js_nodes = np.array(b["nodes"])
        node_error = np.max(np.linalg.norm(js_nodes - world, axis=-1))
        js_error = max(np.max(abs(js_drive - drive)), np.max(abs(js_link - link)))
        require(node_error < .002 and js_error < .0001, "Viewer does not use the witnessed frame")
        screw = c == -15
        part = "thumb_mcp_rotor_screw_3" if screw else "thumb_mcp_yoke"
        target = w["parts"][part]
        lane = 4 if m == 75 else 1
        contact = target["lanes"][lane - 1]
        curve = G._moving_curve(local[lane - 1], sag=.00015)
        line = (curve - relative[:3, 3]) @ relative[:3, :3]
        i = contact["segment"]
        require(np.max(abs(line[i:i+2] - contact["endpoints"])) < 1e-9, "Wrong lane or segment")
        require(target["raw_jacket_gap_mm"] <= 0 and target["contact_in_guard_mesh"], "Missing wire witness")
        if (c, m) == (-11, 0):
            require(np.max(abs(line[142:144].mean(axis=0) - [11.074203789, -5.342598490, -4.780539636])) < 1e-8
                    and not w["broad_warnings"], "Missing silent counterexample")
        if c == 1:
            require(i == 326 and contact["face"] == 698 and w["broad_warnings"], "Wrong positive example")
        checks.append(dict(cmc=c, mcp=m, link=part, lane=lane, segment=i, gap_mm=target["raw_jacket_gap_mm"],
                           max_frame_error=float(max(errors)), browser_frame_max=float(js_error),
                           browser_node_max_mm=float(node_error), broad_warnings=len(w["broad_warnings"])))
    return dict(stage=proof["stage"], frames=checks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("proof", type=Path)
    parser.add_argument("page", type=Path)
    parser.add_argument("readbacks", type=Path, nargs="+", help="Manual Chrome browser.json records")
    args = parser.parse_args()
    sha = digest(args.page)
    result = check_table(args.proof, args.page)
    result.update(html_sha256=sha, command=False, motor_approval=False, physical_release=False,
                  browsers=[check_frames(args.proof, p, sha) for p in args.readbacks])
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
