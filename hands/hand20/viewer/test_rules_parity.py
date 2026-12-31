"""Direct Node-vs-Python parity tests for viewer/src/rules.js mechanical curl limits.

Exercises coupledCurlWarnings(), limitCubeCurlReport(), conflicts(), curlGap(),
and fitted() directly against slim.profile without launching a browser or bundler.
"""
import importlib.util
import json
import shutil
import subprocess
import sys
from itertools import product
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]


def _load_build():
    spec = importlib.util.spec_from_file_location("hand20_viewer_build_rules", HERE / "build.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _eval_js_rules(sk, queries: list[dict], plate: bool = False) -> dict:
    """Evaluate viewer/src/rules.js directly in Node against build.py's packed SPEC."""
    node = shutil.which("node")
    if not node:
        pytest.skip("node not installed")
    build = _load_build()
    spec_skeleton = dict(
        joints=[
            dict(name=j.name, digit=j.digit, parent=j.parent, axis=list(j.axis),
                 limits=list(j.limits),
                 origin=build.columns(j.origin), drive=build.columns(sk.drive_frame(j.name)))
            for j in sk.joints()
        ],
        digits=list(sk.DIGITS),
        lengths={d: list(sk.lengths(d)) for d in sk.DIGITS},
        poses={name: [round(float(sk.pose(name)[j]), 5) for j in sk.JOINTS] for name in sk.POSES},
        **build.coupling(sk),
    )
    three_js = (HERE / "vendor/three.min.js").read_text()
    hand_js = (HERE / "src/hand.js").read_text().split("function createHand", 1)[0]
    rules_js = (HERE / "src/rules.js").read_text()
    runner = f"""
const fs = require('node:fs');
const vm = require('node:vm');
const input = JSON.parse(fs.readFileSync(0, 'utf8'));
const sandbox = {{ console, Math, Object, Array, Set, Map, Number, String, Boolean, Infinity, NaN, isFinite }};
sandbox.globalThis = sandbox;
sandbox.window = sandbox;
sandbox.self = sandbox;
vm.createContext(sandbox);
vm.runInContext(input.three, sandbox);
sandbox.SPEC = {{ skeleton: input.skeleton }};
sandbox.Matrix4 = sandbox.THREE.Matrix4;
sandbox.Vector3 = sandbox.THREE.Vector3;
sandbox.hand = null;
vm.runInContext(input.hand + '\\n' + input.rules, sandbox);
if (input.plate) vm.runInContext('plateOn = () => true', sandbox);
const out = {{
  limitCube: sandbox.limitCubeCurlReport(),
  results: input.queries.map(q => {{
    const cw = sandbox.coupledCurlWarnings(q);
    const cf = sandbox.conflicts(q);
    const ft = sandbox.fitted(q);
    const cg = Object.fromEntries(Object.keys(input.skeleton.rules.fingers).map(f => [f, sandbox.curlGap(f, q)]));
    return {{ coupled: cw, conflicts: cf, fitted: ft, curlGap: cg }};
  }})
}};
process.stdout.write(JSON.stringify(out));
"""
    payload = json.dumps(dict(three=three_js, hand=hand_js, rules=rules_js,
                              skeleton=spec_skeleton, queries=queries, plate=plate))
    proc = subprocess.run([node, "-e", runner], input=payload, text=True, capture_output=True, timeout=30, check=True)
    return json.loads(proc.stdout)


def _py_coupled_warnings(sk, q):
    if hasattr(sk, "coupled_curl_warnings"):
        return sk.coupled_curl_warnings(q)
    flags = []
    for f in sk.FINGERS:
        if q[f"{f}_pip"] > sk._pip_cap(f, q) + 1e-6:
            flags.append(f"{f}_pip over cap")
    for f, gap in sk.curl_gaps(q).items():
        if gap < sk.CONFIG["spread_plan"]["curl_gap"]:
            flags.append(f"{f} curl gap {gap:.2f}")
    return tuple(flags)


def test_viewer_rules_coupled_curl_parity_and_no_over_restriction():
    """JS coupledCurlWarnings/conflicts/fitted match Python across named poses and coupled corners."""
    sk = pytest.importorskip("slim.profile")
    build = _load_build()

    # 1. Unsoftened joint bounds preserved in packed SPEC.
    coupled = build.coupling(sk)
    assert coupled["rules"]["mcp_top"] == sk.CONFIG["finger_limits"]["mcp"][1] == 95
    assert coupled["rules"]["pip_top"] == sk.CONFIG["finger_limits"]["pip"][1] == 110
    assert coupled["rules"]["dip_top"] == sk.CONFIG["finger_limits"]["dip"][1] == 80

    # 2. Build query suite: all named poses + all 4 limit-cube corners + dense curl grid + edge cases.
    queries = [sk.pose(name) for name in sk.POSES]
    m_hi, p_hi, d_hi = 95.0, 110.0, 80.0
    for f in sk.FINGERS:
        queries.append(sk.pose({f"{f}_mcp": m_hi, f"{f}_pip": p_hi, f"{f}_dip": d_hi}))
    # Fist index_mcp 59 vs 53 check + known clear mid-curl + little derate boundary.
    queries.append(sk.pose({**sk.pose("fist"), "index_mcp": 53.0}))
    queries.append(sk.pose({f"{f}_{s}": v for f in sk.FINGERS for s, v in (("mcp", 95), ("pip", 55), ("dip", 40))}))
    queries.append(sk.pose({"little_mcp": 95, "little_pip": 102.5, "little_dip": 0}))
    queries.append(sk.pose({"little_mcp": 95, "little_pip": 103.0, "little_dip": 0}))
    for m, p, d in product(np.linspace(-5, 95, 6), np.linspace(0, 110, 6), np.linspace(0, 80, 5)):
        queries.append(sk.pose({f"{f}_{s}": v for f in sk.FINGERS for s, v in (("mcp", float(m)), ("pip", float(p)), ("dip", float(d)))}))

    js = _eval_js_rules(sk, queries)

    # 3. Limit-cube report parity on all 4 fingers.
    for f in sk.FINGERS:
        py_c = coupled["curl_corners"][f]
        js_c = js["limitCube"][f]
        assert js_c["raw_curl_gap_mm"] == pytest.approx(py_c["raw_curl_gap_mm"], abs=1e-4)
        assert js_c["repaired_pip_deg"] == pytest.approx(py_c["repaired_pip_deg"], abs=1e-3)
        assert js_c["repaired_dip_deg"] == pytest.approx(py_c["repaired_dip_deg"], abs=1e-3)
        assert js_c["repaired_curl_gap_mm"] == pytest.approx(py_c["repaired_curl_gap_mm"], abs=1e-4)

    # 4. Per-pose parity & accidental screen over-restriction check.
    need = sk.CONFIG["spread_plan"]["curl_gap"]
    for idx, (q, res) in enumerate(zip(queries, js["results"])):
        py_cg = sk.curl_gaps(q)
        py_cw = _py_coupled_warnings(sk, q)
        py_mw = sk.motion_warnings(q)
        try:
            py_fit = sk.feasible_pose(q)
        except ValueError:
            py_fit = None

        # Exact curlGap parity
        for f in sk.FINGERS:
            assert res["curlGap"][f] == pytest.approx(py_cg[f], abs=1e-5), (idx, f)

        # Exact coupled curl warning parity
        assert bool(res["coupled"]) == bool(py_cw), (idx, res["coupled"], py_cw)
        assert bool(res["conflicts"]) == bool(py_mw), (idx, res["conflicts"], py_mw)

        # Exact fitted() parity
        assert (res["fitted"] is None) == (py_fit is None), idx
        if py_fit is not None:
            for j in sk.JOINTS:
                assert res["fitted"][j] == pytest.approx(py_fit[j], abs=1e-3), (idx, j)

        # Over-restriction detector: if every finger clears curl_gap and pip_cap, zero curl warnings & no pip/dip backoff!
        all_curl_clear = all(py_cg[f] >= need and q[f"{f}_pip"] <= sk._pip_cap(f, q) + 1e-6 for f in sk.FINGERS)
        if all_curl_clear:
            assert res["coupled"] == [], f"Accidental curl over-restriction at query {idx}"
            if res["fitted"] is not None:
                for f in sk.FINGERS:
                    assert res["fitted"][f"{f}_pip"] == pytest.approx(q[f"{f}_pip"], abs=1e-6)
                    assert res["fitted"][f"{f}_dip"] == pytest.approx(q[f"{f}_dip"], abs=1e-6)


def test_viewer_uses_the_larger_curl_room_only_with_plate_on():
    """conflicts() and fitted() follow motion_guard.plate_warnings()/plate_pose() with Plate, profile without."""
    from slim import profile as sk
    from slim.architecture import motion_guard as G

    queries = [sk.pose(name) for name in sk.POSES]
    for f in sk.FINGERS:
        for side, m, p, d in product((0, 1), (87., 95.), (102.5, 106.5, 110.), (0., 11., 80.)):
            fan = {f"{g}_spread": sk._BY_NAME[f"{g}_spread"].limits[side] for g in sk.FINGERS}
            queries.append(sk.pose({**fan, f"{f}_mcp": m, f"{f}_pip": p, f"{f}_dip": d}))
    bare, plate = _eval_js_rules(sk, queries), _eval_js_rules(sk, queries, plate=True)
    extra = 0
    for q, b, c in zip(queries, bare["results"], plate["results"]):
        warned, more = bool(sk.motion_warnings(q)), bool(G.plate_warnings(q))
        assert bool(b["conflicts"]) == warned
        assert bool(c["conflicts"]) == (warned or more)
        extra += more and not warned
        try:
            want = G.plate_pose(q)
        except ValueError:
            want = None
        assert (c["fitted"] is None) == (want is None)
        if want:
            assert not G.plate_warnings(c["fitted"])
            assert c["fitted"] == pytest.approx(want, abs=1e-3)
    assert extra > 10                       # the poses that only Plate refuses
    for i in range(len(sk.POSES)):
        assert plate["results"][i]["conflicts"] == [] and plate["results"][i]["fitted"] == pytest.approx(queries[i])


def test_page_switches_the_plate_rule_by_look():
    source = (HERE / "src/app.js").read_text()
    assert "plateOn = () => app.look === 'mechanical'" in source
    assert source.count("conflicts(hand.q)") == 2 and "fitted(hand.q)" in source    # no caller sets its own room
