#!/usr/bin/env python3
"""Rebuild or replay the independent HAND20 reach study. See README.md."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from hashlib import sha256
import json
import os
from pathlib import Path
import platform
import shutil
import sys
from tempfile import TemporaryDirectory

sys.dont_write_bytecode = True
for _key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS",
             "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ[_key] = "1"

import numpy as np
import scipy

from reach_model import DIGITS, HERE, Hand, norm, personal_targets, sha
from reach_opt import fit_pair, fit_reference, fit_sphere, sequence
from reach_verify import (TOL, bevel, fan_lower_bound, pair_metrics, path_check,
                          sphere_check, straight_study)

REFERENCE = ("straight", "spread", "rest", "curl", "fist")
PAIRS = {"oppose_"+name: k for k, name in enumerate(DIGITS[:4])}
PAIRS.update(pinch=0, closest=0, bevel=0)
OBJECTS = {"tripod_25": [0, 1, 4], "sphere_80": [0, 1, 2, 3, 4]}


def digest(data):
    return sha256(json.dumps(data, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def plain(value, digits=7):
    if isinstance(value, dict):
        return {k: plain(v, digits) for k, v in value.items()}
    if isinstance(value, (list, tuple, np.ndarray)):
        return [plain(v, digits) for v in value]
    if isinstance(value, (np.floating, float)):
        return round(float(value), digits) or 0.
    if isinstance(value, np.generic):
        return value.item()
    return value


def encoded(data):
    # One section per line. Consumers should use the keys, not positional rows.
    lines = [f'  {json.dumps(k)}: '+json.dumps(v, allow_nan=False, separators=(",", ":"))
             for k, v in data.items()]
    return "{\n"+",\n".join(lines)+"\n}\n"


@contextmanager
def selected(root, profile, out):
    """One CLI invocation, one module graph. Never replace the source skeleton."""
    if not profile:
        yield root
        return
    paths = [Path(profile), root/"config"/"profiles"/(profile+".json"),
             root/"config"/(profile+".json"), root/"config"/("skeleton-"+profile+".json")]
    path = next((p for p in paths if p.is_file()), None)
    if path is None:
        if "HAND20_PROFILE" in (root/"handcad/skeleton.py").read_text():
            os.environ["HAND20_PROFILE"] = profile
            yield root
            return
        raise ValueError("Provide a full skeleton JSON path or known profile name.")
    data = json.loads(path.read_text())
    if "digits" not in data or "poses" not in data:
        raise ValueError("--profile JSON must contain a complete HAND20 skeleton")
    with TemporaryDirectory(prefix=".reach-", dir=out) as temp:
        stage = Path(temp)
        for folder in ("handcad", "config"):
            shutil.copytree(root/folder, stage/folder, ignore=shutil.ignore_patterns("__pycache__"))
        (stage/"simulation").mkdir()
        shutil.copyfile(root/"simulation/assumptions.json", stage/"simulation/assumptions.json")
        (stage/"config/skeleton.json").unlink()
        shutil.copyfile(path, stage/"config/skeleton.json")
        yield stage


def solve(hand):
    poses, stats, objects = {}, {}, {}

    def choose(name, attempts):
        valid = [x for x in attempts if x[2] <= TOL and np.isfinite(x[1])]
        q, cost, violation, r = min(valid or attempts, key=lambda x: x[1] if valid else x[2])
        stats[name] = dict(feasible=bool(valid), converged=bool(r.success), cost=cost,
                           residual=violation, seeds=len(attempts), feasible_seeds=len(valid))
        poses[name] = q[:5].round(8)
        if name in OBJECTS:
            objects[name] = dict(digits=OBJECTS[name], center_mm=q[5, :3].round(8),
                                 radius_mm=q[5, 3])

    for name in REFERENCE:
        choose(name, [fit_reference(hand, name)])
    for name, digit in PAIRS.items():
        mode = "pad" if name.startswith("oppose_") else name
        choose(name, [fit_pair(hand, digit, mode, k) for k in (0, 1, 2)])
    for name, ids in OBJECTS.items():
        choose(name, [fit_sphere(hand, ids)])
    mid = (poses["sphere_80"]+hand.named["neutral"])/2
    mid[4] = np.clip([0., 55., 15., 0.], *hand.limits[4].T)
    via = {"sphere_80": [mid.round(8)]}
    for name in ("straight", "rest", "curl"):
        tuck = poses[name].copy()
        tuck[4] = np.clip([-10., 50., 40., 15.], *hand.limits[4].T)
        via[name+"_to_fist"] = [tuck]
    return poses, stats, objects, via


def fingerprint(hand):
    root = hand.root
    files = ["handcad/__init__.py", "handcad/skeleton.py", "handcad/core.py",
             "handcad/drives.py", "handcad/transmission.py", "config/skeleton.json",
             "config/actuator-evidence.json", "simulation/assumptions.json"]
    data = {f: sha(root/f) for f in files if (root/f).is_file()}
    data.update(personal=hand.targets["source_sha256"], targets=digest(hand.targets),
                active_config=digest(hand.sk.CONFIG))
    return data


def pack(hand, inputs, poses, stats, objects, via):
    def by_digit(q):
        return {d: v for d, v in zip(DIGITS, q, strict=True)}
    return plain(dict(schema="hand20.reach.poses.v1", inputs_sha256=digest(inputs),
                      units=["mm", "degree"], joint_order=hand.names, start="neutral",
                      poses={name: by_digit(q) for name, q in poses.items()
                             if name not in ("bevel", "closest") and stats[name]["feasible"]},
                      diagnostics={name: by_digit(q) for name, q in poses.items()
                                   if name in ("bevel", "closest") or not stats[name]["feasible"]},
                      via={k: [by_digit(q) for q in path] for k, path in via.items()},
                      objects=objects, solver=stats), 8)


def unpack(data, inputs):
    if data["inputs_sha256"] != digest(inputs):
        raise ValueError("Replay inputs differ. Re-solve this profile without --verify.")
    def angles(item):
        return np.array([item[d] for d in DIGITS], float)
    poses = {k: angles(v) for k, v in (data["poses"] | data["diagnostics"]).items()}
    if set(poses) != set(REFERENCE) | set(PAIRS) | set(OBJECTS):
        raise ValueError("Incomplete reach pose file")
    via = {k: [angles(q) for q in path] for k, path in data["via"].items()}
    return poses, data["solver"], data["objects"], via


def check(hand, poses, stats, objects, via, cad, samples):
    start = hand.named["neutral"]
    checks, reach, routes, objects_out, cad_out, pair, failed = {}, {}, {}, {}, {}, {}, []
    all_q = {"named_"+k: v for k, v in hand.named.items()} | poses
    errors = [hand.check_fk(q) for q in all_q.values()]
    rng = np.random.default_rng(20)
    lo, hi = np.moveaxis(hand.limits, -1, 0)
    errors += [hand.check_fk(rng.uniform(lo, hi)) for _ in range(12)]
    if max(errors) > 1.e-8:
        raise ArithmeticError("Independent FK disagrees with the selected skeleton")

    for name, q in all_q.items():
        print("Checking", name, flush=True)
        st = hand.fk(q)
        endpoint = hand.gaps(st)
        j = endpoint.argmin()
        checks[name] = dict(mm=endpoint[j], pair=[hand.names[a[j]] for a in hand.ij])
        if cad:
            result = cad.scan(q)
            cad_out[name] = result
            if result["overlaps"] or result["stack"]["mm"] < .4-TOL:
                failed.append(name+": hard drive clearance")
        if name in PAIRS or name == "named_pinch":
            i = PAIRS.get(name, 0)
            pair[name] = pair_metrics(hand, q, i, 45. if name.startswith("oppose_") else 30.)
            if name not in ("bevel", "named_pinch") and abs(pair[name]["pad_gap_mm"]) > TOL:
                failed.append(name+": pair contact")
        if name == "named_neutral":
            continue
        keys = [start, *via.get(name, []), q]
        paths = [path_check(hand, a, b, PAIRS.get(name), samples) for a, b in zip(keys, keys[1:])]
        routes[name] = paths
        if name != "bevel" and not all(r["guards_pass"] for r in paths):
            failed.append(name+": path")
        if cad:
            for idx, (a, b, info) in enumerate(zip(keys, keys[1:], paths)):
                if 0. < info["t"] < 1. and not name.startswith("named_"):
                    at = a+(b-a)*info["t"]
                    result = cad.scan(at)
                    cad_out[f"{name}_leg{idx+1}_min"] = result
                    if result["overlaps"] or result["stack"]["mm"] < .4-TOL:
                        failed.append(name+": intermediate hard clearance")
        if name in objects:
            test = sphere_check(hand, start, q, objects[name], samples, via.get(name, []))
            if name in via:
                direct = sphere_check(hand, start, q, objects[name], samples)
                test["direct_min_mm"] = direct["sampled_min_mm"]
            objects_out[name] = test
            if not test["passed"]:
                failed.append(name+": object approach")

    for name in REFERENCE:
        base = dict(straight="neutral").get(name, name)
        target = hand.ref[name]
        s = hand.fk(poses[name])
        e = norm(s.tip-target)
        row = dict(tips_mm=s.tip, delta_mm=s.tip-target, error_mm=e, rms_mm=np.sqrt(np.mean(e*e)),
                   fan_plane_floor_mm=fan_lower_bound(hand, target))
        if base in hand.named:
            delta = hand.fk(hand.named[base]).tip-target
            row.update(baseline=base, baseline_delta_mm=delta, baseline_error_mm=norm(delta))
        ref = hand.targets["poses"][name]["axes"]
        row["bend_errors_mm"] = [[None if p is None else norm(s.C[i, j+1]-p)
                                   for j, p in enumerate(points)] for i, points in enumerate(ref)]
        reach[name] = row

    cut = bevel(hand, poses["bevel"], sequence(start, poses["bevel"], samples))
    if (cut["sampled_cut_lower_mm"] < -TOL or cut["tip_mm"] > TOL or
            not routes["bevel"][0]["continuous"]["certified"]):
        failed.append("bevel: theoretical relief")
    failed += [name+": infeasible fit" for name, detail in stats.items() if not detail["feasible"]]
    # A neutral-to-end sweep does not qualify arbitrary point-to-point motion.
    rejected = {}
    for src, dst in [("straight", "rest"), ("rest", "curl"), ("rest", "pinch"),
                     *(("rest", "oppose_"+d) for d in DIGITS[:4]),
                     *((k, "fist") for k in ("straight", "rest", "curl"))]:
        name = src+"_to_"+dst
        a, b = poses[src], poses[dst]
        points = [a, *via.get(name, []), b]
        legs = [path_check(hand, x, y, PAIRS.get(dst), samples) for x, y in zip(points, points[1:])]
        routes[name] = legs
        if not all(leg["guards_pass"] for leg in legs):
            failed.append(name+": path")
        if dst == "fist":
            rejected[name] = path_check(hand, a, b, None, samples)
            if cad and src == "curl":
                # Original conflict witness, deliberately re-evaluated on a new profile.
                rejected[name]["at_80pct"] = cad.scan(.2*a+.8*b)
    study = straight_study(hand, poses["straight"], cad, samples)
    return dict(failed=failed, fk_max_abs=max(errors), samples_per_leg=samples, reach=reach,
                stack_lower=checks, paths=routes, contacts=pair, objects=objects_out,
                direct_fist_tests=rejected, straight_reserve=study, tip_relief=cut, cad=cad_out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=HERE.parents[1], help="HAND20 source directory")
    parser.add_argument("--profile", help="Complete alternate skeleton JSON or profile name")
    parser.add_argument("--personal", type=Path, help="Override the sanitized targets from a reference")
    parser.add_argument("--out", type=Path, default=HERE/"output")
    parser.add_argument("--samples", type=int, default=201, help="Samples per leg for soft proxies")
    parser.add_argument("--no-cad", action="store_true", help="Envelope-only run without OCCT")
    parser.add_argument("--verify", type=Path, help="Replay poses.json with identical inputs")
    args = parser.parse_args()
    if args.samples < 3:
        parser.error("Use at least three samples per leg")
    out = args.out.resolve()
    out.mkdir(exist_ok=True, parents=True)
    target = (personal_targets(args.personal) if args.personal else
              json.loads((HERE/"targets.json").read_text()))
    with selected(args.root.resolve(), args.profile, out) as root:
        hand = Hand(root, target)
        inputs = fingerprint(hand)
        versions = dict(python=platform.python_version(), scipy=scipy.__version__, numpy=np.__version__)
        cad = None
        if not args.no_cad:
            from reach_cad import DriveCAD, cq
            cad = DriveCAD(hand)
            versions.update(cadquery=cq.__version__, cad_parts=len(cad.parts),
                            candidate_pairs=len(cad.pairs[0]))
        if args.verify:
            payload = json.loads(args.verify.read_text())
            solution = unpack(payload, inputs)
        else:
            solution = solve(hand)
            payload = pack(hand, inputs, *solution)
            solution = unpack(payload, inputs)  # Test the exact serialized commands.
        results = check(hand, *solution, cad, args.samples)
        if fingerprint(hand) != inputs:
            raise RuntimeError("Geometry inputs changed during the study. Re-run on a stable root.")
        pose_text = encoded(payload)
        results = dict(schema="hand20.reach.v1", inputs_sha256=digest(inputs),
                       inputs=inputs, versions=versions, order=DIGITS,
                       pose_file_sha256=sha256(pose_text.encode()).hexdigest(), **results)
        if not args.verify:
            (out/"poses.json").write_text(pose_text)
        compact = plain(results)
        compact["fk_max_abs"] = float(results["fk_max_abs"])
        (out/"results.json").write_text(encoded(compact))
        print(out/"results.json", "Failures", results["failed"])
        return 1 if results["failed"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
