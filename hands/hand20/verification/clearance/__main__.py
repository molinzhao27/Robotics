"""Run from hands/hand20 with python -m verification.clearance."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import asdict
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time

# Set these before loading the CAD builders, also in spawned workers.
for variable in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                 "VECLIB_MAXIMUM_THREADS", "NUMEXPR_NUM_THREADS", "VTK_SMP_MAX_THREADS",
                 "TBB_NUM_THREADS"):
    os.environ[variable] = "1"

import cadquery as cq
import numpy as np
import OCP

from handcad.core import SKINS
from .geometry import evaluate, limit_occt
from .model import (collect, coupled_warnings, design_for, hardware_checks, samples, snapshots,
                    spread_warnings, validate_axes)
from .pairs import TARGET_ROUNDOFF_MM, Limits, classify, plan


def arguments(argv=None):
    parser = argparse.ArgumentParser(
        prog="python -m verification.clearance",
        description="Read-only HAND20 solid interference and sampled motion checks (mm, degrees).")
    parser.add_argument("--profile", choices=("baseline", "slim"), default="baseline",
                        help="Select matching assembly, frames, hardware and poses together.")
    parser.add_argument("--variant", choices=("mechanism", *SKINS, "all"), default="mechanism")
    parser.add_argument("--module", action="append",
                        help="Only build these modules. Repeatable. Default all.")
    parser.add_argument("--pose", action="append", default=[], metavar="NAME",
                        help="Pose name or all. Repeatable. Default neutral and rest where defined.")
    parser.add_argument("--poses-json", type=Path,
                        help="Additional named joint-to-degree dictionaries for pose or motion checks.")
    parser.add_argument("--motion", action="append", default=[], metavar="START:END",
                        help="Sample a joint-space segment, including endpoints. Repeatable.")
    parser.add_argument("--axis", action="append", default=[], metavar="JOINT",
                        help="Sweep one axis from low to high with all others neutral. Repeatable.")
    parser.add_argument("--converge", action="append", default=[], choices=("index", "middle", "ring", "all"),
                        help="Stress a finger and its little-side neighbour with opposite spreads.")
    parser.add_argument("--converge-deg", type=float,
                        help="Maximum per-finger convergence angle, default common joint limit.")
    parser.add_argument("--steps", type=int, default=7,
                        help="Samples per motion or axis, including both endpoints (default 7).")
    parser.add_argument("--focus", "--part", action="append", default=[], metavar="GLOB",
                        help="Either endpoint. Name glob or group:, link:, joint:, channel: glob.")
    parser.add_argument("--against", action="append", default=[], metavar="GLOB",
                        help="Require the other endpoint to match. Repeat either filter for OR.")
    parser.add_argument("--rigid-mm", type=float, default=Limits.rigid_mm)
    parser.add_argument("--cover-mm", type=float, default=Limits.cover_mm)
    parser.add_argument("--touch-mm", type=float, default=Limits.touch_mm)
    parser.add_argument("--noise-mm3", type=float, default=Limits.noise_mm3)
    parser.add_argument("--near-mm", type=float, default=Limits.near_mm,
                        help="Also report separated pairs up to this distance, regardless of target.")
    parser.add_argument("--jobs", type=int, default=1, help="OCCT processes. One thread each.")
    parser.add_argument("--cache", type=Path, help="Optional persistent SQLite geometry cache.")
    parser.add_argument("--out", type=Path, default=Path(".work/clearance"))
    parser.add_argument("--all-results", action="store_true",
                        help="Include clear exact checks in findings.jsonl.")
    parser.add_argument("--strict-review", action="store_true",
                        help="Also return 1 for unresolved contacts, soft and routing findings.")
    args = parser.parse_args(argv)
    if args.jobs < 1 or args.steps < 2:
        parser.error("jobs >= 1 and steps >= 2 are required")
    if args.converge_deg is not None and not args.converge:
        parser.error("--converge-deg requires --converge")
    limits = Limits(args.rigid_mm, args.cover_mm, args.touch_mm, args.noise_mm3, args.near_mm)
    if (not all(math.isfinite(x) and x >= 0 for x in asdict(limits).values())
            or not 1e-7 <= args.touch_mm < min(args.rigid_mm, args.cover_mm)):
        parser.error("limits must be finite, nonnegative, 1e-7 <= touch < rigid and cover")
    return args, limits


def save(path, report):
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)


def _world(T, point):
    return (T[:3, :3] @ point + T[:3, 3]).round(8).tolist()


def finding(check, items, poses, measurement, level, code):
    a, b = items[check.i], items[check.j]
    first = poses[check.poses[0]]
    move = first.delta[a.part.link] if a.snapshots is None else np.eye(4)
    row = {
        "a": a.part.name, "b": b.part.name,
        "joints": [a.part.meta.get("joint"), b.part.meta.get("joint")],
        "links": [a.part.link, b.part.link], "relation": check.relation,
        "channels": sorted({a.channel, b.channel}), "variants": check.variants,
        "poses": [poses[s].name for s in check.poses],
        "level": level, "code": code, "interface": check.interface,
        "target_mm": check.target if (check.relation != "same_link" or code == "flexible_fit")
                     and check.interface not in {"motor_running", "route_terminal"} else None,
        **measurement,
    }
    if "centroid_mm" in measurement:
        row["centroid_mm"] = _world(move, measurement["centroid_mm"])
    if "inside_mm" in measurement:
        row["inside_mm"] = _world(move, measurement["inside_mm"])
    if "closest_mm" in measurement:
        row["closest_mm"] = [_world(move, pt) for pt in measurement["closest_mm"]]
    return row


def provenance(sk):
    # Include source hashes without workstation paths or unrelated modules.
    modules = {k: v for k, v in sys.modules.items() if k.startswith(("handcad.", "slim."))}
    files = {k: sha256(Path(v.__file__).read_bytes()).hexdigest()
             for k, v in sorted(modules.items()) if getattr(v, "__file__", None)}
    for path in sorted(Path(__file__).parent.glob("*.py")):
        files[f"clearance/{path.name}"] = sha256(path.read_bytes()).hexdigest()
    files["skeleton.config"] = sha256(json.dumps(sk.CONFIG, sort_keys=True).encode()).hexdigest()
    return dict(cadquery=cq.__version__, ocp=OCP.__version__, numpy=np.__version__,
                python=sys.version.split()[0], sha256=files)


def run(args, limits, report, stream, temp):
    start = time.monotonic()
    limit_occt()
    design = design_for(args.profile)
    sk, assembly = design.sk, design.assembly
    paths = validate_axes(design)
    custom = json.loads(args.poses_json.read_text()) if args.poses_json else None
    if args.poses_json and custom is None:
        raise ValueError("--poses-json needs a mapping, got null")
    poses = samples(args.pose, args.motion, args.axis, args.steps, args.converge, args.converge_deg,
                    design=design, custom=custom)
    warnings = spread_warnings(poses, design)
    coupled = coupled_warnings(poses, design)
    if warnings or coupled:
        print(f"WARNING: {len(warnings)} neighbouring spread warnings, {len(coupled)} coupled "
              "bend warnings. Individual joint limits do not ensure clearance.",
              file=sys.stderr, flush=True)
    variants = assembly.VARIANTS if args.variant == "all" else (args.variant,)
    unavailable = {}
    items, selection = collect(variants, args.module, design, unavailable=unavailable)
    for pose in poses:
        pose.unsupported.update(unavailable)
    report["unavailable_variants"] = unavailable
    issues = hardware_checks(items, selection, design)
    geometry = snapshots(items, poses, temp, design, variants)
    report["unsupported"] = {s.name: s.unsupported for s in poses if s.unsupported}
    checks, coverage = plan(items, variants, poses, paths, limits, args.focus, args.against, design)
    report.update(
        sources=provenance(sk), profile_schema=sk.CONFIG["schema"], modules=selection,
        limits=asdict(limits), target_roundoff_mm=TARGET_ROUNDOFF_MM,
        spread_proxy_warning_deg=design.convergence_deg,
        strip_gap_warning_mm=design.strip_gap_mm, spread_warnings=warnings, coupled_warnings=coupled,
        hardware_mismatches=issues, coverage=coverage, exact_jobs=len(checks),
        mechanism_complete=all(set(assembly.MECHANISM) <= set(s) for s in selection.values()),
        selectors=dict(focus=args.focus, against=args.against),
        angles_deg={s.name: s.angles for s in poses},
        axes={j.name: dict(parent=j.parent, axis=j.axis, limits_deg=j.limits,
                           sampled_deg=sorted({s.angles[j.name] for s in poses}))
              for j in sk.joints()},
        parts=[dict(name=i.part.name, link=i.part.link, group=i.part.group,
                    joint=i.part.meta.get("joint"), channel=i.channel,
                    process=i.part.process, neutral_volume_mm3=round(i.volume, 7),
                    pose_mode="posed_world" if i.snapshots is not None else "rigid",
                    variants=[v for k, v in enumerate(variants) if i.variants & (1 << k)])
               for i in items])
    save(args.out / "report.json", report)
    print(f"{len(items)} parts, {len(poses)} poses, {len(checks)} unique exact checks, "
          f"{len(issues)} hardware mismatches", flush=True)
    counts = Counter(dict.fromkeys(("hard", "review", "info", "clear", "error"), 0))
    codes, channels, worst, methods = Counter(), defaultdict(Counter), {}, Counter()
    hits = written = 0
    tasks = (check.task() for check in checks)
    measurements = evaluate(geometry, tasks, args.jobs, args.cache)
    for n, (check, (data, hit)) in enumerate(zip(checks, measurements, strict=True), 1):
        hits += hit
        level, code = classify(check, items, data, limits)
        counts[level] += 1
        codes[code] += 1
        methods[data.get("method", "error")] += 1
        involved = {items[check.i].channel, items[check.j].channel}
        for ch in (involved - {"rigid"}) or {"rigid"}:
            channels[ch][level] += 1
        for s in check.poses:
            for v in check.variants:
                stats = coverage[poses[s].name][v]
                per_pose = stats["counts"]
                per_pose[level] = per_pose.get(level, 0) + 1
                if (involved == {"rigid"} and check.relation != "same_link"
                        and check.interface != "motor_running" and "gap_mm" in data):
                    motion = stats["moving_rigid"]
                    best = motion["nearest_exact"]
                    if best is None or data["gap_mm"] < best["gap_mm"]:
                        motion["nearest_exact"] = dict(
                            a=items[check.i].part.name, b=items[check.j].part.name,
                            gap_mm=data["gap_mm"])
        if level != "clear" or args.all_results or n == 1:
            row = finding(check, items, poses, data, level, code)
            stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
            written += 1
            if level in {"hard", "error", "review"}:
                key = (level, check.i, check.j)
                severity = (row.get("common_mm3") or row.get("common_lower_mm3", 0.),
                            -row.get("gap_mm", 0.))
                if key not in worst or severity > worst[key][0]:
                    worst[key] = (severity, {k: row[k] for k in (
                        "a", "b", "code", "common_mm3", "common_lower_mm3", "gap_mm", "error")
                        if k in row}
                        | {"pose": row["poses"][0], "variants": row["variants"]})
        if n % 100 == 0:
            stream.flush()
            print(f"{n}/{len(checks)} exact, hard {counts['hard']}, review {counts['review']}, "
                  f"errors {counts['error']}, cache hits {hits}", flush=True)
    for per_variant in coverage.values():
        for stats in per_variant.values():
            if stats.get("status") == "unsupported":
                continue
            if not (sum(stats["counts"].values()) == stats["exact"] > 0
                    and stats["broad_rejected"] + stats["exact"] == stats["pairs"]):
                raise RuntimeError("pair accounting mismatch")
            motion = stats["moving_rigid"]
            if motion["pairs"] and not stats["counts"].get("error"):
                nearest = motion["nearest_exact"]
                upper = nearest["gap_mm"] if nearest else None
                lower = min(d for d in (motion["rejected_bound_mm"], upper) if d is not None)
                motion["minimum_gap_interval_mm"] = [lower, upper]
    stream.flush()
    report.update(counts=counts, codes=codes, channels=channels, methods=methods, cache_hits=hits,
                  records=written, elapsed_s=round(time.monotonic() - start, 3),
                  worst={level: [r for _, r in sorted(
                      (value for key, value in worst.items() if key[0] == level),
                      key=lambda value: value[0], reverse=True)[:20]]
                         for level in ("hard", "review", "error")})
    if counts["error"] or report["unsupported"]:
        return "incomplete", 2
    if issues or counts["hard"]:
        return "fail", 1
    if counts["review"] or warnings or coupled:
        return "review", int(args.strict_review)
    return "clear_sampled", 0


def main(argv=None):
    args, limits = arguments(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / "report.json"
    report = dict(schema="hand20.clearance.v1", status="running", profile=args.profile,
                  units=dict(length="mm", volume="mm3", angles="degree"),
                  continuous=False, findings="findings.jsonl")
    save(path, report)
    try:
        with (args.out / report["findings"]).open("w") as stream, TemporaryDirectory(
                dir=args.out, prefix=".posed-") as temp:
            status, result = run(args, limits, report, stream, Path(temp))
        report["status"] = status
    except Exception as exc:
        report.update(status="incomplete", error=f"{type(exc).__name__}: {exc}")
        print(report["error"], file=sys.stderr)
        result = 2
    save(path, report)
    print(f"{report['status']}  {dict(report.get('counts', {}))}  {path}", flush=True)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
