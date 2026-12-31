"""Run from the HAND20 directory:  python -m verification.assembly --out DIR"""
from __future__ import annotations

from argparse import ArgumentParser
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing
from pathlib import Path
import sys
from time import perf_counter

STUDIES = ("bench_units", "bench_chains", "soldering", "threads", "ear_tips", "spare_digit", "inserts",
           "tail_passage", "loom_slots", "fixed_wires", "wrist_duct", "headers", "mount", "palm", "service")
# Every hand has 20 motors and five digits, so fewer rows means a missing check.
OPTIONAL = ("A4", "D5", "D6")    # Slim only
EXPECTED = {"B4": 20, "D0": 5, "A2": 20, "A3": 80, "B1": 20, "B2": 100, "D1": 5, "D2": 10, "F2": 20}
STAGES = {
    "A1": "Link body, screws and laps", "A2": "Motor into its seat", "A3": "Ear screws",
    "B1": "Link onto the motor output", "B2": "Rotor screws", "B3": "Taps and looms from behind",
    "A4": "Printed cheek after ear screws", "B4": "Open motor backs, no wires",
    "F1": "Thread engagement", "F2": "Ear screw tips, whole range",
    "D0": "Whole digit past its neighbours",
    "C0": "Heat-set inserts", "C1": "Board onto palm", "C2": "Board screws",
    "D1": "Whole digit onto palm", "D2": "Digit mounting screws", "D3": "Fixed palm wires & lay-in",
    "D4": "Plug passage behind base motor", "D5": "Plug through the loom opening",
    "D6": "Wrist duct plug passage", "D7": "Header lever access, guard off",
    "S2": "Digit & plug service, guard on", "E1": "Guard", "E2": "Guard screws",
    "E3": "Cuff screws", "S1": "Screws on a removed digit",
}
_study = None


def dump(report):
    """JSON with one row per line, so revisions can be compared with diff."""
    lines = []
    for key, value in report.items():
        if isinstance(value, list) and value:
            rows = ",\n".join("  " + json.dumps(r) for r in value)
            lines.append(f"{json.dumps(key)}: [\n{rows}\n]")
        else:
            lines.append(f"{json.dumps(key)}: {json.dumps(value)}")
    return "{\n" + ",\n".join(lines) + "\n}\n"


def _run(name):
    start = perf_counter()
    _study.rows = []
    rows = getattr(_study, name)()
    print(f"  {name} {perf_counter() - start:.0f} s", file=sys.stderr, flush=True)
    return rows if name == "service" else _study.rows


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.cwd(), help="directory that holds handcad/")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--design", choices=("baseline", "slim"), default="baseline")
    parser.add_argument("--modules", nargs="+", help="partial hand. Never reported as a full pass")
    parser.add_argument("--label", default="", help="revision name for the report")
    parser.add_argument("--cache", type=Path, help="reuse built solids for an unchanged revision")
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args()
    root = args.root.resolve()
    old = args.out / "report.json"
    if old.exists() and json.loads(old.read_text()).get("design") != args.design:
        parser.error(f"{old} belongs to another design. Use one --out per design.")
    sys.path.insert(0, str(root))
    from .model import Hand
    from .plan import Study

    global _study
    _study = Study(Hand(root, args.cache, args.design, args.modules))
    hand = _study.h
    if args.jobs > 1:
        with ProcessPoolExecutor(args.jobs, multiprocessing.get_context("fork")) as pool:
            results = dict(zip(STUDIES, pool.map(_run, STUDIES), strict=True))
    else:
        results = {name: _run(name) for name in STUDIES}
    service = results.pop("service")
    rows = sorted((r for part in results.values() for r in part), key=lambda r: r["stage"])
    loops = _study.deadlocks(service)
    build = [r for r in rows if r["stage"][0] != "S"]
    count = Counter(r["stage"] for r in rows)
    missing = {s: [count[s], n] for s, n in EXPECTED.items() if count[s] != n}
    missing.update({s: [0, None] for s in STAGES if not count[s] and s not in OPTIONAL})
    clear = all(r["status"] == "ok" for r in build)
    partial = missing or hand.absent
    verdict = ("PASS" if clear else "REVIEW") if not partial else (
        "INCOMPLETE, checked steps clear" if clear else "INCOMPLETE, checked steps need review")
    report = {"schema": "hand20.assembly.v1", "design": args.design, "label": args.label, "revision": hand.rev,
              "parts": len(hand.items), "staged_build": verdict, "modules": hand.modules,
              "absent_modules": hand.absent, "missing_checks": missing, "sources": hand.files,
              "steps": rows, "service_in_place": service, "in_place_deadlocks": loops}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "report.json").write_text(dump(report))

    print(f"{args.label or 'unlabelled'}  revision {hand.rev}  {len(hand.items)} parts")
    if hand.absent:
        print("NOT IN THIS RUN:", ", ".join(hand.absent))
    for stage, title in sorted(STAGES.items()):
        some = [r for r in rows if r["stage"] == stage]
        count = Counter(r["status"] for r in some)
        radii = [r["free_radius"] for r in some if r.get("free_radius") is not None]
        gaps = [r["least_gaps"][0] for r in some if r.get("least_gaps")]
        note = f"  least free radius {min(radii):.2f}" if radii else ""
        if gaps:
            g = min(gaps)
            note += f"  least gap {g[0]:.2f} {g[2]} / {g[3]}"
        engaged = [r["engaged"] for r in some if "engaged" in r]
        if stage == "F2" and some:
            note = "  least running gap {:.2f} nominal, {:.2f} with the longest screw, {:.2f} at the proud limit".format(
                *(min(r[k] for r in some) for k in ("running_gap", "running_gap_longest", "running_gap_at_limit")))
        elif engaged:
            note += f"  least engaged {min(engaged):.2f}, least room past tip {min(r['past_tip'] for r in some):.2f}"
            note += f" ({min(r['past_tip'] - r['length_tolerance'] for r in some):.2f} with the longest screw)"
        print(f"{stage} {title:32} {dict(count) or 'NOT CHECKED'}{note}")
    shown = Counter()
    for r in rows:
        if r["status"] != "ok":
            shown[r["stage"]] += 1
            if shown[r["stage"]] > 6:
                continue
            print(f"  {r['stage']} {r['status']} {r.get('screw') or r['part']} "
                  f"{r.get('free_radius', r.get('engaged', ''))} {r.get('past_tip', '')} {r['blockers'][:3] or r.get('fits', '')}")
        if r.get("handle_hits"):
            print(f"  {r['stage']} handle near {r['screw']}: {r['handle_hits'][:3]}")
    print("  (up to six per stage, the rest are in report.json)")
    count = Counter((r["screw"].rsplit("_screw", 1)[0].rsplit("_", 1)[-1], r["status"]) for r in service)
    print("In place, whole hand:", {" ".join(k): v for k, v in sorted(count.items())})
    for loop in loops:
        print(f"Building part by part on the palm deadlocks across {len(loop['steps'])} steps:")
        print("   " + "\n   ".join(loop["cycle"]))
    for stage, (got, want) in sorted(missing.items()):
        print(f"  {stage} {STAGES[stage]}: {got} checks, expected {want or 'some'}")
    print(f"Staged build ({args.design}):", verdict)
    return {"PASS": 0, "REVIEW": 1}.get(verdict, 2)


if __name__ == "__main__":
    raise SystemExit(main())
