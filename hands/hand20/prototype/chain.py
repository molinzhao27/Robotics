"""Extend the printed joint to the four-axis bench index. See INDEX.md."""
import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np

from build import HERE, Fit, cyl, manifest, mechanism, tab
from handcad.core import place
from handcad.skeleton import delta, drive_frame, joints, pose, sweep

INDEX = [j for j in joints() if j.digit == "index"]
DOWN = {"index_spread_yoke": "+z", "index_mcp_bridge": "-z",
        "index_mcp_arm": "+x", "index_pip_seat": "-x", "index_pip_yoke": "-x",
        "index_dip_arm": "+x", "index_dip_tip": "-z"}


def parts():
    """Use the live slim links, never the flat proof paddle."""
    from handcad import fingers
    records = {p.name: (p.link, p.shape) for p in fingers.build()
               if p.name.startswith("index_") and p.process != "buy"}
    assert records.keys() == DOWN.keys(), "Review finger revision before printing"
    records["seat"] = ("palm", place(tab(), drive_frame(INDEX[0].name)))
    fixed, moving = mechanism(Fit())
    for j in INDEX:
        for group, link in [(fixed, j.parent), (moving, j.child)]:
            for name, shape in group.items():
                records[j.name + "_" + name] = link, place(shape, drive_frame(j.name))
    for joint in ["index_mcp", "index_dip", "index_pip"]:
        a, b, y = {"index_mcp": (-5.25, 8.75, 15.),
                   "index_pip": (-1.65, 4.35, -13.20),
                   "index_dip": (-7.25, 8.75, 15.)}[joint]
        for n, z in enumerate([-2.25, 2.25]):
            link = "index_mcp" if joint == "index_pip" else joint
            records[f"{joint}_splice_{n}"] = link, place(cyl(a, b, 1.75, y, z), drive_frame(joint))
    return records


def poses():
    yield pose("neutral")
    for joint in INDEX:
        for limit in joint.limits:
            if limit:
                for q in sweep({}, {joint.name: limit}, int(np.ceil(abs(limit) / 5)) + 1):
                    if q[joint.name]:
                        yield q
    for target in ("personal", "spread", "rest", "pinch", "fist"):
        yield from list(sweep("neutral", target, 11))[1:]


def verify(records):
    """All pairs at neutral, then reuse already checked relative transforms."""
    seen = set()
    booleans = 0
    samples = []
    for q in poses():
        transforms = delta(q)
        samples.append([round(q[j.name], 4) for j in INDEX])
        solids = {n: place(s, transforms[link]) for n, (link, s) in records.items()}
        bounds = {n: s.BoundingBox() for n, s in solids.items()}
        relative = {(a, b): tuple(np.round((np.linalg.inv(transforms[a]) @ transforms[b])
                                          [:3].ravel(), 8))
                    for a in ("palm", *[j.name for j in INDEX])
                    for b in ("palm", *[j.name for j in INDEX])}
        for a, b in combinations(records, 2):
            left, right = bounds[a], bounds[b]
            if any(getattr(left, k + "max") <= getattr(right, k + "min") + 1e-7 or
                   getattr(right, k + "max") <= getattr(left, k + "min") + 1e-7 for k in "xyz"):
                continue
            key = a, b, relative[records[a][0], records[b][0]]
            if key in seen:
                continue
            seen.add(key)
            booleans += 1
            v = solids[a].intersect(solids[b]).Volume()
            if v > 1e-5:
                raise ValueError(f"Interference {a} {b} {samples[-1]} {v:.6g} mm3")
    return dict(parts=len(records), poses_deg=samples, axes=[j.name for j in INDEX],
                pair_tests=len(samples) * len(records) * (len(records)-1) // 2,
                distinct_aabb_candidates=booleans, volume_threshold_mm3=1e-5,
                physical_test=False)


def build(out):
    records = parts()
    manifest(out, {n: (records[n][1], d) for n, d in DOWN.items()}, "passive_index_slim")
    print("Exported slim links", flush=True)
    results = verify(records)
    (out / "checks.json").write_text(json.dumps(results, indent=2) + "\n")
    print(f"{len(records)} solids, {len(results['poses_deg'])} poses, "
          f"{results['distinct_aabb_candidates']} distinct bounding box candidates")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE / "index")
    build(parser.parse_args().out)
