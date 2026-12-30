"""Sample J3 in isolation on exported solids. Run with python -m cad.fold_check."""

import argparse
from pathlib import Path

import numpy as np
from shapely import Polygon

from deskarm import geometry as g

from .clearance import disjoint
from .verify import Check, solid

SEARCH_MM = 6.0
CONTACT_MM = 1e-7  # Coplanar faces can leave roundoff after a frame transform.


def outlines(compare):
    """Compare bed-parallel profiles in the solid web after the 0.50 mm edge break."""
    root = Path(compare).resolve()
    folders = (root, root / "print/stl", root / "talon/print/stl")
    baseline = next(
        (p for p in folders if (p / "06_upper.stl").is_file() or (p / "06_upper_L.stl").is_file()),
        None,
    )
    if baseline is None:
        raise FileNotFoundError(f"No baseline link STLs under {root}")

    def profile(path):
        # The first solid web section has the design outline. Manifold's
        # simplified projection can erase small facets on the long tangent arcs.
        return max(
            (Polygon(loop) for loop in solid(path).slice(0.7).to_polygons()), key=lambda p: p.area
        )

    result = {}
    for name in ("06_upper", "07_forearm"):
        for side in "LR":
            current = f"{name}_{side}"
            ref = baseline / f"{name}.stl"
            old = profile(ref if ref.exists() else baseline / f"{current}.stl")
            new = profile(g.ROOT / "print/stl" / f"{current}.stl")
            error = old.boundary.hausdorff_distance(new.boundary)
            result[current] = dict(
                same=error < 0.01,
                delta_mm2=old.symmetric_difference(new).area,
                hausdorff_mm=error,
            )
    return result


def _returns(cheek):
    # Isolate the inboard ribs for a separate reading, so a closer boss cannot
    # hide their clearance. The complete cheek is always checked as well.
    sign = np.sign(cheek.bounding_box()[1])
    inside = cheek.trim_by_plane((0, -sign, 0), -g.CHEEK + 0.0001)
    for part in inside.decompose():
        box = part.bounding_box()
        if box[0] < g.FORE / 2 < box[3]:
            yield "fore/07_returns", part


def _relative(angle):
    q = g.EXAMPLE.copy()
    q[2] = np.radians(angle)
    f = g.frames(q)
    return (np.linalg.inv(f["upper"]) @ f["fore"])[:3]


def audit(low=None, high=None, *, compare=None):
    """Report sampled minima below SEARCH_MM. Overrides are J3 angles in degrees."""
    lo = round(float(np.degrees(g.LOW[2])), 10) if low is None else low
    hi = round(float(np.degrees(g.HIGH[2])), 10) if high is None else high
    if not -180 <= lo <= hi <= 180:
        raise ValueError("Expected -180 <= low <= high <= 180 degrees")
    # Descend so tied zero gaps report first contact while folding.
    split = min(hi, lo + 6)
    grid = np.r_[np.arange(lo, split, 0.05), np.arange(split, hi, 0.5), hi]
    angles = np.unique(grid.round(10)).tolist()
    check = Check()
    required = {"upper/09_socket", "upper/J3_HX-35HM", "upper/fork_heads", "fore/fork_heads"}
    if missing := required.difference(check.names):
        raise ValueError(f"Missing J3 hardware: {sorted(missing)}")
    if any(
        check.names.count(f"{k}_{s}") != 1
        for k in ("upper/06_upper", "fore/07_forearm")
        for s in "LR"
    ):
        raise ValueError("Expected both cheeks of each white link")
    items = list(zip(check.names, check.shapes))
    upper = [(k, s) for k, s in items if k.startswith("upper/")]
    fore = [(k, s) for k, s in items if k.startswith("fore/")]
    for name, shape in items:
        if name.startswith("fore/07_forearm_"):
            fore.extend(_returns(shape))

    minima = {}
    samples, previous = 0, hi
    while angles:
        angle = angles.pop()
        samples += 1
        before = minima.copy()
        relative = _relative(angle)
        for key, shape in fore:
            moved = shape.transform(relative)
            for name, fixed in upper:
                # Only the motor's own rotating output mates with its body.
                if name == "upper/J3_HX-35HM" and key in ("fore/shaft", "fore/J3_horn"):
                    continue
                pair = f"{name} vs {key}"
                limit = minima.get(pair, (SEARCH_MM,))[0]
                if not limit or disjoint(fixed, moved, limit):
                    continue
                gap = fixed.min_gap(moved, limit)
                if gap <= CONTACT_MM:
                    minima[pair] = 0.0, angle
                elif gap < limit:
                    minima[pair] = gap, angle

        # Replay a coarse interval at fine resolution on first contact.
        if previous - angle > 0.051 and (0.0, angle) in minima.values():
            minima = before
            angles.extend(np.arange(angle, previous - 1e-9, 0.05).round(10).tolist())
            samples -= 1
        else:
            previous = angle

    if not minima:
        raise ValueError("No J3 pairs within search distance. Check the assembly manifest.")
    minima = dict(sorted(minima.items(), key=lambda p: (p[1][0], -p[1][1])))
    pair = next(iter(minima))
    gap, angle = minima[pair]
    return dict(
        samples=samples,
        range_deg=[lo, hi],
        min_gap_mm=gap,
        pair=pair,
        angle_deg=angle,
        pairs={k: dict(gap_mm=d, angle_deg=a) for k, (d, a) in minima.items()},
        outlines=outlines(compare) if compare is not None else {},
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--low", type=float, help="most folded J3 angle, degrees")
    parser.add_argument("--high", type=float, help="least folded J3 angle, degrees")
    parser.add_argument("--compare", type=Path, help="baseline release, talon or STL directory")
    parser.add_argument(
        "--diagnostic", action="store_true", help="report without failing on contact"
    )
    args = parser.parse_args()
    report = audit(args.low, args.high, compare=args.compare)
    print(f"J3 {report['range_deg']}°, {report['samples']} samples, gaps below {SEARCH_MM:g} mm")
    for pair, row in report["pairs"].items():
        print(f"{row['gap_mm']:9.6f} mm at {row['angle_deg']:8.3f}°  {pair}")
    for name, row in report["outlines"].items():
        print(f"{name} outline {row}")
    if not args.diagnostic and (
        report["min_gap_mm"] == 0 or any(not v["same"] for v in report["outlines"].values())
    ):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
