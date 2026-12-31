"""Check the exported WF1 STEP files against the actual HAND20 palm solids.

    python check.py --profile slim [--hand PATH_TO_HAND20]    # or baseline

The palm, insert positions, pilots, cable duct and looms are measured from
solids built by the hand sources. Nothing here is a strength or load test.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import itertools
import json
import math
import signal
import sys
import time
from importlib import import_module
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.wrist import fixture as fx  # noqa: E402

UP = cq.Vector(0, 1, 0)
RESULTS: dict = {}
FAILED: list = []


def record(name, ok, **values):
    RESULTS[name] = {"pass": bool(ok), **values}
    if not ok:
        FAILED.append(name)
    print(f"{time.process_time():5.1f}s", "ok  " if ok else "FAIL", name, values, flush=True)


def cyl(x, z, d, y0, y1):
    return cq.Solid.makeCylinder(d/2, y1-y0, cq.Vector(x, y0, z), UP)


def box(width, y, depth, x=0., z=0.):
    return cq.Workplane("XY").box(width, y[1]-y[0], depth).translate((x, sum(y)/2, z)).val()


def common(a, b):
    return a.intersect(b).Volume()


def gap(a, b):
    return float(a.distance(b))


def bores(shape, radius, tol=0.02):
    """Axes (x, z) and y range of y-parallel cylinders of one radius."""
    found = {}
    for face in shape.Faces():
        if face.geomType() != "CYLINDER":
            continue
        c = BRepAdaptor_Surface(face.wrapped).Cylinder()
        d, p = c.Axis().Direction(), c.Axis().Location()
        if abs(c.Radius()-radius) > tol or abs(abs(d.Y())-1) > 1e-6:
            continue
        b, key = face.BoundingBox(), (round(p.X(), 3), round(p.Z(), 3))
        lo, hi = found.get(key, (1e9, -1e9))
        found[key] = min(lo, b.ymin), max(hi, b.ymax)
    return found


def tube(section, bend, y_end, z_end):
    """Loom leaving the duct straight down, one bend, then out over the bar."""
    y0, yc = fx.FACE_Y, y_end + bend
    k = bend * 2**-0.5
    path = (cq.Workplane("YZ").moveTo(y0, 0).lineTo(yc, 0)
            .threePointArc((yc-k, k-bend), (y_end, -bend)).lineTo(y_end, z_end))
    start = cq.Workplane("XZ", origin=(0, y0, 0))
    start = start.circle(section/2) if np.isscalar(section) else start.rect(*section)
    solid = start.sweep(path).val()
    area = math.pi*section**2/4 if np.isscalar(section) else section[0]*section[1]
    want = area*(y0-yc + math.pi*bend/2 + abs(z_end)-bend)
    if abs(solid.Volume()-want) > 1e-3*want:
        raise ValueError("loom sweep is kinked or bends the wrong way")
    return solid


def interface(stand, gauge, frame, inserts):
    axes = []
    for part in inserts:
        found = bores(part.shape, 1.5)
        axes += [(k, v) for k, v in found.items()]
    holes, gauge_holes = bores(stand, fx.M3_HOLE/2), bores(gauge, fx.M3_HOLE/2)
    off = max(min(math.dist(a, h) for h in holes) for a, _ in axes)
    off_g = max(min(math.dist(a, h) for h in gauge_holes) for a, _ in axes)
    record("insert_axes_match", len(axes) == 4 and len(holes) == 4 and off < .01 and off_g < .01,
           palm_axes_xz=[a for a, _ in axes], worst_offset_mm=round(off, 4),
           gauge_offset_mm=round(off_g, 4), radial_play_mm=(fx.M3_HOLE-3)/2)

    faces = [f for f in frame.Faces() if f.geomType() == "PLANE"
             and abs(f.Center().y-fx.FACE_Y) < 1e-6]
    b = faces[0].BoundingBox()
    size = [round(b.xlen, 3), round(b.zlen, 3)]
    record("arm_face_measured", len(faces) == 1 and size == [fx.FACE_W, fx.FACE_D],
           size_mm=size, face_y=fx.FACE_Y, land_area_mm2=round(faces[0].Area(), 1))

    touch = common(stand.translate(cq.Vector(0, .02, 0)), frame) / .02
    each = [round(common(stand.translate(cq.Vector(0, .02, 0)).intersect(
        cyl(*a, 12, fx.FACE_Y-1, fx.FACE_Y+1)), frame)/.02, 1) for a, _ in axes]
    record("seats_without_clash", common(stand, frame) < 1e-3 and min(each) > 40,
           overlap_mm3=round(common(stand, frame), 5), contact_area_mm2=round(touch, 1),
           contact_within_d12_of_each_screw_mm2=each)
    turned = stand.rotate(cq.Vector(), cq.Vector(0, 1, 0), 180)
    record("also_fits_turned_180", common(turned, frame) < 1e-3)
    return [a for a, _ in axes], [v for _, v in axes]


def fasteners(stand, frame, inserts, axes, ranges):
    head_top = fx.UNDER_Y - fx.WASHER_T
    length = min(hi for _, hi in ranges) - max(lo for lo, _ in ranges)
    pilots = bores(frame, 2.0)
    pilot = min(hi-lo for (x, z), (lo, hi) in pilots.items()
                if min(math.dist((x, z), a) for a in axes) < .01)
    # Screw length ISO 4762 js15, washer and deck print allowance.
    lo, hi = fx.REACH - (.35+.05+.3), fx.REACH + (.35+.05+.3)
    record("thread_reach", lo >= length and hi <= pilot-.5,
           screw="M3x16", nominal_mm=fx.REACH, allowance_range_mm=[round(lo, 2), round(hi, 2)],
           insert_length_mm=round(length, 3), pilot_depth_mm=round(pilot, 3),
           note="full insert length used, 0.5 or more left before the pilot floor")
    wall, metal, washer_gap = 0, 0, []
    for a in axes:
        shank = cyl(*a, 3.0, head_top, head_top+fx.SCREW_L)
        head = cyl(*a, fx.HEAD_D, head_top-fx.HEAD_H, head_top)
        washer = cyl(*a, fx.WASHER_D, head_top, fx.UNDER_Y)
        wall += common(shank, stand) + common(head, stand) + common(washer, stand)
        wall += common(shank, frame)
        metal += sum(common(shank, p.shape) for p in inserts)
        ring = cyl(*a, fx.WASHER_D, fx.UNDER_Y, fx.UNDER_Y+.02).cut(
            cyl(*a, fx.M3_HOLE, fx.UNDER_Y, fx.UNDER_Y+.02))
        washer_gap.append(round(common(ring, stand)/ring.Volume(), 4))
    record("screws_seat", wall < 1e-3 and metal < 1e-3 and min(washer_gap) > .995,
           overlap_mm3=round(wall+metal, 5), washer_supported_fraction=washer_gap)


def drivers(stand, axes):
    socket = fx.UNDER_Y - fx.WASHER_T - 1.5
    gaps = []
    below = stand.intersect(box(400, (fx.BENCH_Y-1, fx.UNDER_Y-5), 80))
    for a in axes:
        shank = cyl(*a, 8.0, socket-75, socket)
        handle = cyl(*a, 30.0, socket-75-100, socket-75)
        gaps.append(round(min(gap(shank, below), gap(handle, below)), 2))
    record("straight_driver_off_bench", min(gaps) > 2, shank="D8 x 75, then D30 handle",
           smallest_gap_below_deck_mm=gaps)

    # ISO 2936 2.5 mm L-key, 18 short and 56 long, on the bench with a loom in.
    loom = tube(9.0, 22.0, fx.BAR_Y[1]+4.6, -45.0)
    knee, free = socket-18+1.25, []
    if common(loom, box(40, (knee-4, knee+4), 80)) - math.pi*4.5**2*8 > 1:
        raise ValueError("the loom already bends at key height")
    loom = cyl(0, 0, 9.0, knee-4, knee+4)
    legs = stand.intersect(box(400, (knee-4, knee+4), 80))
    for x, z in axes:
        row = []
        for deg in range(0, 360, 10):
            t = math.radians(deg)
            arm = cq.Solid.makeCylinder(1.45, 56, cq.Vector(x, knee, z),
                                        cq.Vector(math.cos(t), 0, math.sin(t)))
            if min(gap(arm, legs), gap(arm, loom)) > .5:
                row.append(deg)
        runs, best = set(row), 0
        for start in row:
            n = 0
            while n < 36 and (start + 10*n) % 360 in runs:
                n += 1
            best = max(best, 10*(n-1))
        free.append(best)
    record("l_key_on_bench", min(free) >= 60, key="2.5 mm, 18 x 56",
           widest_free_swing_deg=free, height_over_bench_mm=round(knee-fx.BENCH_Y, 1),
           screw_drop_needed_mm=fx.SCREW_L+fx.HEAD_H,
           screw_drop_available_mm=round(fx.UNDER_Y-fx.BENCH_Y, 1))


def cables(stand, frame, looms):
    b = [f for f in frame.Faces() if f.geomType() == "PLANE"
         and abs(f.Center().y-fx.FACE_Y) < 1e-6][0]
    mouths = [w.BoundingBox() for w in b.innerWires()]
    mouth = next(m for m in mouths if abs(m.center.x) < .01 and abs(m.center.z) < .01)
    duct = cq.Workplane("XY").box(mouth.xlen, fx.DECK+2, mouth.zlen).translate(
        (0, fx.FACE_Y-fx.DECK/2, 0)).val()
    record("duct_unobstructed", common(duct, stand) < 1e-6,
           duct_mm=[round(mouth.xlen, 3), round(mouth.zlen, 3)],
           gap_to_slot_mm=round(gap(duct, stand), 3))
    ends = [p.shape.intersect(box(60, (fx.FACE_Y-1, fx.FACE_Y+.5), 40)).BoundingBox()
            for p in looms]
    width = round(max(e.xmax for e in ends)-min(e.xmin for e in ends), 2) if ends else None
    out = {}
    for label, section in (("round_9", 9.0), ("flat_14.5x3", (14.5, 3.0))):
        half = section/2 if np.isscalar(section) else section[1]/2
        path = tube(section, 22.0, fx.BAR_Y[1]+half+.1, -45.0)
        out[label] = round(gap(path, stand.intersect(
            box(400, (fx.BAR_Y[1]+.05, fx.FACE_Y+1), 80))), 2)
        if common(path, stand) > 1e-3:
            out[label] = -1.0
    record("cable_path", min(out.values()) > 2,
           hand_loom_width_at_face_mm=width, centreline_bend_radius_mm=22,
           gap_to_deck_and_legs_mm=out,
           note="envelopes only, the real loom and its bend limit are unknown")
    lift = cq.Workplane("XY").box(16, 60, 40).translate((0, fx.FACE_Y-29, 20)).val()
    record("loom_lifts_out_front", common(lift, stand) < 1e-6, clear_width_mm=16)
    straps = [(-5., 5.), (-15., 15.)]
    y0, y1 = fx.BAR_Y
    worst = 0
    for x0, x1 in straps:
        for x in (x0, x1):
            worst += common(cq.Workplane("XY").box(2, y1-y0+4, 5).translate(
                (x, (y0+y1)/2, sum(fx.STRAP_Z)/2)).val(), stand)
    under = cq.Workplane("XY").box(34, 2, 5).translate(
        (0, y0-1.1, sum(fx.STRAP_Z)/2)).val()
    record("strap_threads", worst < 1e-6 and common(under, stand) < 1e-6,
           strap_mm=[5, 2], space_below_bar_mm=fx.BAR_LIFT)


def clamps(stand, low_y):
    pads, room = [], low_y - fx.FOOT_Y
    above = stand.intersect(box(400, (fx.FOOT_Y+.05, fx.FACE_Y+1), 80))
    for s in (-1, 1):
        seat = cyl(s*fx.BOLT_X, fx.BOLT_Z, 30, fx.FOOT_Y+.01, low_y)
        pads.append(round(gap(seat, above), 2))
    record("clamp_room", min(pads) > 1 and room > 45, pad_mm=30, gap_to_leg_mm=pads,
           free_height_over_foot_mm=round(room, 1), upper_jaw_allowed_mm=45,
           throat_needed_mm=round(fx.FRONT-fx.BOLT_Z+15, 1))
    bolt = [round(gap(cyl(s*x, fx.BOLT_Z, 6.35, fx.BENCH_Y-5, fx.FOOT_Y+5), stand), 2)
            for s in (-1, 1) for x in (62.5, 63.5)]
    record("bench_bolts", min(bolt) > 0, size="M6 at 125 or 1/4 in at 127",
           smallest_gap_mm=bolt)


def folds(module, digits, steps=5):
    """Every combination of evenly spaced joint angles, one digit at a time."""
    for digit in digits:
        chain = [j for j in module.joints() if j.digit == digit]
        for q in itertools.product(*(np.linspace(*j.limits, steps) for j in chain)):
            yield digit, chain, dict(zip((j.name for j in chain), map(float, q)))


def envelope(slim):
    """Lowest hand geometry off the wrist, over individually sampled digits.

    Only the thumb comes near. Its baseline links are tessellated. Fingers and
    all Slim digits use joint centres less 12 and tip landmarks less 8.
    """
    def estimate(module, digits):
        return round(min(min([module.drive_frame(j.name, q)[1, 3]-12 for j in chain]
                             + [float(np.ravel(module.tips(q)[d])[1])-8])
                         for d, chain, q in folds(module, digits)), 1)
    if slim:
        from slim import profile
        low = estimate(profile, profile.DIGITS)
        return low, {"slim_estimate_y": low}

    from handcad import assembly, skeleton
    points = {}
    for p in assembly.collect("mechanism", ("thumb", "drives", "transmission")):
        if not p.link.startswith("thumb"):
            continue
        b = p.shape.BoundingBox()
        if b.DiagonalLength < 8:
            v = itertools.product((b.xmin, b.xmax), (b.ymin, b.ymax), (b.zmin, b.zmax))
        else:
            v = (q.toTuple() for q in p.shape.tessellate(.5, .6)[0])
        points.setdefault(p.link, []).extend((*q, 1.) for q in v)
    points = {k: np.array(v) for k, v in points.items()}
    low, at = 1e9, None
    for _, chain, q in folds(skeleton, ("thumb",)):
        d = skeleton.delta(q)
        for j in chain:
            w = points[j.name] @ d[j.name].T
            i = w[:, 1].argmin()
            if w[i, 1] < low:
                low, at = float(w[i, 1]), w[i, :3].round(1).tolist()
    fingers = estimate(skeleton, skeleton.FINGERS)
    return min(low, fingers), {"thumb_solids": {"y": round(low, 1), "at_xyz": at},
                               "fingers_estimate_y": fingers}


def lean(stand, root):
    """How little it takes to tip the stand when nobody has clamped it."""
    table = root/"engineering/loads/wrist.csv"
    if not table.is_file():
        RESULTS["unclamped_lean"] = {"pass": None, "status": "NOT RUN, no wrist.csv"}
        return
    c, m = stand.Center(), stand.Volume()*1.23e-6
    worst, mass = 90., 0.
    for row in csv.DictReader(table.open()):
        mass = float(row["mass_kg"])
        z = (mass*1000*float(row["z_m"]) + m*c.z)/(mass+m)
        y = (mass*1000*float(row["y_m"]) + m*c.y)/(mass+m) - fx.BENCH_Y
        worst = min(worst, math.degrees(math.atan2(min(fx.FRONT-z, z-fx.BACK), y)))
    RESULTS["unclamped_lean"] = {"pass": None, "tips_over_at_deg": round(worst, 1),
        "hand_kg": round(mass, 3), "solid_stand_kg": round(m, 3),
        "note": "information. bare baseline estimate, no covers or cable pull. always clamp"}
    print("info unclamped_lean", RESULTS["unclamped_lean"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hand", type=Path, default=HERE.parents[1])
    parser.add_argument("--profile", choices=("baseline", "slim"), default="baseline")
    parser.add_argument("--out", type=Path, help="default check_PROFILE.json beside this file")
    parser.add_argument("--timeout", type=int, default=300)
    args = parser.parse_args()
    slim = args.profile == "slim"
    package = args.hand/("slim" if slim else "handcad")
    if not (package/"palm.py").is_file():
        parser.error(f"no {package}/palm.py. Pass --hand with the HAND20 source folder")
    signal.alarm(args.timeout)
    sys.path.insert(0, str(args.hand.resolve()))
    used = [package/n for n in ("palm.py", "electronics.py", "skeleton.py", "profile.py",
                                "architecture/profile.json") if (package/n).is_file()]
    before = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in used}
    parts = import_module(f"{package.name}.palm").build()
    if (package/"electronics.py").is_file():
        items = import_module(f"{package.name}.electronics").build()
        looms = [p for p in items if p.name in {f"loom_j{i}" for i in range(1, 6)}]
    else:
        looms = []

    stand, gauge = (cq.importers.importStep(str(HERE/f"step/{n}.step")).val()
                    for n in ("WF1_stand", "WF1_gauge"))
    frame = next(p.shape for p in parts if p.name == "palm_frame")
    inserts = [p for p in parts if p.name.startswith("palm_arm_") and "insert" in p.name]
    others = [p for p in parts if p.shape.BoundingBox().ymin < fx.FACE_Y+1]
    record("no_part_below_face", sum(common(stand, p.shape) for p in others) < 1e-3,
           parts_at_face=sorted(p.name for p in others),
           lowest_y=round(min(p.shape.BoundingBox().ymin for p in parts), 3))

    axes, ranges = interface(stand, gauge, frame, inserts)
    fasteners(stand, frame, inserts, axes, ranges)
    drivers(stand, axes)
    cables(stand, frame, looms)
    low, lows = envelope(slim)
    clamps(stand, low)
    RESULTS["clamp_room"]["lowest_moving_hand_y"] = lows
    if not slim:
        lean(stand, args.hand)
    changed = [p.name for p in used if hashlib.sha256(p.read_bytes()).hexdigest() != before[p]]
    if changed:
        FAILED.append(f"hand source changed during the run: {changed}")
    report = {"profile": args.profile,
              "result": "FAIL" if FAILED else "PASS, nominal CAD only", "failed": FAILED,
              "checks": RESULTS,
              "hand_sources_sha256": {str(p.relative_to(args.hand)): h for p, h in before.items()}}
    out = args.out or HERE/f"check_{args.profile}.json"
    out.write_text(json.dumps(report, indent=1) + "\n")
    print(args.profile, report["result"], FAILED)
    return bool(FAILED)


if __name__ == "__main__":
    raise SystemExit(main())
