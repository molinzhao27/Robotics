"""Run from hands/hand20 with python -m engineering.spread_support.check."""
import argparse
import json
from math import atan, degrees, pi
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.OSD import OSD_ThreadPool

from handcad import assembly, palm, transmission as tr
from handcad.core import place
from handcad.skeleton import CONFIG, FINGERS, POSES, delta, tips
from .concept import BOLTS, LAND, ORIGIN, SEAT, YOKE, Design, build, cylinder, journal


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def bounds(shape):
    b = shape.BoundingBox()
    return np.array([[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]])


def displaced(box, transform):
    centre = transform[:3, :3] @ box.mean(axis=0) + transform[:3, 3]
    half = abs(transform[:3, :3]) @ ((box[1] - box[0]) / 2)
    return np.array([centre - half, centre + half])


def lower(a, b):
    return max((a[0] - b[1]).max(), (b[0] - a[1]).max())


def clearance(a, b, label):
    gap = a.distance(b)
    if gap < 1.e-6:
        volume = sum(s.Volume() for s in a.intersect(b).Solids())
        require(volume < 1.e-6, f"{label} overlap {volume} mm³")
    return round(gap, 5)


def swing(stock, kit):
    # Compare only pairs involving changed hardware. Work in the first
    # part's frame so identical relative placements need one exact query.
    rest = [p for n, p in stock.items() if n not in (SEAT, YOKE)]
    boxes = {p.name: bounds(p.shape) for p in kit + rest}
    poses = {name: name for name in POSES}
    poses.update({f"bank_{a}": {f"{f}_spread": a for f in FINGERS}
                  for a in range(-18, 19, 3)})
    exact = contacts = 0
    seen, closest = set(), {}
    special = {}
    for name, pose in poses.items():
        motion = delta(pose)
        for i, a in enumerate(kit):
            rel = {link: np.linalg.inv(motion[a.link]) @ t for link, t in motion.items()}
            for b in kit[i+1:] + rest:
                t = rel[b.link]
                # Normalise signed zero and collapse motion-equivalent samples.
                key = (a.name, b.name, tuple(t.ravel().round(9)))
                if key in seen:
                    continue
                seen.add(key)
                probe = b.name in ("loom_middle_spread", "index_spread_yoke", "ring_spread_yoke")
                extra = probe and name == "neutral" and a.name in ("trial_yoke", "trial_carrier", "trial_bridge")
                if not extra and lower(boxes[a.name], displaced(boxes[b.name], t)) > 1.0:
                    continue
                label = a.name + "/" + b.name
                gap = clearance(a.shape, place(b.shape, t), (label, name))
                if extra:
                    special[label] = gap
                exact += 1
                contacts += int(gap == 0)
                if gap <= 1.0 and (label not in closest or gap < closest[label][0]):
                    closest[label] = [gap, name]
    return dict(samples=list(poses), exact_distances=exact, zero_distance_booleans=contacts,
                neutral_spot_checks_mm=special, minima_within_1_mm=closest)


def access(kit, d):
    carrier, arm, cap, sleeve, *_ = [p.shape for p in kit]

    def lane(xy, z):
        return cylinder(1.5, z, z+40, xy).translate(ORIGIN)

    def test(tools, obstacles):
        return min(clearance(tool, obj, "tool") for tool in tools for obj in obstacles)

    # Drive +Z is hand -X. Head recesses themselves excluded.
    rotor = [lane((-z, y), LAND + tr.HEAD_HEIGHT) for y, z in tr.HOLES]
    tab = [lane((-z, y), 1.95) for y, z in palm.SEAT_YZ]
    top = [lane(p, d.top-d.recess+tr.HEAD_HEIGHT) for p in BOLTS]
    return dict(rotor_vs_carrier_and_arm=test(rotor, [carrier, arm]),
                tab_vs_carrier_and_arm=test(tab, [carrier, arm]),
                bridge_vs_cap_and_sleeve=test(top, [cap, sleeve]))


def envelope(kit, d):
    # The C handoff defines a lower bound on clearance, not an actual shell.
    # Test how much of the cap lies above that plane outside its service hole.
    plane = 13.7
    roof = cq.Solid.makeBox(40, 40, 10, (-20, -20, plane)).cut(
        cylinder(8, plane-.1, plane+11)).translate(ORIGIN)
    excess = kit[2].shape.intersect(roof).Volume()
    return dict(world_top=round(ORIGIN[2]+d.top, 4), minimum_inner_world=round(
        ORIGIN[2]+d.top+.8, 4), height_over_C_assumed_plane=round(d.top-plane, 4),
        bridge_above_plane_outside_16_opening_mm3=round(excess, 3))


def loads(d):
    reach = float(tips()["middle"][1] - ORIGIN[1])
    moment = 5*reach
    length = d.thickness - .30
    centre = d.bottom + length/2
    values = []
    for span in (4., centre-tr.ROTOR_X, 8.):
        reaction = moment/span
        values.append(dict(assumed_span_mm=round(span, 3),
                           radial_N=round(reaction, 2),
                           mean_projected_MPa=round(reaction/(2*d.radius*length), 2),
                           pin_bending_MPa=round(4*reaction*(centre-LAND)/(pi*d.radius**3), 2),
                           centre_gap_angle_deg=round(degrees(atan(d.gap/span)), 4)))
    return dict(reach_mm=round(reach, 3), tipping_Nmm=round(moment, 3),
                mcp_Nmm=round(5*(reach-CONFIG["spread_offset"]), 3), full_moment_sensitivity=values)


def tilt(kit, d):
    # Deliberately force interference about a *hypothetical* flange pivot.
    # Only the journal moves. Positive overlap means contact would intervene.
    pivot = (0, 0, tr.ROTOR_X)
    sleeve = kit[3].shape.translate(tuple(-v for v in ORIGIN))
    result = {}
    for angle in (0., .20, .24, .30):
        pin = journal(d).rotate(pivot, (1, 0, tr.ROTOR_X), angle)
        result[str(angle)] = dict(gap_mm=round(pin.distance(sleeve), 6),
                                  overlap_mm3=round(pin.intersect(sleeve).Volume(), 6))
    require(result["0.24"]["gap_mm"] > 0 and result["0.3"]["overlap_mm3"] > 0,
            "Default journal should catch between 0.24 and 0.30 degrees")
    return result


def export(kit, out):
    out.mkdir(parents=True, exist_ok=True)
    target = out / "middle_trial.step"
    assy = cq.Assembly(name="optional_middle_only")
    for part in kit:
        assy.add(part.shape, name=part.name, color=cq.Color(part.color))
    assy.export(str(target))
    solids = cq.importers.importStep(str(target)).solids().vals()
    require(len(solids) == len(kit) and all(s.isValid() for s in solids), "STEP topology")
    return len(solids)


def main():
    OSD_ThreadPool.DefaultPool_s(2)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    stock = {p.name: p for p in assembly.collect()}
    d = Design()
    kit = build(stock, d)
    require(all(p.shape.isValid() and len(p.shape.Solids()) == 1 for p in kit), "BRep")
    result = dict(stock_records=len(stock), step_solids=export(kit, args.out),
                  access_mm=access(kit, d), dorsal_mm=envelope(kit, d),
                  static=loads(d), imposed_tilt_deg=tilt(kit, d))
    require(min(result["access_mm"].values()) > 0, "Driver clearance")
    print(result, flush=True)
    result["swing"] = swing(stock, kit)
    report = args.out / "check.json"
    report.write_text(json.dumps(result, indent=2) + "\n")
    print(report)


if __name__ == "__main__":
    main()
