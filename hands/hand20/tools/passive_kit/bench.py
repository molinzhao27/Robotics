"""Inspect the thumb assembly sequence on the 82-body neutral STEP, in millimetres."""
from __future__ import annotations

import argparse
import itertools
from pathlib import Path

import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from .verify import C, E, EPS, P, Q, THUMB, check_inputs, digest, dump, named_solids, require


def tongue_insertions(shapes):
    """Approach each fork in assembly order. Keep the previously fitted hinge stacks."""
    frames = P.frames()
    t1, t2, t3, tip = THUMB
    stacks = {j: [f'thumb_{j}_{kind}' for kind in ('screw', 'nut', 'head_washer')]
              for j in ('ip', 'mcp', 'cmc')}
    sequence = (
        ('thumb_ip', [tip], [t3], 1.),
        ('thumb_mcp', [t3, tip, *stacks['ip']], [t2], 1.),
        ('thumb_cmc', [t1], [t2, t3, tip, *stacks['ip'], *stacks['mcp']], -1.),
    )
    meshes = {n: E.mesh(shapes[n]) for n in [*THUMB, *itertools.chain.from_iterable(stacks.values())]}
    body = {n: Q.solid(m.vertices, m.faces) for n, m in meshes.items()}
    out = {}
    for joint, moving, fixed, sign in sequence:
        offset = frames[joint][:3, 1] * sign
        samples = np.linspace(26., 0., 105)
        hits, start_gap = [], 100.
        for travel in samples:
            for n in moving:
                obj = body[n].translate(tuple(offset * travel))
                for f in fixed:
                    volume = Q.overlap(obj, body[f])
                    if travel == samples[0]:
                        start_gap = min(start_gap, float(obj.min_gap(body[f], 100.)))
                    if volume > EPS:
                        hits.append(dict(travel_mm=float(travel), pair=[n, f], overlap_mm3=round(float(volume), 5)))
        out[joint] = dict(moving=moving, fixed=fixed, from_mm=26., to_mm=0., samples=len(samples),
                          step_mm=.25, toward_seat=(-offset).round(9).tolist(), start_gap_mm=start_gap,
                          interfering_samples=len(hits), first_contact=hits[0] if hits else None)
        print(joint, out[joint])
    return out


def stop_clearance(shapes):
    """Distinguish the 1° stop relief on T2 from the nominal lateral tongue clearance."""
    a, b = (shapes[n] for n in THUMB[1:3])
    frame = P.frames()['thumb_mcp']
    inv = np.linalg.inv(frame)

    def closest(angle):
        world = P.frames(dict(thumb_mcp=angle))['thumb_mcp'] @ inv
        b_at = C.place(b, world)
        finder = BRepExtrema_DistShapeShape(a.wrapped, b_at.wrapped)
        require(finder.IsDone() and finder.NbSolution(), 'missing closest surfaces')
        p, q = (inv @ np.r_[x.Coord(), 1.] for x in (finder.PointOnShape1(1), finder.PointOnShape2(1)))
        return dict(angle_deg=angle, gap_mm=float(finder.Value()), t2_mcp_mm=p[:3].round(6).tolist(),
                    t3_mcp_mm=q[:3].round(6).tolist())

    # The nominal limits are measured from the joint in the frozen profile.
    lo, hi = P._BY_NAME['thumb_mcp'].limits
    relief = C.FIT['stop_past_limit_deg']
    stop_radius = C.FIT['stop_inner'] + C.FIT['stop_gap']
    predicted = float(stop_radius * np.sin(np.radians(relief)))
    samples = [closest(q) for q in (lo, lo + 1., (lo + hi) / 2, hi - 1., hi)]
    return dict(physical_mcp_range_deg=[lo, hi], body='T2 against T3 in the reimported STEP',
                stop_relief_deg=relief, stop_inner_plus_gap_mm=stop_radius,
                predicted_stop_flank_gap_mm=predicted, nominal_tongue_side_gap_mm=C.FIT['side_gap'],
                samples=samples)


def run(kit: Path, out: Path):
    m = check_inputs(kit)
    step = kit / 'assembly_with_hardware.step'
    shapes = named_solids(step)
    require(len(shapes) == 82, 'incomplete STEP')
    data = dict(schema='hand20.passive_kit.bench.v1', assembly_sha256=digest(step),
                profile_sha256=m['profile_sha256'], units='mm', interference_threshold_mm3=EPS,
                insertion=tongue_insertions(shapes), mcp=stop_clearance(shapes))
    print(data['mcp'])
    out.parent.mkdir(exist_ok=True, parents=True)
    dump(out, data)
    require(all(not r['interfering_samples'] and r['start_gap_mm'] > 0 for r in data['insertion'].values()),
            'thumb bench slide contact')
    for r in data['mcp']['samples']:
        expected = (data['mcp']['predicted_stop_flank_gap_mm'] if r['angle_deg'] in data['mcp']['physical_mcp_range_deg']
                    else data['mcp']['nominal_tongue_side_gap_mm'])
        require(abs(r['gap_mm'] - expected) < .0001, 'check MCP flank and tongue relief')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--kit', type=Path, required=True)
    cli.add_argument('--out', type=Path, required=True)
    args = cli.parse_args()
    run(args.kit, args.out)
