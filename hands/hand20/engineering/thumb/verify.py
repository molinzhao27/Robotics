"""Measure the actual HAND20 thumb in mm and degrees.

Run as python -m engineering.thumb.verify from hands/hand20. Use --assembly
for the slower check of each experimental reach against the whole mechanism.
No named pose or shared frame is changed.
"""
from __future__ import annotations

import argparse
import json
from collections import Counter
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from handcad import mounts, skeleton as sk, transmission
from handcad.core import place
from verification.clearance import geometry, model, pairs


# Revisit the four packaging study targets on the actual curved terminals.
# Each row is finger, thumb, then an optional closer finger MCP angle.
_REACH = {
    'index':  ((0, 18, 49, 76),  (33, 11, 0, 0), 18.95),
    'middle': ((0, 22, 55, 77),  (48, 13, 0, 0), 23.45),
    'ring':   ((0, 22, 55, 80),  (64, 11, 0, 0), 24.20),
    'little': ((18, 29, 57, 69), (85, 9, 9, 0),  30.65),
}


def reaches():
    """Two approach distances per digit. Hold the other three fingers fixed."""
    for digit, (finger, thumb, close) in _REACH.items():
        angles = {d: (0, 15, 20, 10) for d in sk.FINGERS}
        angles.update({digit: finger, 'thumb': thumb})
        q = sk.pose(dict(zip(sk.JOINTS, (a for d in sk.DIGITS for a in angles[d]),
                             strict=True)), check_limits=True)
        yield digit, q, sk.pose({**q, f'{digit}_mcp': close}, check_limits=True)


def _approach(parts, finger, q):
    """Separate landmark and palmar directions from actual trim-face witnesses."""
    frames = sk.frames(q)
    link = f'{finger}_dip'
    grip, core, opposing = (parts[name].posed(q).shape for name in
                            ('thumb_ip_grip', 'thumb_ip_tip', f'{link}_tip'))
    touch = geometry.measure(grip, opposing)
    rigid = geometry.measure(core, opposing)
    tips = sk.tips(q)
    query = BRepExtrema_DistShapeShape(grip.wrapped, opposing.wrapped)
    if not query.IsDone() or not query.NbSolution():
        raise RuntimeError('No grip-to-finger distance witness')

    def angle(a, b):
        return float(np.degrees(np.arccos(np.clip(a @ b, -1., 1.))))

    points, normals, supports = [], [], []
    for name, surface, point in (
        ('thumb_ip', query.SupportOnShape1(1), query.PointOnShape1(1)),
        (link, query.SupportOnShape2(1), query.PointOnShape2(1)),
    ):
        p = point.Coord()
        face = cq.Shape.cast(surface)
        points.append((np.linalg.inv(frames[name]) @ [*p, 1])[:3].tolist())
        supports.append(face.ShapeType())
        if isinstance(face, cq.Face):
            normals.append(np.array(face.normalAt(p).toTuple()))
    return {
        'landmark_gap_mm': float(np.linalg.norm(tips['thumb'] - tips[finger])),
        'palmar_axes_deg': angle(frames['thumb_ip'][:3, 2], frames[link][:3, 2]),
        'grip_gap_mm': touch['gap_mm'], 'grip_common_mm3': touch['common_mm3'],
        'core_gap_mm': rigid['gap_mm'], 'core_common_mm3': rigid['common_mm3'],
        'supports': supports, 'local_thumb_finger_mm': points,
        'outward_normals_deg': angle(*normals) if len(normals) == 2 else None,
    }


def _sweep(parts):
    """Run true booleans as well as distances at every integer CMC degree."""
    joint = next(j for j in sk.joints() if j.name == 'thumb_cmc')
    lo, hi = joint.limits
    body = parts['thumb_cmc_yoke']
    results = {}
    for name in ('thumb_opposition_yoke', 'drive_thumb_cmc_stator'):
        fixed = parts[name].shape
        by_angle = {a: geometry.measure(fixed, body.posed({joint.name: a}).shape)
                    for a in range(lo, hi + 1)}
        if any(v['common_mm3'] is None for v in by_angle.values()):
            raise RuntimeError(f'Indeterminate volume during sweep against {name}')
        results[name] = {
            'max_common_mm3': max(v['common_mm3'] for v in by_angle.values()),
            'min_gap_mm': min(v['gap_mm'] for v in by_angle.values()),
            'sentinel_gaps_mm': {a: by_angle[a]['gap_mm'] for a in (lo, 0, 41, 55, 57, hi)},
        }
    return {'limits_deg': [lo, hi], 'samples': hi - lo + 1, 'pairs': results}


def _access(items, q, *, guard=True):
    """40 mm of straight blade, from each actual screw head outwards."""
    delta = sk.delta(q)
    obstacles = {}
    for item in items:
        p = item.part
        if not guard and p.name == 'palm_guard':
            continue
        move = delta[p.link]
        if np.allclose(move, np.eye(4), rtol=0, atol=1e-12):
            obstacles[p.name] = (p.shape, item.box)
        else:
            posed = place(p.shape, move)
            obstacles[p.name] = (posed, geometry.bounds(posed))
    lanes = 0
    results = []
    for joint in (j for j in sk.joints() if j.digit == 'thumb'):
        j = joint.name
        stations = [
            ('ear', -2.25, -1, 1.25, mounts.EAR_YZ),
            ('rotor', 13.15, 1, 1.25, transmission.HOLES),
        ]
        if j == 'thumb_ip':
            stations.append(('tip', -8.35, -1, 1., ((15., -2.25), (15., 2.25))))
        for role, x, sign, r, holes in stations:
            for idx, (y, z) in enumerate(holes, 1):
                key = f'{j}_{role}_screw_{idx}'
                local = cq.Solid.makeCylinder(r, 40., (x, y, z), (sign, 0, 0))
                owner = joint.parent if role == 'ear' else joint.child
                lane = place(local, delta[owner] @ sk.drive_frame(j))
                lo, hi = geometry.bounds(lane)
                lanes += 1
                if key not in obstacles:
                    raise ValueError(f'No screw for {key}')
                for name, (shape, box) in obstacles.items():
                    if name == key or (lo > box[1]).any() or (hi < box[0]).any():
                        continue
                    hit = geometry.measure(lane, shape)
                    if hit['gap_mm'] <= 1e-6:
                        results.append([key, name, hit['common_mm3']])
    return {'lanes': lanes, 'blocked': results}


def _assembly(items, candidates, cache):
    """Check every moving thumb link, including motors, fasteners and loom."""
    samples = [model.Sample(name, q, sk.delta(q)) for name, q in candidates.items()]
    limits = pairs.Limits()
    checks, coverage = pairs.plan(items, ('mechanism',), samples, model.validate_axes(),
                                  limits, focus=('link:thumb_*',))
    values = geometry.evaluate([item.part.shape for item in items],
                               (c.task() for c in checks), jobs=1, cache_path=cache)
    counts, findings = Counter(), []
    for check, (data, _) in zip(checks, values, strict=True):
        level, code = pairs.classify(check, items, data, limits)
        counts[level] += 1
        if level in {'error', 'review', 'hard'}:
            findings.append({
                'samples': [samples[i].name for i in check.poses],
                'pair': [items[k].part.name for k in (check.i, check.j)],
                'level': level, 'code': code, 'gap_mm': data.get('gap_mm'),
                'common_mm3': data.get('common_mm3'), 'error': data.get('error'),
            })
    return {
        'parts': len(items), 'exact_jobs': len(checks), 'counts': dict(counts),
        'pairs_per_pose': {k: v['mechanism']['pairs'] for k, v in coverage.items()},
        'findings': findings,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assembly', action='store_true')
    parser.add_argument('--cache', type=Path, help='Optional clearance pair cache')
    args = parser.parse_args()
    geometry.limit_occt()
    items, _ = model.collect(('mechanism',), None)
    parts = {item.part.name: item.part for item in items}
    moving = [p for p in parts.values() if p.group == 'thumb']
    for p in moving:
        if not BRepCheck_Analyzer(p.shape.wrapped, True, False, True).IsValid():
            raise ValueError(f'Failed exact B-rep validity check for {p.name}')
    guide = geometry.measure(parts['loom_thumb_cmc'].shape, parts['thumb_opposition_yoke'].shape)
    report = {
        'thumb_parts': len(moving), 'guide_gap_mm': guide['gap_mm'],
        'personal_error_mm': {
            name: float(np.linalg.norm(sk.tips(name)['thumb'] -
                                       sk.CONFIG['reference'][key + '_tips']['thumb']))
            for name, key in [('personal', 'straight'), ('rest', 'rest'), ('spread', 'spread')]
        },
        'cmc_sweep': _sweep(parts),
        'pinch': _approach(parts, 'index', sk.pose('pinch')),
        'opposition': {},
    }
    closer = sk.pose('pinch')
    closer['thumb_opposition'] += 2.
    closer['thumb_cmc'] -= 2.
    closer['index_dip'] += 1.75
    report['pinch_closer'] = _approach(parts, 'index', sk.pose(closer, check_limits=True))
    service = sk.pose({'thumb_opposition': -10.}, check_limits=True)
    candidates = {'pinch_closer': closer, 'service': service,
                  'half_service': sk.pose({'thumb_opposition': -5.}, check_limits=True)}
    for digit, q, close in reaches():
        candidates[f'{digit}_approach'] = q
        candidates[f'{digit}_close'] = close
        # Isolated negative control. A small extra bend must intersect the
        # elastomer before reaching the hard core. Never issue it as a command.
        mcp = f'{digit}_mcp'
        over = sk.pose({**close, mcp: close[mcp] + .20}, check_limits=True)
        probe = _approach(parts, digit, over)
        report['opposition'][digit] = {
            'finger_deg': _REACH[digit][0], 'thumb_deg': _REACH[digit][1],
            'closer_mcp_deg': _REACH[digit][2],
            'approach': _approach(parts, digit, q),
            'close': _approach(parts, digit, close),
            'tip_only_overtravel': {
                'extra_mcp_deg': .20, 'grip_common_mm3': probe['grip_common_mm3'],
                'core_gap_mm': probe['core_gap_mm'],
            },
        }
    if args.assembly:
        report['driver_access'] = {
            'neutral': _access(items, 'neutral'),
            'service_without_guard': _access(items, service, guard=False),
        }
        report['assembly'] = _assembly(items, candidates, args.cache)
    print(json.dumps(report, allow_nan=False, indent=2))
    for name, pair in report['cmc_sweep']['pairs'].items():
        if pair['max_common_mm3'] > 1e-6 or pair['min_gap_mm'] < .4:
            raise SystemExit(f'CMC sweep failed against {name}')
    for digit, result in report['opposition'].items():
        probe = result['tip_only_overtravel']
        if not (result['close']['grip_gap_mm'] > 0 and
                probe['grip_common_mm3'] > 1e-6 and probe['core_gap_mm'] > .4):
            raise SystemExit(f'Unexpected {digit} contact sequence')
    if args.assembly:
        counts = report['assembly']['counts']
        blocked = report['driver_access']['service_without_guard']['blocked']
        if counts.get('hard') or counts.get('error') or blocked:
            raise SystemExit('Check thumb assembly findings or tool access')


if __name__ == '__main__':
    main()
