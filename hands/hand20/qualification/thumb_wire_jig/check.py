"""Checks on the jig solids. Nominal CAD only.

python -m qualification.thumb_wire_jig.check endpoints --snapshot DIR   # .../out
python -m qualification.thumb_wire_jig.check motion
python -m qualification.thumb_wire_jig.check wires --predicted predicted.npz
python -m qualification.thumb_wire_jig.check views --predicted predicted.npz
python -m qualification.thumb_wire_jig.check collect --out DIR           # results.json from the rest
Add --out DIR to write DIR/<check>.json.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from qualification.thumb_wire_jig import jig
from slim.profile import drive_frame
from slim.wiring import rod, routes, shapes

CONTACT = 2e-3                                    # mm3, overlap that counts as touching only


def endpoints(snapshot: Path):
    """Compare the clamps with the wire ends in the frozen 412-part exports."""
    out = {}
    for variant in ('slim', 'hero'):
        folder = snapshot / variant / 'mechanism'
        m = json.loads((folder / 'manifest.json').read_text())
        part = {p['name']: p for p in m['parts']}['loom_thumb_mcp']
        mesh = trimesh.load(folder / part['stl'])
        mesh.apply_transform(np.array(part['world_from_stl']))
        q = m['joint_degrees']
        world_to_jig = np.eye(4)
        world_to_jig[:3, :3] = jig.J
        mesh.apply_transform(world_to_jig @ np.linalg.inv(drive_frame(jig.JOINT, q)))
        angle, worst = q[jig.JOINT], 0.
        for side, T in (('fixed', np.eye(4)), ('moving', jig.second(angle))):
            C = T @ jig.clamp_frame(side)
            v = (mesh.vertices - C[:3, 3]) @ C[:3, :3]
            for k in range(routes.WIRES):
                y = jig.wire_one_side(side) * -routes.OFFSETS[k]
                want = np.array([shapes.END, y, -routes.WIRE_X])      # drawn end of the straight tail
                near = v[(np.abs(v[:, 0] - want[0]) < .3) & (np.linalg.norm(v[:, 1:] - want[1:], axis=1) < .36)]
                worst = max(worst, float(np.linalg.norm((near.min(0) + near.max(0))[1:] / 2 - want[1:])),
                            abs(float(near[:, 0].max()) - want[0]))
        out[variant] = dict(cmc_degrees=angle, parts=len(m['parts']), skeleton=m['skeleton_sha256'][:12],
                            worst_wire_end_offset_mm=round(worst, 4))
    return out


def _overlaps(a, b):
    """Overlap volumes between two dicts of solids, boxes first."""
    out = {}
    box = {n: s.BoundingBox() for d in (a, b) for n, s in d.items()}
    for n, s in a.items():
        for m, t in b.items():
            p, r = box[n], box[m]
            if n == m or (m in a and n > m) or p.xmin > r.xmax or r.xmin > p.xmax or p.ymin > r.ymax \
                    or r.ymin > p.ymax or p.zmin > r.zmax or r.zmin > p.zmax:
                continue
            v = s.intersect(t).Volume()
            if v > CONTACT:
                out[f'{n} / {m}'] = round(v, 3)
    return out


def motion():
    """Parts and hardware clear at every stop and between, and the arm cannot slip off."""
    hit = {}
    for q in sorted({*jig.STOPS, *range(0, 66, 5)}):
        every = {**jig.assembly(q), **jig.hardware(q)}
        if found := _overlaps(every, every):
            hit[q] = found
    arm, post = jig.solids()['arm'], jig.solids()['fixed_post']
    free = []
    for q in (0, 33, 65):
        a = arm.moved(jig.matrix(jig.turn(q)))
        if a.moved(cq.Location((0, 0, 1.5))).intersect(post).Volume() < .5:
            free.append(f'{q} lifts off')
        for way in range(0, 360, 15):             # must meet the post somewhere on the way out
            d = np.radians(way)
            path = [a.moved(cq.Location((s * np.cos(d), s * np.sin(d), 0))).intersect(post).Volume() for s in (2., 6., 9.)]
            if max(path) < .5:
                free.append(f'{q} slides out at {way}')
    # The arm goes on from below with its post already fitted, then the plate closes it.
    moving = {n: s for n, s in jig.assembly(33).items() if n in ('arm', 'moving_post')}
    moving |= {n: s for n, s in jig.hardware(33).items() if '_moving_' in n}
    way_on = {dz: found for dz in (-1., -3., -5., -6.5) if
              (found := _overlaps({n: s.moved(cq.Location((0, 0, dz))) for n, s in moving.items()}, {'fixed_post': post}))}
    return dict(overlaps=hit, ways_off=free, blocked_when_fitting=way_on)


def _shape_sets(predicted):
    data = np.load(predicted)
    for q in jig.STOPS:
        yield q, 'cad', shapes.crossing(jig.JOINT, q)
        for d in ('opening', 'closing'):
            yield q, d, data[f'{d}_{q}']


def wires(predicted):
    """Free wires against every printed part, and against the real motor seats left off the jig."""
    out = {}
    for q, kind, x in _shape_sets(predicted):
        line = cq.Compound.makeCompound([cq.Wire.makePolygon([cq.Vector(*p) for p in w[2:-2]])
                                         for w in jig.place(x)])
        gap = {n: round(line.distance(s) - routes.OD / 2, 3)
               for n, s in {**jig.assembly(q), **jig.hardware(q)}.items() if 'nut' not in n and n != 'plate'}
        seats = [w for w in routes.obstacles(jig.JOINT, q) if isinstance(w, rod.Can)][2:]
        gap['seat not on jig'] = round(min(float(w.gap(x[:, 2:-2].reshape(-1, 3))[0].min()) for w in seats) - routes.OD / 2, 3)
        out[f'{q} {kind}'] = dict(sorted(gap.items(), key=lambda t: t[1])[:5]) | {'seat not on jig': gap['seat not on jig']}
    return out


def _seen(points, toward, tris):
    """True where nothing printed lies between a point and a far camera."""
    a, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    h = np.cross(toward, e2)
    det = (e1 * h).sum(1)
    ok = np.abs(det) > 1e-9
    a, e1, e2, h, det = a[ok], e1[ok], e2[ok], h[ok], det[ok]
    out = []
    for p in points + toward * (routes.OD / 2 + .02):
        s = p - a
        u = (s * h).sum(1) / det
        c = np.cross(s, e1)
        v = c @ toward / det
        t = (e2 * c).sum(1) / det
        out.append(not ((u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0)).any())
    return np.array(out)


def directions(q):
    """Unit vectors toward the camera. A is straight down, B square to the moving motor back."""
    return dict(A=np.array([0., 0, 1]), B=jig.second(q)[:3, 2])


def flat_radius(x, toward):
    """Smallest radius a perfect photo from that side would show, per wire."""
    n = toward / np.linalg.norm(toward)
    y = x - (x @ n)[..., None] * n
    k = np.linalg.norm(rod.curvature(y), axis=2)
    # Where a wire points at the camera a photo cannot give a radius at all.
    e = np.diff(y, axis=1)
    short = np.linalg.norm(e, axis=2) / np.linalg.norm(np.diff(x, axis=1), axis=2)
    usable = np.minimum(short[:, 1:], short[:, :-1]) > .5
    return 1 / np.where(usable, k, 1e-9), usable


def views(predicted):
    """What each photo shows, and how wrong a radius read from it can be."""
    out = {}
    for q, kind, x in _shape_sets(predicted):
        if kind == 'opening':
            continue
        p = jig.place(x)
        k = np.linalg.norm(rod.curvature(p), axis=2)
        w, i = np.unravel_index(k.argmax(), k.shape)
        tris = np.concatenate([np.array([v.toTuple() for v in vs])[np.array(f)] for vs, f in
                               (s.tessellate(.1, .3) for s in {**jig.assembly(q), **jig.hardware(q)}.values())])
        d = np.diff(p[w], axis=0)
        plane = np.cross(d[i], d[i + 1])
        plane /= np.linalg.norm(plane)
        r = dict(true_radius=round(float(1 / k.max()), 2))
        for name, c in directions(q).items():
            flat, usable = flat_radius(p, c)
            seen = _seen(p[w, 2:-2], c, tris)
            r[name] = dict(same_spot_radius=round(float(flat[w, i]), 2) if usable[w, i] else None,
                           smallest_radius=round(float(flat.min()), 2),
                           bend_plane_off_photo_deg=round(float(np.degrees(np.arccos(min(1., abs(plane @ c)))))),
                           tightest_wire_seen=round(float(seen.mean()), 2),
                           tight_spot_seen=bool(seen[max(0, i - 2):i + 1].any()))
        out[f'{q} {kind}'] = r
    return out


def collect(folder: Path):
    """The small summary kept in git."""
    read = lambda n: json.loads((folder / f'{n}.json').read_text())
    m = read('manifest')
    return dict(manifest={k: m[k] for k in ('schema', 'status', 'source_sha256', 'wire_stamp', 'skeleton_sha256', 'hardware',
                                            'free_length_mm', 'cut_length_mm', 'plate')},
                parts={n: {k: v for k, v in p.items() if k != 'overhangs'} for n, p in m['parts'].items()},
                **{n: read(n) for n in ('endpoints', 'motion', 'predicted', 'views', 'wires')})


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('check', choices=('endpoints', 'motion', 'wires', 'views', 'collect'))
    p.add_argument('--snapshot', type=Path)
    p.add_argument('--predicted', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    arg = {'endpoints': [a.snapshot], 'wires': [a.predicted], 'views': [a.predicted], 'collect': [a.out]}.get(a.check, [])
    result = globals()[a.check](*arg)
    print(json.dumps(result, indent=1))
    if a.out:
        (a.out / f"{'results' if a.check == 'collect' else a.check}.json").write_text(json.dumps(result, indent=1) + '\n')
