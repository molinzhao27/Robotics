"""What a lower thumb CMC bend limit would refuse, what it would leave before 65°, and how to see it.

python -m engineering.overtravel.cmc_fit.travel SNAPSHOTS RELEASE --out engineering/overtravel/cmc_fit/travel.json --image view.png

SNAPSHOTS holds regrip158 and cardbalance170, RELEASE the 412-part export (manifest.json and its STLs).
Nothing here changes the profile, a pose or a controller. Hand-turned, motor off. No powered stop.
"""
from __future__ import annotations

import argparse
import json
from math import cos, degrees, hypot, radians, sin, sqrt, tan
from pathlib import Path

import numpy as np

from engineering.overtravel.cmc.common import sha
from engineering.overtravel.cmc_fit import clip as K
from engineering.overtravel.cmc_fit import wires
from slim import profile as S
from slim import thumb
from slim.loads import statics
from slim.reach import paths

HERE, ROOT = Path(__file__).parent, Path(__file__).resolve().parents[3]
LIMITS = 65., 62.5, 61.5, 60., 55., 50.
REPLAYS = {'sphere': 'regrip158/out/plate_master58_sphere_winner.replay.json',
           'lateral': 'regrip158/out/plate_master58_lateral_winner.replay.json',
           'card': 'cardbalance170/out/plate_master58_cardbalance170_winner.replay.json'}
GRASPS = 'grasps', 'grasps_bare_retuned', 'grasps_pads', 'grasps_plate'
THUMB = [f'thumb_{n}' for n in ('opposition', 'cmc', 'mcp', 'ip')].index(K.JOINT)
CMC = S.JOINTS.index(K.JOINT)
# Sighting: both dorsal flats seen along the joint axis. Assumed reading, not a measurement.
EDGE_MM, TILT_DEG, CAMERA_MM = .10, 5., 150.


# --- what is asked of the joint -------------------------------------------------------------

def poses():
    return {n: S.pose(q)[K.JOINT] for n, q in {**S.POSES, **statics.POSES}.items()}


def staged():
    """Least and most angle of every stored path. Straight between waypoints, so these are exact."""
    out = {}
    for row in paths.load_table()['paths']:
        q = [w['q_deg'][CMC] for w in row['waypoints']]
        out[row['id']] = [min(q), max(q)]
    return out


def pickups(root: Path):
    out = {}
    for name, file in REPLAYS.items():
        d = json.loads((root / file).read_text())
        if 'commanded' in d:
            pre, grip = d['commanded']['pre_deg'][CMC], d['commanded']['grip_deg'][CMC]
        else:
            pre, grip = (d['spec']['trial'][k][4][THUMB] for k in ('pre', 'grip'))
        q = np.array([f['q_deg'][CMC] for f in d['frames']])
        t = np.array([f['t_s'] for f in d['frames']])
        on = np.array([bool(f['contacts']) for f in d['frames']])
        out[name] = {'file': file, 'sha256': sha(root / file), 'open_deg': pre, 'closed_deg': grip,
                     'simulated_least_deg': float(q.min()), 'simulated_most_deg': float(q.max()),
                     'most_after_first_contact_deg': float(q[int(on.argmax()):].max()) if on.any() else None,
                     'seconds_above_deg': {f'{v:g}': round(float(np.diff(t, append=t[-1])[q > v].sum()), 2) for v in LIMITS[1:]}}
        if 'spec' in d:
            out[name]['thumb_touch_deg'] = round(pre + d['spec']['f_thumb_touch'] * (grip - pre), 2)
    return out


def grasps():
    out = {}
    for f in GRASPS:
        for t in json.loads((ROOT / f'slim/simulation/{f}.json').read_text())['trials']['slim']:
            out[f'{f}/{t["name"]}'] = [t['pre'][4][THUMB], t['grip'][4][THUMB]]
    return out


def refused(limit, named, path, pick, grasp):
    return {'named': [n for n, q in named.items() if q > limit],
            'paths': [n for n, (_, q) in path.items() if q > limit],
            'pickup_open': [n for n, r in pick.items() if r['open_deg'] > limit],
            'pickup_closed': [n for n, r in pick.items() if r['closed_deg'] > limit],
            'stored_grasps': [n for n, q in grasp.items() if max(q) > limit]}


# --- what is left before 65 -----------------------------------------------------------------

mm = lambda deg: radians(deg) * K.ARM


def sighting():
    """Worst error of an angle read between the two flats, each found to EDGE_MM at both ends."""
    run = {'plate': 2 * sqrt(K.CORNER ** 2 - K.FLAT ** 2), 'yoke': 13.7}
    read = sum(degrees(2 * EDGE_MM / v) for v in run.values())
    # A camera off the axis shortens one direction and makes edges off its centre converge.
    skew = degrees((1 - cos(radians(TILT_DEG))) * sin(radians(60))) + degrees(tan(radians(TILT_DEG)) * K.FLAT / CAMERA_MM)
    return {'edge_mm': EDGE_MM, 'camera_off_axis_deg': TILT_DEG, 'camera_mm': CAMERA_MM,
            'flat_mm': {k: round(v, 1) for k, v in run.items()}, 'worst_deg': round(read + skew, 1),
            'likely_deg': round(hypot(*(degrees(2 * EDGE_MM / v) for v in run.values()), skew), 1)}


def reserve(limit, sight, recorded):
    """Hand-turned stop set at `limit`. Everything at its worst, in degrees and mm at the stop arm."""
    groove = recorded['strength_bend']['0.9']
    use = {'finding_the_angle': sight['worst_deg'], 'feeler_window': degrees(K.GAP[1] / K.ARM),
           'groove': groove['turn_from_deg']['groove_play'] * K.PLAY_MAX / groove['groove_play_mm']}
    left = K.HI - limit - sum(use.values())
    return {'to_65_deg': K.HI - limit, 'to_65_mm': round(mm(K.HI - limit), 3),
            'used_mm': {k: round(mm(v), 3) for k, v in use.items()},
            'left_mm': round(mm(left), 3), 'left_deg': round(left, 2)}


def wire_radii(angles=(55., 60., 61.5, 62.5, 65.)):
    """Tightest bend of the rod-solver wires as stored today. Run again once the wire routing changes."""
    return {tag: {f'{r["deg"]:g}': r['radius_mm'] for r, _ in wires.travel(angles, tag == 'walls')} for tag in ('walls', 'free')}


def leaf(angles=(60., 61.5, 62.5, 65.)):
    """Gap from the fitted bend clip (stop at 65.87) to the flat end of the yoke that will meet it.

    A feeler leaf of this size, held in that gap, is touched at the angle.
    """
    import cadquery as cq
    # Only the horn in front of the bow (X 4.35) faces the end of the yoke.
    c = K.clip('bend').translate(cq.Vector(0, -K.SEAT, K.SEAT)).intersect(K.box(4.6, 20., -20., 20., -20., 20.))
    end, = [f for f in thumb._cmc().Faces() if f.geomType() == 'PLANE' and abs(f.Center().y - K.CHILD_Y) < .01
            and f.normalAt().y < -.99 and f.Center().z < -5]
    return {f'{q:g}': round(c.distance(end.rotate(cq.Vector(), cq.Vector(1, 0, 0), -q)), 3) for q in angles}


# --- can the two flats be seen --------------------------------------------------------------

def scene(release: Path, q):
    """Parts within 45 mm of the joint axis, joint frame, thumb bent to q, everything else neutral."""
    import trimesh
    inv, a = np.linalg.inv(S.drive_frame(K.JOINT)), radians(-q)
    T = np.eye(4)
    T[1:3, 1:3] = [[cos(a), -sin(a)], [sin(a), cos(a)]]
    out = []
    for p in json.loads((release / 'manifest.json').read_text())['parts']:
        m = trimesh.load(release / p['stl'])
        m.apply_transform(inv @ np.array(p['world_from_stl']))
        if p['link'] in (K.JOINT, 'thumb_mcp', 'thumb_ip'):
            m.apply_transform(T)
        if (m.bounds[0][1:] < 45).all() and (m.bounds[1][1:] > -45).all():
            out.append((p['name'], m))
    return out, T[:3, :3]


def flats(turn, n=34):
    """Points just off the two dorsal flats, on the side of the joint output (+X)."""
    t, one = np.linspace(-6.6, 6.6, n), np.ones(n)
    return {'plate': np.c_[.80 * one, t, (K.FLAT + .02) * one],
            'yoke': np.c_[11.25 * one, np.linspace(2.2, 15.6, n), (K.CHILD_Z + .02) * one] @ turn.T}


def seen(release: Path, angles=(0., 60.)):
    import trimesh
    out = {}
    for q in angles:
        parts, turn = scene(release, q)
        big = trimesh.util.concatenate([m for _, m in parts])
        out[f'{q:g}'] = {n: round(1 - big.ray.intersects_any(P, np.tile([1., 0, 0], (len(P), 1))).mean(), 2)
                         for n, P in flats(turn).items()}
    return out


def picture(release: Path, file: Path, angles=(0., 60.)):
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    fig, ax = plt.subplots(1, len(angles), figsize=(11, 6), facecolor='white')
    for a, q in zip(ax, angles):
        parts, turn = scene(release, q)
        tri, col = [], []
        for name, m in parts:
            if not name.startswith(('thumb', 'drive_thumb', 'loom_thumb')) or 'opposition_ear' in name:
                continue
            up = m.face_normals[:, 0] > 0
            base = {'thumb_opposition_yoke': (.45, .56, .70), f'{K.JOINT}_yoke': (.80, .68, .48)}.get(name, (.78, .78, .78))
            tri.append(m.triangles[up])
            col.append(np.outer(.45 + .55 * m.face_normals[up, 0], base))
        tri, col = np.concatenate(tri), np.concatenate(col)
        o = np.argsort(tri[:, :, 0].max(1))
        a.add_collection(PolyCollection(tri[o][:, :, 1:], facecolors=col[o], edgecolors='face', linewidths=.2))
        for (n, P), c in zip(flats(turn).items(), ('#0B57D0', '#C5221F')):
            e = P[[0, -1], 1:]
            d = (e[1] - e[0]) / np.linalg.norm(e[1] - e[0])
            a.plot(*np.array([e[0] - 9 * d, e[1] + 9 * d]).T, color=c, lw=1, ls='--')
            a.plot(*e.T, color=c, lw=3)
        a.set(xlim=(-28, 34), ylim=(-36, 24), aspect='equal', title=f'{q:g}°: the two flats ' + ('are parallel' if not q else f'stand {q:g}° apart'))
        a.axis('off')
    fig.tight_layout()
    fig.savefig(file, dpi=110)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('snapshots', type=Path)
    p.add_argument('release', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--image', type=Path)
    a = p.parse_args()
    recorded = json.loads((HERE / 'results.json').read_text())
    named, path, pick, grasp, sight = poses(), staged(), pickups(a.snapshots), grasps(), sighting()
    out = {'named_deg': named, 'paths_deg': path, 'pickups': pick, 'stored_grasps_deg': grasp,
           'refused': {f'{v:g}': refused(v, named, path, pick, grasp) for v in LIMITS},
           'sighting': sight, 'reserve': {f'{v:g}': reserve(v, sight, recorded) for v in LIMITS},
           'deg_per_0.01_mm': round(degrees(.01 / K.ARM), 3), 'mm_per_deg': round(mm(1.), 3),
           'leaf_mm': leaf(), 'wire_radius_mm': wire_radii(), 'flats_seen': seen(a.release)}
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    if a.image:
        picture(a.release, a.image)
    print(json.dumps({k: v for k, v in out.items() if k not in ('paths_deg', 'named_deg', 'stored_grasps_deg')}, indent=1))


if __name__ == '__main__':
    main()
