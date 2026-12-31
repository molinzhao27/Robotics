"""Measure a hand's silhouette from real meshes, in mm.

    python measure.py wuji  PATH/hand2/hand2_3/body/urdf/right_with_cover.urdf
    python measure.py hand20 EXPORT/manifest.json [--group organic]
    python measure.py compare EXPORT/manifest.json [--group organic]

Straight (zero) pose only. Finger widths are cut square to the actual bone,
never read off a picture. W is along the hinge axis, D is palm to back.
"""
from __future__ import annotations

import argparse
import json
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

for _k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
    os.environ.setdefault(_k, '1')              # One core is plenty

import numpy as np  # noqa: E402

HERE = Path(__file__).parent
FINGERS = ('index', 'middle', 'ring', 'little')
# Station: (bone, centre as fraction, half window in mm, or in bone lengths if < 1)
BANDS = {'MCP': (0, 0., 6.), 'shaft1': (0, .5, .2), 'PIP': (1, 0., 6.), 'shaft2': (1, .5, .2),
         'DIP': (2, 0., 6.), 'pad': (2, .5, .15), 'tip85': (2, .85, 1.)}
STEP = .5


@dataclass
class Hand:
    """Triangles in the palm frame: +X little finger, +Y distal, +Z back."""
    name: str
    joints: dict[str, np.ndarray]                 # finger -> MCP, PIP, DIP
    axes: dict[str, np.ndarray]                   # finger -> unit hinge axis
    fingers: dict[str, np.ndarray]                # finger -> (n,3,3)
    palm: np.ndarray                              # (n,3,3), thumb excluded
    tips: dict[str, np.ndarray] = field(default_factory=dict)
    parts: list[str] = field(default_factory=list)

    def __post_init__(self):
        for f in FINGERS:                         # Real skin end along last bone
            mcp, pip, dip = self.joints[f]
            u = (dip - pip) / np.linalg.norm(dip - pip)
            reach = ((self.fingers[f] - dip) @ u).max()
            self.tips[f] = dip + u * reach


def read_stl(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    n = int.from_bytes(raw[80:84], 'little')
    if len(raw) != 84 + 50 * n:
        raise ValueError(f'{path.name} is not a plain binary STL')
    row = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(raw, row, n, 84)['v'].astype(float)


def _move(T, points):
    return points @ T[:3, :3].T + T[:3, 3]


def _stack(items):
    return np.concatenate(items) if items else np.empty((0, 3, 3))


# ---------------------------------------------------------------- sources

def _origin(node) -> np.ndarray:
    T = np.eye(4)
    o = node.find('origin')
    if o is not None:
        r, p, y = map(float, o.get('rpy', '0 0 0').split())
        cr, sr, cp, sp, cy, sy = (f(a) for a in (r, p, y) for f in (np.cos, np.sin))
        T[:3, :3] = [[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]]
        T[:3, 3] = list(map(float, o.get('xyz', '0 0 0').split()))
    return T


def load_wuji(path: Path, *, mount: bool = False) -> Hand:
    """Wuji right URDF at zero joint angles, in its own wrist axes."""
    root = ET.parse(path).getroot()
    parent = {j.find('child').get('link'): j for j in root.findall('joint')}
    chain, frames = {}, {}

    def frame(link):
        if link not in frames:
            j = parent.get(link)
            if j is None:
                frames[link], chain[link] = np.eye(4), (link,)
            else:
                up = j.find('parent').get('link')
                frames[link] = frame(up) @ _origin(j)
                chain[link] = (*chain[up], link)
        return frames[link]

    links = [n.get('name') for n in root.findall('link')]
    for n in links:
        frame(n)
    # Wrist frame points its fingers down -Z, thumb side +X, back of hand -Y.
    B = np.array([[-1., 0, 0], [0, 0, -1.], [0, -1., 0]])
    W = np.eye(4)
    W[:3, :3] = B * 1000. @ np.linalg.inv(frames['r_wrist'])[:3, :3]
    W[:3, 3] = B * 1000. @ np.linalg.inv(frames['r_wrist'])[:3, 3]
    stem = {'index': 'r_index_finger', 'middle': 'r_middle_finger',
            'ring': 'r_ring_finger', 'little': 'r_pinky'}
    tri = {f: [] for f in FINGERS}
    palm, names = [], []
    for node in root.findall('link'):
        link = node.get('name')
        # Thenar and adductor pads ride the palm but are thumb mass.
        if link == 'r_mount' and not mount or any(
                k in c for c in chain[link] for k in ('thumb', 'thenar_cover', 'adductor')) \
                and 'hypothenar' not in link:
            continue
        for v in node.findall('visual'):
            mesh = v.find('geometry').find('mesh')
            if mesh is None:                      # Display-only cylinders
                continue
            file = path.parent / mesh.get('filename')
            t = _move(W @ frames[link] @ _origin(v), read_stl(file))
            who = next((k for k, s in stem.items() if f'{s}_proximal' in chain[link]), None)
            (tri[who] if who else palm).append(t)
            names.append(file.name)
    pts, axes = {}, {}
    for f, s in stem.items():
        ls = [f'{s}_proximal', f'{s}_middle', f'{s}_distal']
        pts[f] = np.array([_move(W, frames[k][:3, 3]) for k in ls])
        a = W[:3, :3] @ frames[ls[1]][:3, 0]
        axes[f] = a / np.linalg.norm(a) * np.sign(a[0])
    return Hand(path.stem, pts, axes, {f: _stack(t) for f, t in tri.items()},
                _stack(palm), parts=names)


def load_hand20(path: Path, groups=None) -> Hand:
    """HAND20 export. `groups` limits it, e.g. ('organic',) for a skin only."""
    path = Path(path)
    m = json.loads(path.read_text())
    if m['schema'] != 'hand20.export.v1' or m['units'] != 'mm':
        raise ValueError('Expected a hand20.export.v1 manifest in mm')
    if any(abs(m['joint_degrees'][f'{f}_{j}']) > 1e-6 for f in FINGERS for j in ('mcp', 'pip', 'dip')):
        raise ValueError('Export a pose with straight fingers (neutral)')
    F = {k: np.array(v) for k, v in m['world_from_body'].items()}
    pts = {f: np.array([F[f'{f}_{j}'][:3, 3] for j in ('mcp', 'pip', 'dip')]) for f in FINGERS}
    axes = {f: F[f'{f}_pip'][:3, 0] for f in FINGERS}
    tri = {f: [] for f in FINGERS}
    palm, names = [], []
    for p in m['parts']:
        if groups and p['group'] not in groups or p['link'].startswith('thumb'):
            continue
        t = _move(np.array(p['world_from_stl']), read_stl(path.parent / p['stl']))
        who = p['link'].split('_')[0]
        if who == 'palm':
            # A one-piece cover carries its fingers on the palm link. Split it.
            if p.get('pose_mode') == 'posed_world' and t[:, :, 1].max() > pts['middle'][1, 1]:
                for f, cut in _split(t, pts).items():
                    (tri[f] if f in tri else palm).append(cut)
            elif 'thumb' not in p['name']:
                palm.append(t)
        else:
            tri[who].append(t)
        names.append(p['name'])
    if not all(tri.values()):
        raise ValueError('Every finger needs geometry. Check --group')
    return Hand(f"{m['variant']} {m['pose']}", pts, axes,
                {f: _stack(t) for f, t in tri.items()}, _stack(palm), parts=names)


def _split(t, pts):
    """Assign triangles past each knuckle to the nearest straight bone line."""
    c = t.mean(axis=1)
    lines = [(f, p[0], (p[2] - p[0]) / np.linalg.norm(p[2] - p[0])) for f, p in pts.items()]
    along = np.array([(c - o) @ u for _, o, u in lines])
    off = np.array([np.linalg.norm(c - o - np.outer((c - o) @ u, u), axis=1) for _, o, u in lines])
    who = np.where((along > -6) & (off < 20), off, np.inf)
    best = who.argmin(axis=0)
    free = np.isfinite(who.min(axis=0))
    out = {f: t[free & (best == i)] for i, (f, *_) in enumerate(lines)}
    return {**out, 'palm': t[~free]}


# ---------------------------------------------------------------- geometry

def cut(tri, origin, normal) -> np.ndarray:
    """Points where triangle edges cross a plane."""
    d = (tri - origin) @ normal
    out = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        k = d[:, i] * d[:, j] < 0
        s = d[k, i] / (d[k, i] - d[k, j])
        out.append(tri[k, i] + s[:, None] * (tri[k, j] - tri[k, i]))
    return np.concatenate(out)


def bone(hand, f, i):
    p = [*hand.joints[f], hand.tips[f]]
    v = p[i + 1] - p[i]
    n = np.linalg.norm(v)
    return p[i], v / n, n


def section(hand, f, i, frac):
    """(W, D, lateral offset) square to bone i, or None if nothing is there."""
    o, u, n = bone(hand, f, i)
    a = hand.axes[f] - u * (hand.axes[f] @ u)
    a /= np.linalg.norm(a)
    q = cut(hand.fingers[f], o + u * n * frac, u) - o
    if len(q) < 3:
        return None
    x, z = q @ a, q @ np.cross(a, u)
    return np.ptp(x), np.ptp(z), (x.max() + x.min()) / 2


def finger(hand, f) -> dict:
    """Bands hold the widest section in a window, which is what the eye reads.

    Points are single cuts. On a hand with bare hinges the two differ a lot.
    """
    n = [bone(hand, f, i)[2] for i in range(3)]
    base, total = np.cumsum([0, *n[:2]]), float(sum(n))
    runs = []
    for i in range(3):
        o, u, _ = bone(hand, f, i)
        a = hand.axes[f] - u * (hand.axes[f] @ u)
        a /= np.linalg.norm(a)
        c = np.cross(a, u)
        d = (hand.fingers[f] - o) @ u
        lo, hi = d.min(1), d.max(1)
        for t in np.arange(-6. if i == 0 else 0., n[i], STEP):
            q = cut(hand.fingers[f][(lo < t) & (hi > t)], o + u * t, u) - o
            if len(q) > 2:
                x, z = q @ a, q @ c
                runs.append((base[i] + t, np.ptp(x), np.ptp(z), (x.max() + x.min()) / 2))
    s, w, d, off = np.array(runs).T
    out = {'bones': [round(v, 2) for v in n], 'length': round(total, 2)}
    band, point = {}, {}
    for k, (i, frac, half) in BANDS.items():
        at = base[i] + frac * n[i]
        pick = abs(s - at) <= (half if half >= 1 else half * n[i])
        band[k] = [round(float(v[pick].max()), 2) for v in (w, d)] if pick.any() else None
        r = section(hand, f, i, frac)
        point[k] = None if r is None else [round(float(v), 2) for v in r]
    wb = np.array([band[k][0] for k in BANDS])
    pad = s > base[2] + .3 * n[2]
    peak = w[pad].max()
    out |= {'band': band, 'point': point,
            'mean_W': round(float(wb[:-1].mean()), 2),
            'slender': round(total / float(wb[:-1].mean()), 3),
            'taper': round(float(band['pad'][0] / band['shaft1'][0]), 3),
            # Joint swell: hinge band over the mean of the shafts either side.
            'swell': {j: round(float(band[j][0] - (band[p][0] + band[q][0]) / 2), 2)
                      for j, p, q in (('PIP', 'shaft1', 'shaft2'), ('DIP', 'shaft2', 'pad'))},
            # Distance from the tip where the end reaches 90 % of pad width.
            'round_run': round(float((total - s)[pad][w[pad] >= .9 * peak].min()), 2)}
    return out


def _span(tri, y, lo=None, hi=None):
    if lo is not None:
        tri = tri[(lo < y) & (hi > y)]
    q = cut(tri, np.array([0, y, 0]), np.array([0, 1., 0]))
    return (q[:, 0].min(), q[:, 0].max(), np.ptp(q[:, 2])) if len(q) else None


def palm(hand) -> dict:
    """Breadth without the thumb, and air between neighbouring fingers."""
    J, T = hand.joints, hand.tips
    everything = np.concatenate([hand.palm, *hand.fingers.values()])
    out = {}
    # Outer index edge to outer little edge, each cut at its own knuckle axis.
    edge = {}
    for f, side in (('index', -1), ('little', 1)):
        w, _, off = section(hand, f, 0, 0.)
        edge[f] = J[f][0, 0] + off + side * w / 2
    out['breadth_mcp'] = round(float(edge['little'] - edge['index']), 2)
    out['span_centres'] = round(float(J['little'][0, 0] - J['index'][0, 0]), 2)
    out['pitch'] = [round(float(np.linalg.norm((J[b][0] - J[a][0])[[0, 2]])), 2)
                    for a, b in zip(FINGERS, FINGERS[1:])]
    out['fan_deg'] = [round(float(np.degrees(np.arctan2(*(J[f][2] - J[f][0])[:2]))), 2) for f in FINGERS]
    # Levels back from the middle knuckle toward the wrist, thumb links excluded.
    top = J['middle'][0, 1]
    out['levels'] = {}
    for back in (0, 15, 25, 35, 45, 60):
        r = _span(everything, top - back)
        if r:
            out['levels'][str(back)] = [round(float(r[1] - r[0]), 2), round(float(r[2]), 2)]
    out['gaps'] = {}
    for a, b in zip(FINGERS, FINGERS[1:]):
        short = min((a, b), key=lambda f: T[f][1])
        y0 = J[short][0, 1]
        ys = np.arange(y0 - 4, min(T[a][1], T[b][1]) - 3, STEP)
        A, B = ((t, t[:, :, 1].min(1), t[:, :, 1].max(1)) for t in (hand.fingers[a], hand.fingers[b]))
        g = []
        for y in ys:
            p, q = (_span(t, y, lo, hi) for t, lo, hi in (A, B))
            g.append(np.inf if p is None or q is None else q[0] - p[1])
        g = np.array(g)
        near = lambda y: round(float(g[abs(ys - y) <= 3.].min()), 2)
        mid = (J[short][0, 1] + J[short][1, 1]) / 2
        out['gaps'][f'{a}-{b}'] = {
            'at': short, 'MCP': near(y0), 'mid1': near(mid), 'PIP': near(J[short][1, 1]),
            'DIP': near(J[short][2, 1]), 'min': round(float(g.min()), 2)}
    return out


def measure(hand) -> dict:
    r = {'name': hand.name, 'units': 'mm', 'fingers': {f: finger(hand, f) for f in FINGERS},
         'palm': palm(hand)}
    m = r['fingers']['middle']
    r['ratio'] = {'breadth_mcp_over_middle_length': round(r['palm']['breadth_mcp'] / m['length'], 3),
                  'shaft1_over_mean_pitch': round(m['band']['shaft1'][0] / float(np.mean(r['palm']['pitch'])), 3)}
    return r


def table(r, scale=1.) -> str:
    rows = [f"### {r['name']}" + (f' x {scale:.4f}' if scale != 1 else ''), '',
            '| Finger, W x D | ' + ' | '.join(BANDS) + ' | length | L/W | pad/shaft |',
            '|---' * (len(BANDS) + 4) + '|']
    for f, d in r['fingers'].items():
        c = ['-' if v is None else '{:.1f} x {:.1f}'.format(*(x * scale for x in v)) for v in d['band'].values()]
        rows.append(f"| {f} | " + ' | '.join(c) +
                    f" | {d['length'] * scale:.1f} | {d['slender']:.2f} | {d['taper']:.2f} |")
    p = r['palm']
    rows += ['', f"Breadth at MCP axes {p['breadth_mcp'] * scale:.1f}, centres {p['span_centres'] * scale:.1f}, "
             f"pitch {[round(v * scale, 1) for v in p['pitch']]}, fan {p['fan_deg']}",
             'Back from middle knuckle, W x D: ' + ', '.join(
                 f'{float(k) * scale:.0f}: {w * scale:.1f} x {d * scale:.1f}' for k, (w, d) in p['levels'].items())]
    for k, g in p['gaps'].items():
        rows.append(f'Air {k}: ' + ', '.join(f'{s} {g[s] * scale:.1f}' for s in ('MCP', 'mid1', 'PIP', 'DIP', 'min')))
    return '\n'.join(rows)


# ---------------------------------------------------------------- check

def compare(r, spec) -> list[dict]:
    """Rows of got against limit. `over` is positive when the hand misses."""
    rows = []

    def add(what, got, limit, sign=1):
        over = None if got is None else round(sign * (got - limit), 2)
        rows.append({'what': what, 'got': got, 'limit': limit, 'over': over,
                     'ok': over is not None and over <= .05})

    for f, bands in spec['fingers_max'].items():
        for k, limit in bands.items():
            got = r['fingers'][f]['band'][k] or (None, None)
            for g, m, axis in zip(got, limit, 'WD'):
                add(f'{f} {k} {axis}', g, m)
        add(f'{f} length/width (min)', r['fingers'][f]['slender'], spec['slender_min'][f], -1)
        for j, v in r['fingers'][f]['swell'].items():
            add(f'{f} {j} swell', v, spec['swell_max'][j])
    add('breadth at MCP axes', r['palm']['breadth_mcp'], spec['breadth_mcp_max'])
    for k, (w, d) in spec['levels_max'].items():
        got = r['palm']['levels'].get(k, (None, None))
        add(f'palm {k} back W', got[0], w)
        add(f'palm {k} back D', got[1], d)
    fan = r['palm']['fan_deg']
    air = spec['air_min']['fanned' if fan[-1] - fan[0] >= 15 else 'neutral']
    for pair, g in r['palm']['gaps'].items():
        for k, m in air.items():
            add(f'air {pair} {k} (min)', g[k], m, -1)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=('wuji', 'hand20', 'compare'))
    ap.add_argument('source', type=Path)
    ap.add_argument('--group', action='append', help='HAND20 part group, repeatable')
    ap.add_argument('--targets', type=Path, default=HERE / 'targets.json')
    ap.add_argument('--tier', default='slim')
    ap.add_argument('--json', type=Path, help='write the full measurement here')
    a = ap.parse_args()
    r = measure(load_wuji(a.source) if a.mode == 'wuji' else load_hand20(a.source, a.group))
    if a.json:
        a.json.write_text(json.dumps(r, indent=1) + '\n')
    print(table(r))
    if a.mode == 'compare':
        rows = compare(r, json.loads(a.targets.read_text())['tiers'][a.tier])
        print(f'\n| Check ({a.tier}) | Got | Limit | Over |\n|---|---|---|---|')
        for x in rows:
            if not x['ok']:
                print(f"| {x['what']} | {x['got']} | {x['limit']} | {x['over']} |")
        bad = sum(not x['ok'] for x in rows)
        print(f'\n{len(rows) - bad}/{len(rows)} pass')
        raise SystemExit(bad > 0)


if __name__ == '__main__':
    main()
