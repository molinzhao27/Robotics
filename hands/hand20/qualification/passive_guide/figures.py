"""Every picture on the card, drawn from the pinned R120 L8 meshes."""
from __future__ import annotations

import sys

import numpy as np
import trimesh

from .raster import Shot
from .source import CARD, DIGITS, HAND20, JOINTS, LINKS, P, local, tip_frame

NEW, OLD, PALM, CUFF, STEEL, NUT, WASHER = '#2E8C88', '#E9E4DA', '#CFC9BD', '#E08A45', '#59616A', '#C9A440', '#C8452F'
Y = np.array([0., 1., 0.])


def base(digit):
    return f'{digit}_{JOINTS[digit][0]}'


def crop(m, lo, hi):
    """Closed cut to a box, largest piece only."""
    box = trimesh.creation.box(bounds=(lo, hi))
    cut = trimesh.boolean.intersection([m, box], engine='manifold')
    return max(cut.split(only_watertight=False), key=lambda x: x.volume)


def hand_map(parts, scale=.52):
    """Whole hand from the back, pulled apart along each digit."""
    F, s, at = P.frames('neutral'), Shot((-.10, -.16, 1), Y, scale), {}
    changed = CARD['changed_in_r120l8']
    s.add(parts['palm'], PALM)
    for d in DIGITS:
        shift = np.zeros(3)
        for i, (joint, part) in enumerate(zip(JOINTS[d], (*LINKS[d], None))):
            T = F[f'{d}_{joint}']
            shift = shift + T[:3, 1] * ((17 if d == 'thumb' else 13) if i else (18 if d == 'thumb' else 14))
            name = f'passive_{d}_tip' if part is None else f'{d}_{part}'
            s.add(parts[name], NEW if name in changed else OLD, shift)
            at[name] = parts[name].bounds.mean(0) + shift
    for name, dy in (('true_cuff_wrist_distal', -11), ('true_cuff_wrist_proximal', -23)):
        s.add(parts[name], OLD, (0, dy, 0))
        at[name] = parts[name].bounds.mean(0) + (0, dy, 0)
    at['palm'] = parts['palm'].bounds.mean(0)
    return s, at


def hinge(parts, scale=.98):
    """Index end joint: middle link, new tip, washer and screw from the thumb side."""
    T = P.frames('neutral')['index_pip']
    g = lambda n: local(parts[n], T)
    s = Shot((.42, -.34, .84), (-1, 0, .3), scale)
    s.add(g('index_3_middle'), OLD).add(g('passive_index_tip'), NEW, (0, 21, 0))
    bolt, ring, nut = (g(f'index_dip_screw_{k}') for k in ('bolt', 'washer', 'nut'))
    s.add(bolt, STEEL, (-21, 0, 0)).add(ring, WASHER, (-10, 0, 0)).add(nut, NUT, (12, 0, 0))
    b, w, n = (m.bounds.mean(0) for m in (bolt, ring, nut))
    return s, dict(screw=b + (-28, 0, 0), washer=w + (-10, 0, 0), nut=n + (13, 0, 0))


def joint_cut(parts, slide=0.):
    """True cut through the index end joint along its screw. {name: shapely}, x runs head to tip.

    slide moves the screw toward its tip, to show a tail that stands further out."""
    out = {}
    for n in ('index_3_middle', 'passive_index_tip', 'index_dip_screw_nut', 'index_dip_screw_washer', 'index_dip_screw_bolt'):
        m = local(parts[n], tip_frame('index'))
        if n.endswith('bolt'):
            m.apply_translation((slide, 0, 0))
        path, _ = m.section(plane_origin=(0, 0, 1e-3), plane_normal=(0, 0, 1)).to_2D(to_2D=np.eye(4))
        out[n] = path.polygons_full
    return out


def full_size(parts):
    """Real screws and nut lying flat, at exactly full size."""
    out = {}
    for key, name, up in (('M3x18', 'index_dip_screw_bolt', 'index_dip'), ('M3x14', 'index_spread_screw_bolt', None)):
        m = local(parts[name], tip_frame('index')) if up else parts[name].copy()
        view, top = ((0, 0, 1), Y) if up else ((0, 1, 0), (-1, 0, 0))
        out[key] = Shot(view, top, 1., ss=4, step=.06).add(m, STEEL)
    out['nut'] = Shot((1, 0, 0), Y, 1., ss=4, step=.06).add(local(parts['index_dip_screw_nut'], tip_frame('index')), NUT)
    return out


def gauge_mesh():
    """The fit gauge straight from its CAD builder. It is not part of the pinned hand export."""
    if str(HAND20 / 'slim/mockup') not in sys.path:
        sys.path.insert(0, str(HAND20 / 'slim/mockup'))
    import cad
    v, f = cad.gauge().tessellate(.01, .1)
    return trimesh.Trimesh([p.toTuple() for p in v], f, process=True)


def gauge():
    """Front of the gauge, tipped just enough to show the dot. Widths are exactly full size."""
    a = np.radians(10)
    return Shot((0, -np.cos(a), np.sin(a)), (0, 0, 1), 1., ss=4, step=.06).add(gauge_mesh(), OLD)


def pivot(parts, scale=.62):
    """Index digit going up under its palm shelf, screw from the back."""
    s = Shot((-.80, -.25, .55), (0, 0, 1), scale)
    palm = crop(parts['palm'], (-60, 36, -20), (4, 90, 20))
    s.add(palm, PALM)
    drop = -P.frames('neutral')[base('index')][:3, 2]
    s.add(parts['index_1_knuckle'], OLD, drop * 21)
    bolt, nut = parts['index_spread_screw_bolt'], parts['index_spread_screw_nut']
    s.add(bolt, STEEL, drop * -15).add(nut, NUT, drop * 36)
    return s, dict(screw=bolt.bounds.mean(0) - drop * 21, nut=nut.bounds.mean(0) + drop * 37,
                   palm=(-16, 44, 10.2), link=parts['index_1_knuckle'].bounds.mean(0) + drop * 21 + (-6, 12, 5))


def tip_row(parts):
    """The five full-length tips, nail side up, at exactly full size."""
    out = {}
    for d in DIGITS:
        s = Shot((0, 0, 1), Y, 1., ss=4, step=.06)
        s.add(local(parts[f'passive_{d}_tip'], tip_frame(d)), NEW if f'passive_{d}_tip' in CARD['changed_in_r120l8'] else OLD)
        out[d] = s
    return out


STACK = dict(palm=0, nut=19, upper=-20, ring=-42, lower=-70, screw=-103)


def stack(parts, scale=.86):
    """Wrist parts in assembly order, seen from the thumb and palm side."""
    s, at, o = Shot((-.62, .30, -.74), Y, scale), {}, STACK
    s.add(crop(parts['palm'], (-60, 0, -20), (60, 15.5, 20)), PALM)
    s.add(parts['true_cuff_wrist_distal'], NEW, (0, o['upper'], 0))
    s.add(parts['slim_cuff_tongue_dryfit'], CUFF, (0, o['ring'], 0))
    s.add(parts['true_cuff_wrist_proximal'], NEW, (0, o['lower'], 0))
    for n in 'ab':
        s.add(parts[f'wrist_screw_{n}_nut'], NUT, (0, 0, -o['nut']))
        s.add(parts[f'wrist_screw_{n}_bolt'], STEEL, (0, o['screw'], 0))
        at[f'nut_{n}'] = parts[f'wrist_screw_{n}_nut'].bounds.mean(0) + (0, 0, -o['nut'])
        at[f'screw_{n}'] = parts[f'wrist_screw_{n}_bolt'].bounds.mean(0) + (0, o['screw'], 0)
    at.update(ring=(0, .3 + o['ring'], -14.5), boss=(0, -.6 + o['lower'], -4),
              key_lower=(-28, -3.4 + o['lower'], 0), key_upper=(-28, -1 + o['upper'], 0),
              nut_mid=(at['nut_a'] + at['nut_b']) / 2 + (0, 0, o['nut']), screw_mid=(at['screw_a'] + at['screw_b']) / 2,
              L_palm=(29, 10, -10.5), L_upper=(26, .3 + o['upper'], -10), L_ring=(28.5, .3 + o['ring'], -11.5), L_lower=(28.5, -8 + o['lower'], -11.5))
    return s, at


def section(parts, z=0.):
    """True cut through both wrist screws, the bead and the key. {name: shapely}"""
    out = {}
    for n, m in parts.items():
        if n == 'palm' or n == 'stand' or 'wrist' in n or 'cuff_tongue' in n:
            cut = m.section(plane_origin=(0, 0, z), plane_normal=(0, 0, 1))
            if cut is None:
                continue
            path, T = cut.to_2D(to_2D=np.eye(4))
            out[n] = path.polygons_full
    return out



def thumb_chain(parts):
    """Explode along the chain, leaving the roll and lift visible."""
    frame = P.frames()['thumb_cmc']
    view = Shot((.92, -.14, .40), (-.4, 0, .92), .95)
    centres = []
    for i, name in enumerate(('thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal', 'passive_thumb_tip')):
        m = local(parts[name], frame)
        dy = (i - 1) * 19.
        view.add(m, NEW if name in CARD['changed_in_r120l8'] else OLD, (0, dy, 0))
        centres.append(m.bounds.mean(0) + (0, dy, 0))
    return view, centres


def fork(parts, joint):
    """Whole T2 plus one hardware stack, separated along the actual screw axis."""
    frame = P.frames()['thumb_cmc']
    a = P.frames()[joint][:3, 0]
    direction = frame[:3, :3].T @ a
    # A broadside view with the round head recess tipped toward the reader.
    up = np.cross(np.cross(direction, Y), direction)
    view = Shot(np.cross(direction, up) - .32 * direction, up, 1.38)
    view.add(local(parts['thumb_2_cross'], frame), NEW)
    for kind, color, distance in (('bolt', STEEL, -24.), ('washer', WASHER, -9.), ('nut', NUT, 10.)):
        m = local(parts[f'{joint}_screw_{kind}'], frame)
        view.add(m, color, direction * distance)
    return view


def thumb_palm(parts):
    """Actual palm seat with the complete thumb approaching along the tilted pivot."""
    frame = P.frames()['thumb_opposition']
    shot = Shot((-.35, -1., .05), (0., 0., 1.), .60)
    shot.add(crop(parts['palm'], (-60, 2, -25), (0, 63, 25)), PALM)
    drop = -frame[:3, 2]
    for n in ('thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal', 'passive_thumb_tip'):
        shot.add(parts[n], NEW if n in CARD['changed_in_r120l8'] else OLD, drop * 15)
    for joint in ('cmc', 'mcp', 'ip'):
        for kind, color in (('bolt', STEEL), ('nut', NUT), ('washer', WASHER)):
            shot.add(parts[f'thumb_{joint}_screw_{kind}'], color, drop * 15)
    for k, color, offset in (('nut', NUT, 15), ('bolt', STEEL, -18)):
        shot.add(parts[f'thumb_opposition_screw_{k}'], color, drop * offset)
    return shot
