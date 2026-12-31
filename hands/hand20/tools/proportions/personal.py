"""Personal right-hand estimates. Reads a few named numbers and nothing else, so notes and paths in the file stay there.

Joint points are model landmarks fitted from photos. Widths are photo estimates with a 95 % range. The file has no
outline and nearly no depth, so neither does anything drawn from it.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .hand import DIGITS, FINGERS

NAME = {'little': 'pinky'}
AT = {'pad': 'TIP', 'dip': 'DIP', 'pip': 'PIP', 'proximal': 'MCP'}


def load(path) -> dict:
    p = json.loads(Path(path).read_text())
    if not str(p.get('schema', '')).startswith('personal-hand-reference/'):
        raise ValueError('Not a personal-hand-reference file')
    if 'mm' not in json.dumps(p['units']):
        raise ValueError('Personal file must be in mm')
    if 'right' not in json.dumps(p['handedness']):
        raise ValueError('Personal file must describe a right hand')
    L, D, U = p['landmarks_mm'], p['design_skeleton_slim']['digits'], p['photo_measurements_u95']
    straight, spread = L['existing_mechanism_reachable']['straight'], L['measured_pose_skeleton']['spread']
    pts = lambda src, d: np.array([src[d][k] for k in (('CMC', 'MCP', 'IP', 'TIP') if d == 'thumb' else ('MCP', 'PIP', 'DIP', 'TIP'))], float)
    out = {'straight': {f: pts(straight, f) for f in FINGERS}, 'open': {d: pts(spread, d) for d in DIGITS},
           'design_width': {d: {k: float(v) for k, v in D[d]['outer_widths'].items()} for d in DIGITS},
           'photo_width': {f: {k: (float(U['finger_widths'][NAME.get(f, f)][k]['value']), float(U['finger_widths'][NAME.get(f, f)][k]['u95']))
                               for k in AT} for f in FINGERS}}
    # A second thumb estimate: where the older 19-hinge hand could put it, not a photo of an open hand.
    out['reach_thumb'] = np.array([straight['thumb'][k] for k in ('MCP', 'IP', 'TIP')], float)
    q = lambda *k: (lambda v: (float(v['value']), float(v['u95'])))(_dig(U, k))
    out |= {'index_pip_depth': q('thumb_and_side_view', 'index', 'depth_pip'), 'thumb_ip_width': q('thumb_and_side_view', 'thumb', 'width_ip'),
            'wrist_width': q('palm_view_checks', 'wrist_crease_breadth'),
            'knuckle_width': q('palm', 'breadth_mcp_with_soft_tissue'), 'nominal_length': 199.}
    sane(out)
    return out


def _dig(o, keys):
    for k in keys:
        o = o[k]
    return o


def sane(p):
    """Catch a file in cm, inches, metres or for a left hand."""
    tip, bones = p['straight']['middle'][3], np.linalg.norm(np.diff(p['straight']['middle'], axis=0), axis=1)
    if not 150 < tip[1] < 240 or not 80 < bones.sum() < 130:
        raise ValueError(f'Middle fingertip at {tip[1]:.1f} mm is not an adult hand in mm')
    if p['straight']['index'][0, 0] >= p['straight']['little'][0, 0] or p['open']['thumb'][3, 0] > 0:
        raise ValueError('Index and thumb must be on the -X side of a right hand')


def differences(p, items) -> dict:
    """Model minus Personal per joint: x to the little side, y reach, z to the back of the hand.

    items: (name, joint model, Personal finger pose, Personal thumb pose) with thumb pose 'open' or 'reach'.
    """
    out = {}
    for name, rig, fingers, thumb in items:
        out[name] = {f: _off(rig[f].points, p[fingers][f], ('MCP', 'PIP', 'DIP', 'tip')) for f in FINGERS}
        out[name]['thumb'] = (_off(rig['thumb'].points, p['open']['thumb'], ('CMC', 'MCP', 'IP', 'tip')) if thumb == 'open'
                              else _off(rig['thumb'].points[1:], p['reach_thumb'], ('MCP', 'IP', 'tip')))
    return out


def _off(a, b, keys):
    return {k: (np.round(x - y, 1) + 0.).tolist() for k, x, y in zip(keys, a, b)}
