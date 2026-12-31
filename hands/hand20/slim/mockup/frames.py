"""Slim joint frames for the passive mockup, read from inputs.json.

inputs.json is the immutable historical s0.2 archive. The R120 L8 fit kit
uses read_slim() in memory. Use python -m tools.passive_kit for current parts.
Frames, signs and units are the Slim ones: mm, degrees, +Y distal, +Z dorsal,
every bend turns about local -X, every base axis about local -Z.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from math import cos, radians, sin
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SNAPSHOT = HERE / 'inputs.json'
FINGERS = ('index', 'middle', 'ring', 'little')
DIGITS = (*FINGERS, 'thumb')


def _read_option_c_tip_profiles(root: Path, lengths_by_digit: dict[str, list[float]]) -> dict | None:
    """Pull compact verified Option C fingertip stations when live Slim uses Option C lengths."""
    if lengths_by_digit['middle'][2] < 28.0:
        return None
    from verification.fingertips.option_c import load_all_option_c_references
    refs = load_all_option_c_references(verify_digests=True)
    out = {}
    for d, r in refs.items():
        L = float(r.L3_mm)
        ys = np.array([
            11.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 24.0,
            *(y for y in (26.0, 27.0, 28.0) if y < L - 1.2),
            L - 1.2, L - 0.5, L - 0.12,
        ], dtype=float)
        ys = np.unique(np.clip(ys, 11.0, L - 0.08))
        zd, zp = r.eval_envelope_z(ys)
        nz, _ = r.eval_nail(ys)
        zd_out = np.where(np.isfinite(nz), np.maximum(zd, nz), zd)
        hw = r.eval_plan_half_width(ys)
        stations = [
            [round(float(y), 3), round(float(a), 3), round(float(b), 3), round(float(w), 3)]
            for y, a, b, w in zip(ys, zd_out, zp, hw)
            if np.isfinite(a) and np.isfinite(b) and np.isfinite(w)
        ]
        out[d] = {
            'L3_mm': round(L, 3),
            'apex_z_mm': round(float(r.apex_z_mm), 3),
            'digest': r.digests['option_c_reference.json'],
            'stations': stations,
        }
    return out


def read_slim(root: Path) -> dict:
    """Pull every number the mockup uses out of the live Slim profile and palm."""
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from slim import palm as SP, profile as P
    source = root / 'slim/architecture/profile.json'
    lengths_by_digit = {d: list(P.lengths(d)) for d in DIGITS}
    out = {
        'schema': 'hand20.mockup.inputs.v1',
        'source': {'file': 'slim/architecture/profile.json', 'schema': P.CONFIG['schema'],
                   'sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
                   'skeleton_sha256': hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()},
        'lengths': lengths_by_digit,
        'spread_offset': P.CONFIG['spread_offset'],
        'cmc_offset': P.CONFIG['digits']['thumb']['cmc_offset'],
        'thumb_roll': P.CONFIG['digits']['thumb']['roll'],
        'thumb_seat_cant_deg': P.CONFIG['digits']['thumb']['seat_cant_deg'],
        'drive_stack_x': list(P.drive_stack()),
        'tip_allowance': P.CONFIG['interface']['tip_allowance'],
        'pip_derate': P.CONFIG['finger_limits']['pip_derate'],
        'guard_xy': [list(xy) for xy in SP.guard_xy()],
        'finger_dy': dict(SP._finger_dy()),
        'joints': [{'name': j.name, 'digit': j.digit, 'parent': j.parent,
                    'origin': np.round(j.origin, 12).tolist(), 'axis': list(j.axis),
                    'limits': list(j.limits)} for j in P.joints()],
        'poses': {n: {k: v for k, v in q.items() if v} for n, q in P.POSES.items()},
    }
    tip_c = _read_option_c_tip_profiles(root, lengths_by_digit)
    if tip_c is not None:
        out['tip_profile_c'] = tip_c
    return out


DATA = json.loads(SNAPSHOT.read_text()) if SNAPSHOT.exists() else None
JOINTS = {j['name']: j for j in DATA['joints']} if DATA else {}
POSES = DATA['poses'] if DATA else {}


def rot(axis, angle) -> np.ndarray:
    x, y, z = axis
    K, a, T = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]]), radians(angle), np.eye(4)
    T[:3, :3] += sin(a) * K + (1 - cos(a)) * (K @ K)
    return T


def shift(x=0., y=0., z=0.) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = x, y, z
    return T


def frames(pose='neutral') -> dict[str, np.ndarray]:
    """T_palm,link for a named pose or a sparse mapping of joint angles."""
    q = POSES[pose] if isinstance(pose, str) else pose
    unknown = set(q) - set(JOINTS)
    if unknown:
        raise KeyError(f'Unknown joints {sorted(unknown)}')
    F = {'palm': np.eye(4)}
    for n, j in JOINTS.items():
        F[n] = F[j['parent']] @ np.array(j['origin']) @ rot(j['axis'], q.get(n, 0.))
    return F


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', type=Path, default=HERE.parents[1], help='hand20 folder holding slim/')
    ap.add_argument('--check', action='store_true', help='Check the active R120 L8 registration')
    ap.add_argument('--out', type=Path, help='Optional new file for a diagnostic copy of the active frames')
    a = ap.parse_args()
    live = read_slim(a.root.resolve())
    from tools.passive_kit.target import registration
    model = registration(live, sys.modules[__name__])
    if a.out:
        if a.out.resolve() == SNAPSHOT.resolve():
            ap.error('inputs.json is the immutable s0.2 archive')
        with a.out.open('x') as f:
            json.dump(live, f, indent=1)
            f.write('\n')
    print(model['model'], 'geometry SHA-256', model['geometry_sha256'])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
