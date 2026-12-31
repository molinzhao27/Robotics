"""Portable regression tests for drop-in hand20/contour/layout (v4.2 ready, 399 deduplicated parts)."""
import argparse, json, os, sys
from pathlib import Path
import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG.parents[2]))

from hand20.contour.layout import frames as F


def test_clean_source():
    for needle in ('/' + 'home' + '/', '/' + 'Users' + '/'):
        bad = []
        for p in [*PKG.rglob('*.py'), *PKG.rglob('*.sh'), *PKG.rglob('*.md'), *PKG.rglob('*.json')]:
            if needle in p.read_text(errors='ignore'):
                bad.append(str(p.relative_to(PKG)))
        assert not bad, f'Private paths ({needle}) in source: {bad}'
    logs = list(PKG.rglob('*.log'))
    assert not logs, f'Logs found in source tree: {logs}'


def test_poses_drum_sign_and_fairing_datums():
    poses = json.loads((PKG / 'config' / 'poses.json').read_text())['poses']
    for name in ('neutral', 'rest', 'graceful', 'fist', 'pinch_index'):
        assert F.rule_breaks(poses[name]) == [], f'{name} broke rules'
    fair = json.loads((PKG / 'config' / 'fairing_datums.json').read_text())
    assert fair['schema'] == 'contour.fairing_datums.v0.4'
    # Verify live corrected spread-compensation sign in frames.drum_angle (-s * 0.3 * deg(sin(spread)) / 9.5)
    q_idx = F.pose({'index_spread': 10.0})
    q_lit = F.pose({'little_spread': 10.0})
    assert F.drum_angle('index', q_idx) > 0.0, 'index (side=-1) +spread must yield positive drum compensation'
    assert F.drum_angle('little', q_lit) < 0.0, 'little (side=+1) +spread must yield negative drum compensation'


def test_gear_phase_and_negative_inversion():
    """Verify all 8 miter joints mesh cleanly with pinion_angle() at nonzero flexion AND fail if sign is inverted."""
    import manifold3d as mf
    from hand20.contour import gears as G

    def to_mf(shape):
        v, f = shape.tessellate(0.004, 0.25)
        v = np.array([p.toTuple() for p in v])
        f = np.array(f)
        _, i, k = np.unique(np.round(v, 5), axis=0, return_index=True, return_inverse=True)
        v, f = v[i], k.reshape(-1)[f]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
        m = mf.Manifold(mf.Mesh64(vert_properties=v, tri_verts=f.astype(np.uint64)))
        assert m.status() == mf.Error.NoError
        return m

    for d in F.FINGERS:
        mirror = F.CONFIG['digits'][d]['side'] < 0
        for j in ('mcp', 'pip'):
            jid = f'{d}_{j}'
            parts = G.drive(jid, mirror=mirror, exclude=('dowel',))
            names = {p.name for p in parts}
            assert 'dowel' not in names and len(parts) == 10, f'Expected 10 deduplicated parts for {jid}, got {len(parts)}'
            pmap = {p.name: p.shape for p in parts}
            pm = to_mf(pmap['pinion']).trim_by_plane((0., 1., 0.), -5.6)
            gm = to_mf(pmap['joint_gear']).trim_by_plane((-1., 0., 0.) if mirror else (1., 0., 0.), 3.2)
            # Use q=22.5 deg (2*q=45 deg = 2.5 pitches for z=20) so sign inversion hits dead-center tooth-on-tooth
            q = 22.5
            g_q = gm.rotate((-q, 0.0, 0.0))
            ang = G.pinion_angle(jid, q, mirror=mirror)
            p_ok = pm.rotate((0.0, ang, 0.0))
            p_bad = pm.rotate((0.0, -ang, 0.0))  # negative control: old inverted assemble.py sign
            ov_ok = float((p_ok ^ g_q).volume())
            gap_ok = float(p_ok.min_gap(g_q, 0.05))
            ov_bad = float((p_bad ^ g_q).volume())
            assert ov_ok < 1e-4 and 0.008 <= gap_ok <= 0.015, f'{jid} phase failed: ov={ov_ok}, gap={gap_ok}'
            assert ov_bad > 0.5, f'{jid} negative inversion check failed to detect clash: ov_bad={ov_bad}'


def verify_v42_audit(out_dir: Path, poses=('neutral', 'rest', 'graceful', 'fist', 'pinch_index')):
    audit_path = out_dir / 'results' / 'v42_audit.json'
    assert audit_path.is_file(), f'Missing v42_audit.json at {audit_path}'
    d = json.loads(audit_path.read_text())
    assert d['zero_a1_finger_proxies'] is True
    assert d['palm_v04_brep_overlaps'] == []
    assert d['thumb_registration_error_mm'] < 1e-9
    for pose in poses:
        assert pose in d['poses'], f'Required pose {pose!r} missing from {audit_path}'
        p = d['poses'][pose]
        assert p['rule_breaks'] == []
        assert p['little_coupling']['allowed'] is True
        assert p['total_parts'] == 399, f'{pose} expected 399 deduplicated parts, got {p["total_parts"]}'
        assert p['gear_parts'] == 80, f'{pose} expected 80 gear parts (dowels owned by metal v4.2), got {p["gear_parts"]}'
        assert p['gear_phase_misaligned'] == [], f'{pose} misaligned gears: {p["gear_phase_misaligned"]}'
        assert p['d1_index_harness_vs_middle_strand_D_mm'] > 1.5
        for k, v in p['contacts'].items():
            assert v == [], f'{pose} contact in {k}: {v}'
        for dig, dv in p['per_finger_c03_strands_vs_carrier_and_bridges'].items():
            if dig != 'little':
                assert dv['contacts'] == [], f'{pose} {dig} carrier/bridge contact: {dv}'
    for s in d['path_samples']:
        assert s['rule_breaks'] == []
        assert s['little_allowed'] is True
        assert s['contacts']['c_palm'] == []
        assert s['contacts']['thumb_palm'] == []
        assert s['contacts']['thumb_c03'] == []


def test_v42_audit():
    """Pytest entry point for v42_audit.json verification. Set CONTOUR_V42_OUT_DIR to an assembly --out directory."""
    raw = os.environ.get('CONTOUR_V42_OUT_DIR') or os.environ.get('CONTOUR_AUDIT_OUT_DIR')
    if not raw:
        import pytest
        pytest.skip('Set CONTOUR_V42_OUT_DIR=/path/to/out containing results/v42_audit.json to run full assembly audit')
    poses_env = os.environ.get('CONTOUR_V42_POSES', 'neutral,rest,graceful,fist,pinch_index')
    poses = tuple(s.strip() for s in poses_env.split(',') if s.strip())
    verify_v42_audit(Path(raw), poses=poses)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, default=None)
    ap.add_argument('--poses', default='neutral,rest,graceful,fist,pinch_index')
    a = ap.parse_args()
    test_clean_source()
    test_poses_drum_sign_and_fairing_datums()
    test_gear_phase_and_negative_inversion()
    if a.out is not None:
        verify_v42_audit(a.out, tuple(s.strip() for s in a.poses.split(',') if s.strip()))
    print('ALL hand20/contour/layout v4.2 TESTS PASSED')
