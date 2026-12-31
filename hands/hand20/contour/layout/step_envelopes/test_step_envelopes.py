"""Portable regression test for additive hand20/contour/layout/step_envelopes/.

Supports both pytest (set CONTOUR_STEP_ENVELOPES_OUT_DIR=/path/to/out for full staged audit;
clean-source and broken-stimulus negative controls always run) and standalone CLI (--out).
"""
from __future__ import annotations
import argparse, json, os
from pathlib import Path

PKG = Path(__file__).resolve().parent


def test_clean_source():
    for needle in ('/' + 'home' + '/', '/' + 'Users' + '/', '/' + 'mnt' + '/rw/'):
        bad = [p.name for p in PKG.glob('*') if p.is_file() and needle in p.read_text(errors='ignore')]
        assert not bad, f'Private/host path ({needle}) found in step_envelopes: {bad}'


def verify_audit(out_dir: Path):
    audit_path = out_dir / 'results' / 'step_envelopes_audit.json'
    assert audit_path.is_file(), f'Missing step_envelopes_audit.json at {audit_path}'
    d = json.loads(audit_path.read_text())
    assert d['overlay_16_ref']['solids'] == 16
    for pose in ('neutral', 'graceful'):
        assert pose in d['poses'], f'Required pose {pose!r} missing from {audit_path}'
        r = d['poses'][pose]
        assert r['total_solids'] == 399, f'{pose} expected 399 solids, got {r["total_solids"]}'
        assert r['canonical_mech_solids'] == 383
        assert r['ref_envelope_solids'] == 16
        assert r['duplicate_names'] == []
        assert r['missing_canonical_solids'] == []
        assert r['gear_dowels'] == []
        assert r['metal_dowel_count'] == 8
        assert r['max_envelope_bbox_err_vs_glb_mm'] <= 0.003, f'{pose} bbox err too large: {r["max_envelope_bbox_err_vs_glb_mm"]}'
        assert r['max_envelope_rgb_err'] <= 0.005, f'{pose} envelope RGB err: {r["max_envelope_rgb_err"]}'
        assert r['max_canonical_bbox_drift_mm'] <= 1e-4, f'{pose} canonical bbox drift: {r["max_canonical_bbox_drift_mm"]}'
        assert r['max_canonical_vol_drift_mm3'] <= 1e-3, f'{pose} canonical vol drift: {r["max_canonical_vol_drift_mm3"]}'
        assert r['max_canonical_rgb_drift'] <= 0.005, f'{pose} canonical RGB drift: {r["max_canonical_rgb_drift"]}'
        assert r['all_8_pinions_clear'] is True, f'{pose} pinion check failed'
        for ename, ed in r['envelope_checks'].items():
            assert ename.startswith('ref_env_') and ed['role'] == 'reference_envelope'
            assert ed['valid'] is True and ed['solids'] == 1
            assert ed['vol_analytic_rel_err'] < 1e-4
            assert ed['vol_glb_rel_err'] < 0.02   # tessellation chord tolerance on R1.2 cylinders


def _minimal_valid_audit() -> dict:
    env = {'role': 'reference_envelope', 'valid': True, 'solids': 1, 'vol_analytic_rel_err': 0.0, 'vol_glb_rel_err': 0.001}
    pose_ok = {
        'total_solids': 399, 'canonical_mech_solids': 383, 'ref_envelope_solids': 16,
        'duplicate_names': [], 'missing_canonical_solids': [], 'gear_dowels': [], 'metal_dowel_count': 8,
        'max_envelope_bbox_err_vs_glb_mm': 0.00222, 'max_envelope_rgb_err': 0.0,
        'max_canonical_bbox_drift_mm': 0.0, 'max_canonical_vol_drift_mm3': 0.0007, 'max_canonical_rgb_drift': 0.0,
        'all_8_pinions_clear': True, 'envelope_checks': {'ref_env_pcb': env},
    }
    return {'overlay_16_ref': {'solids': 16}, 'poses': {'neutral': dict(pose_ok), 'graceful': dict(pose_ok)}}


def test_verify_audit_rejects_broken_stimuli(tmp_path: Path):
    """Negative controls: verify_audit must reject pinion clash, duplicate dowel, solid count drift, and bbox drift."""
    import pytest
    res_dir = tmp_path / 'results'
    res_dir.mkdir(parents=True, exist_ok=True)
    # Baseline synthetic passes
    (res_dir / 'step_envelopes_audit.json').write_text(json.dumps(_minimal_valid_audit()))
    verify_audit(tmp_path)

    for label, mutator in (
        ('pinion_clash', lambda d: d['poses']['graceful'].__setitem__('all_8_pinions_clear', False)),
        ('duplicate_dowel', lambda d: d['poses']['neutral'].__setitem__('gear_dowels', ['gear_index_mcp_dowel'])),
        ('missing_solid', lambda d: d['poses']['neutral'].__setitem__('total_solids', 398)),
        ('envelope_bbox_drift', lambda d: d['poses']['graceful'].__setitem__('max_envelope_bbox_err_vs_glb_mm', 0.05)),
    ):
        bad = _minimal_valid_audit()
        mutator(bad)
        (res_dir / 'step_envelopes_audit.json').write_text(json.dumps(bad))
        with pytest.raises(AssertionError, match='.'):
            verify_audit(tmp_path)


def test_audit():
    """Pytest entry point for staged step_envelopes_audit.json verification."""
    raw = os.environ.get('CONTOUR_STEP_ENVELOPES_OUT_DIR') or os.environ.get('CONTOUR_ALL60_OUT_DIR')
    if not raw:
        import pytest
        pytest.skip(
            'Set CONTOUR_STEP_ENVELOPES_OUT_DIR=/path/to/out containing results/step_envelopes_audit.json '
            'to run staged 399-solid STEP audit'
        )
    verify_audit(Path(raw))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True, type=Path)
    a = ap.parse_args()
    test_clean_source()
    verify_audit(a.out)
    print('ALL step_envelopes TESTS PASSED')
