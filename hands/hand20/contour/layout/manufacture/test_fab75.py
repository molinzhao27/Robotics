"""Portable cold verification test for Contour fab75 passive PETG palm frame.

Recomputes the full `rp_frame_v75` build, exact B-Rep hardware/loom overlap check, 234-pose coupled
3D FCL thumb sweep (raw monolith baseline, v57 negative control, and v75 arch-corrected floor),
STL/STEP export, and 2D horizontal Z-layer sliver screen directly from the enclosing clean `hand20`
checkout into `tmp_path` (no pre-existing `../out/` required).

Optionally validates a pre-built report when `CONTOUR_FAB75_REPORT` is explicitly set.
"""
from __future__ import annotations
import hashlib, json, os, subprocess, sys, tempfile
from pathlib import Path

# Independent frozen golden SHA-256 digests (no self-comparison):
EXPECTED_V52_WRIST_STL = '82078ffeefa0aac7431dd3956e16b107d8e67c6eb81d0131a65fab0c347206aa'
EXPECTED_V52_SHELVES_STL = '884ab5819ead1ef0512041a4ca92117d03134fa794b62a4a9ae578dfe573efab'
EXPECTED_V75_FLOOR_STL = '6eb4b087941dc7578b541171924e665da92f24bac76618c07b625fd8bdaba3cb'


def _build_fresh_into(out_dir: Path) -> Path:
    here = Path(__file__).resolve().parent
    hand20_dir = here.parents[2]
    script = here / 'rp_frame_v75.py'
    env = os.environ.copy()
    for var in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS', 'NUMEXPR_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
        env.setdefault(var, '1')
    subprocess.run(
        [sys.executable, '-B', str(script), '--out', str(out_dir), '--hand20', str(hand20_dir)],
        check=True,
        env=env,
    )
    return out_dir / 'results' / 'fab75_rp_frame_report.json'


def _assert_fab75_report(rep_path: Path, out_dir: Path | None) -> None:
    rep = json.loads(rep_path.read_text())

    # 1. Exact B-Rep overlaps (v75 floor + v52 wrist/shelves vs each other & 47 hardware+loom solids)
    assert rep['exact_brep_overlaps_vs_all_hardware_and_looms'] == []

    # 2. Baseline (raw v0.4 monolith): full 234-pose coupled sweep, 0 rule-valid clashes
    raw = rep['raw_v04_monolith_thumb_sweep']
    assert raw['poses_checked'] == 234
    assert raw['clashes_rule_valid'] == 0
    assert raw['min_3d_gap_rule_valid_mm'] >= 0.45

    # 3. Negative control (v57 continuous skirt): MUST fail on current profile with real thumb clashes
    neg = rep['negative_control_v57_thumb_sweep']
    assert neg['poses_checked'] == 234
    assert neg['clashes_rule_valid'] > 0
    assert len(neg['exact_brep_overlaps']['opp55_cmc20']) >= 1
    assert len(neg['exact_brep_overlaps']['opp70_cmc35']) == 2
    assert len(neg['exact_brep_overlaps']['opp83p5_cmc20']) == 2

    # 4. v75 arch-corrected distal_floor: 0 rule-valid clashes across full 0..83.5 deg 234-pose sweep
    v75 = rep['v75_thumb_sweep']
    assert v75['poses_checked'] == 234
    assert v75['clashes_rule_valid'] == 0
    assert v75['min_3d_gap_rule_valid_mm'] >= 0.40
    for pose_name, hits in v75['exact_brep_overlaps'].items():
        assert hits == [], f'Unexpected B-Rep overlap in {pose_name}: {hits}'

    # 5. Independent golden STL hash verification (no geometry drift, no self-comparison)
    assert rep['parts']['contour_rp_v52_wrist']['stl_sha256'] == EXPECTED_V52_WRIST_STL
    assert rep['parts']['contour_rp_v52_distal_shelves']['stl_sha256'] == EXPECTED_V52_SHELVES_STL
    assert rep['parts']['contour_rp_v75_distal_floor']['stl_sha256'] == EXPECTED_V75_FLOOR_STL

    # 6. Grounding, solidity, 2D Z-layer sliver screen, and on-disk STL/STEP integrity
    fl = rep['parts']['contour_rp_v75_distal_floor']
    assert fl['solids'] == 1 and fl['valid'] is True
    assert fl['mesh_zmin_mm'] == 0.0
    assert fl['slice_2d_screen']['max_sliver_area_mm2'] < 0.08

    if out_dir is not None:
        for stem, exp_sha in (
            ('contour_rp_v52_wrist', EXPECTED_V52_WRIST_STL),
            ('contour_rp_v52_distal_shelves', EXPECTED_V52_SHELVES_STL),
            ('contour_rp_v75_distal_floor', EXPECTED_V75_FLOOR_STL),
        ):
            stl_p = out_dir / 'print_stl' / f'{stem}.stl'
            stp_p = out_dir / 'print_step' / f'{stem}.step'
            assert stl_p.is_file() and stp_p.is_file()
            assert hashlib.sha256(stl_p.read_bytes()).hexdigest() == exp_sha


def test_fab75_report(tmp_path: Path):
    explicit = os.environ.get('CONTOUR_FAB75_REPORT')
    if explicit:
        rep_path = Path(explicit)
        _assert_fab75_report(rep_path, out_dir=None)
    else:
        rep_path = _build_fresh_into(tmp_path)
        _assert_fab75_report(rep_path, out_dir=tmp_path)


if __name__ == '__main__':
    explicit = os.environ.get('CONTOUR_FAB75_REPORT')
    if explicit:
        _assert_fab75_report(Path(explicit), out_dir=None)
    else:
        with tempfile.TemporaryDirectory(prefix='fab75_test_') as td:
            td_path = Path(td)
            rep_path = _build_fresh_into(td_path)
            _assert_fab75_report(rep_path, out_dir=td_path)
    print('fab75 clean-checkout verification tests: ALL PASSED')
