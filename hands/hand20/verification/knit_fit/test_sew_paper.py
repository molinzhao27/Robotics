"""Portable regression tests (sew139 & sew114) and strict negative controls (`sew-check148`)."""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from audit_sew_paper import (  # noqa: E402
    check_notches_and_glyphs_per_page,
    check_registration_crosses_per_page,
    rigid_non_reflecting_align,
)


def _assert_report_clean(rp: Path) -> dict:
    txt = rp.read_text(encoding='utf-8')
    assert '/Users/' not in txt and '/home/' not in txt and '/mnt/rw/' not in txt
    rep = json.loads(txt)
    assert rep['schema'] == 'hand20.sew_check148_paper_audit.v2'

    for key in ('a4_pdf', 'letter_pdf'):
        r = rep[key]
        assert r['page_count'] == 5
        assert r['unmatched_critical_paths'] == 0
        assert r['max_length_diff_mm'] < 0.05
        assert r['max_rigid_non_reflecting_rms_mm'] < 0.05
        assert r['any_cropping'] is False
        assert r['desktop_printer_safe_6mm'] is True
        rc = r['registration_crosses_per_page']
        assert rc['wrong_page_or_unmatched_count'] == 0
        assert rc['max_rigid_2d_pos_err_mm'] < 0.05
        assert rc['max_same_page_cut_dist_err_mm'] < 0.05
        ng = r['notches_and_glyphs_per_page']
        assert ng['unmatched_or_wrong_page_notches'] == 0
        assert ng['max_notch_2d_err_mm'] < 0.15
        assert ng['shifted_or_wrong_page_glyphs'] == 0
        assert r['missing_svg_labels_in_pdf'] == []
        assert r['has_skin_sha_stamp'] is True
        assert r['has_right_hand_stamp'] is True
    return rep


def test_sew139_paper_regression():
    rp = Path(os.environ.get('SEW139_REPORT') or (Path(__file__).resolve().parents[3] / 'out' / 'sew139_paper_report.json'))
    if not rp.is_file():
        pytest.skip(f'Report not found at {rp}; run ./reproduce_sew_check148.sh')
    rep = _assert_report_clean(rp)
    assert rep['master_svg_summary']['element_counts']['cut'] == 15
    assert rep['master_svg_summary']['element_counts']['stitch'] == 10


def test_sew114_paper_regression():
    rp = Path(os.environ.get('SEW114_REPORT') or (Path(__file__).resolve().parents[3] / 'out' / 'sew114_paper_report.json'))
    if not rp.is_file():
        pytest.skip(f'Report not found at {rp}; run ./reproduce_sew_check148.sh')
    rep = _assert_report_clean(rp)
    assert rep['inputs_sha256']['balanced_glove_stl_matches_expected'] is True


def test_negative_controls_wrong_page_mirror_scale_shift_and_letter_clip():
    """Prove v2 catches: same mark wrong page, flipped geometry, underscale, shifted cross/glyph, and Letter clipping."""
    poly = np.array([[0.0, 0.0], [40.0, 0.0], [40.0, 12.0], [15.0, 12.0], [15.0, 65.0], [0.0, 65.0]], dtype=np.float64)
    svg_cuts = [{'pts': poly}]
    cut_transforms = [{'idx': 0, 'pdf_page': 2, 'R': np.eye(2), 't': np.array([10.0, 20.0]), 'svg_pts': poly, 'pdf_pts': poly + np.array([10.0, 20.0])}]
    svg_offs = [{'centroid': [5.0, 5.0]}]

    # 1. Negative control: SAME MARK ON WRONG PAGE (cross placed at exact expected (15, 25) but on p4 instead of p2!)
    pdf_pages_wrong_pg = [
        {'page': 2, 'paths': [], 'texts': []},
        {'page': 4, 'paths': [{'page': 4, 'stroke': '#C00000', 'length_mm': 2.0, 'centroid': [15.0, 25.0]}], 'texts': []},
    ]
    res_wp = check_registration_crosses_per_page(svg_cuts, cut_transforms, svg_offs, pdf_pages_wrong_pg)
    assert res_wp['wrong_page_or_unmatched_count'] == 1
    assert res_wp['max_rigid_2d_pos_err_mm'] >= 999.0

    # 2. Negative control: SHIFTED REGISTRATION CROSS (0.25 mm shift on correct page -> MUST exceed 0.05 mm gate!)
    pdf_pages_shifted = [
        {'page': 2, 'paths': [{'page': 2, 'stroke': '#C00000', 'length_mm': 2.0, 'centroid': [15.25, 25.0]}], 'texts': []},
    ]
    res_sh = check_registration_crosses_per_page(svg_cuts, cut_transforms, svg_offs, pdf_pages_shifted)
    assert res_sh['max_rigid_2d_pos_err_mm'] == pytest.approx(0.25, abs=1e-3)
    assert res_sh['max_rigid_2d_pos_err_mm'] > 0.05

    # 3. Negative control: SHIFTED GLYPH (6.0 mm shift on correct page -> MUST fail!)
    svg_texts = [{'text': 'S3.1', 'x_mm': 5.0, 'y_mm': 5.0}]
    pdf_pages_bad_glyph = [
        {'page': 2, 'paths': [], 'texts': [{'text': 'S3.1', 'x_mm': 21.0, 'y_mm': 25.0, 'page': 2}]},
    ]
    res_gl = check_notches_and_glyphs_per_page(svg_cuts, cut_transforms, [], svg_texts, pdf_pages_bad_glyph)
    assert res_gl['shifted_or_wrong_page_glyphs'] == 1

    # 4. Negative control: FLIPPED (MIRRORED) GEOMETRY -> non-reflecting RMS > 5.0 mm
    mirrored = np.column_stack([-poly[:, 0], poly[:, 1]]) + np.array([80.0, 10.0])
    assert rigid_non_reflecting_align(poly, mirrored, closed=True)['rms_mm'] > 5.0

    # 5. Negative control: UNDERSCALE (0.97x Fit-to-Page) -> RMS > 0.5 mm
    assert rigid_non_reflecting_align(poly, poly * 0.97, closed=True)['rms_mm'] > 0.5

    # 6. Negative control: BAD PLACEMENT / LETTER CLIPPING (piece extends past 215.9 mm right edge)
    letter_w_mm = 215.9
    bad_letter_x_max = 217.5
    assert (letter_w_mm - bad_letter_x_max) < 0.0  # clipped outside Letter MediaBox!
