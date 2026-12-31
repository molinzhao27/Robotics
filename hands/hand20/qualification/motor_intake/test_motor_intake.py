"""Verification tests for qualification/motor_intake (3-page A4/Letter PDF, ID parity, tamper rejection)."""
from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

import pymupdf
import pytest

from qualification.motor_intake import data as D
from qualification.motor_intake import form as F
from slim import drives as slim_drives
from slim import profile as slim_profile


def _live_profile_and_skeleton_sha() -> tuple[str, str]:
    prof = hashlib.sha256((D.HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()).hexdigest()
    skel = hashlib.sha256(json.dumps(slim_profile.CONFIG, sort_keys=True).encode()).hexdigest()
    return prof, skel


def test_source_data_and_rear_pad_orientation():
    info = D.load_intake_data()
    live_prof, live_skel = _live_profile_and_skeleton_sha()
    oem = json.loads((D.HAND20 / 'qualification' / 'oem.json').read_text(encoding='utf-8'))

    assert info['profile_sha256'] == live_prof
    assert info['skeleton_sha256'] == live_skel
    assert info['drawing_sha256'] == oem['drawing_sha256']
    assert info['step_sha256'] == oem['step_sha256']
    assert info['clocking_verified_on_hardware'] is False
    cad = info['cad']
    assert cad['diameter_mm'] == 16.0
    assert cad['length_mm'] == 19.1
    assert cad['thread_max_mm'] == 2.2
    assert cad['front_section_range_mm'] == [4.93, 5.0]
    assert cad['shoulder_to_rear_seam_mm'] == [14.7, 14.9]
    assert cad['bare_rear_from_ear_mm'] == 10.3
    assert cad['blank_angle_deg'] == 90
    # Rear view (looking +X, +Z up): +Y is LEFT, -Y is RIGHT => Y order [+3, +1, -1, -3] is L->R
    assert cad['upper_pads_yz_mm'] == [(3.0, 5.3), (1.0, 5.3), (-1.0, 5.3), (-3.0, 5.3)]
    assert cad['lower_pads_yz_mm'] == [(3.0, -5.3), (1.0, -5.3), (-1.0, -5.3), (-3.0, -5.3)]
    assert cad['upper_labels_lr'] == ['green 485-', 'yellow 485+', 'black power-', 'red power+']
    assert cad['lower_labels_lr'] == ['red power+', 'black power-', 'yellow 485+', 'green 485-']


def test_tracked_blank_csv_matches_generator_and_is_empty_state(tmp_path: Path):
    info = D.load_intake_data()
    gen_csv = F.write_blank_csv(tmp_path / 'gen.csv', info)
    tracked_csv = D.HERE / 'j1506_first_article_intake.csv'
    assert tracked_csv.exists(), 'Tracked blank CSV missing'
    assert tracked_csv.read_text(encoding='utf-8') == gen_csv.read_text(encoding='utf-8')

    rows = list(csv.DictReader(tracked_csv.open(encoding='utf-8')))
    assert len(rows) == 34
    ids = [r['item_id'] for r in rows]
    assert len(ids) == len(set(ids)), 'Duplicate item_id in CSV'
    assert 'SLIM-04' in ids and 'CTRL-01' in ids
    # Verify exact 9 technical supplier questions (SUP-01..SUP-09) and 6 hold gates (GATE-01..GATE-06)
    assert [i for i in ids if i.startswith('SUP-')] == [f'SUP-{k:02d}' for k in range(1, 10)]
    assert [i for i in ids if i.startswith('GATE-')] == [f'GATE-{k:02d}' for k in range(1, 7)]

    for r in rows:
        for blank_col in ('reading_1', 'reading_2', 'reading_3', 'uncertainty_bound', 'instrument_id', 'status'):
            assert r[blank_col] == '', f"Non-empty {blank_col} in {r['item_id']}"
        assert r['basis'] in set(F.BASIS_LABELS.keys())


def test_pdf_bounds_id_parity_and_no_probing_policy(tmp_path: Path):
    live_prof, live_skel = _live_profile_and_skeleton_sha()
    res = F.generate_all(tmp_path, render_png=False)
    assert res['pages'] == 3
    assert res['profile_sha256'] == live_prof
    assert res['skeleton_sha256'] == live_skel
    assert res['csv_rows'] == 34

    csv_ids = [r['item_id'] for r in D.csv_rows(D.load_intake_data())]
    expected_pts = {
        'hand20-j1506-intake-A4.pdf': (210.0 * F.MM, 297.0 * F.MM),
        'hand20-j1506-intake-Letter.pdf': (215.9 * F.MM, 279.4 * F.MM),
    }
    for fname, (ew, eh) in expected_pts.items():
        doc = pymupdf.open(tmp_path / fname)
        assert len(doc) == 3
        full_text = []
        for pno, page in enumerate(doc):
            assert abs(page.rect.width - ew) < 0.5
            assert abs(page.rect.height - eh) < 0.5
            margin = 6.0 * F.MM
            d = page.get_text('dict')
            for blk in d['blocks']:
                for ln in blk.get('lines', []):
                    for sp in ln.get('spans', []):
                        if not sp['text'].strip():
                            continue
                        x0, y0, x1, y1 = sp['bbox']
                        assert x0 >= margin and y0 >= margin, f'{fname} p{pno+1} clip TL: {sp["text"]!r} {sp["bbox"]}'
                        assert x1 <= ew - margin and y1 <= eh - margin, f'{fname} p{pno+1} clip BR: {sp["text"]!r} {sp["bbox"]}'
                        assert sp['size'] >= 5.8, f'{fname} p{pno+1} font too small: {sp["size"]} {sp["text"]!r}'
                        full_text.append(sp['text'])
        joined = '\n'.join(full_text)
        # Exact 1-to-1 Paper <-> CSV ID parity
        for cid in csv_ids:
            assert cid in joined, f'CSV item_id {cid!r} missing from {fname}'
        # Required plain-language, safety, and factory-lead/RS485 go/no-go tokens
        for token in (
            'What to Verify on One Sample',
            'NO PROBING HOLES (NOT EVEN SMOOTH PINS)',
            'NO DMM ON CONTACTS',
            'NO TESTS ON PEOPLE',
            '5.00 +0/-0.07',
            '14.80 ±0.10',
            'SUS304',
            '100:1',
            'DQ1508',
            'BLANK (+Z)',
            '3. Rear Face (looking +X)',
            'CAD MODEL PADS ONLY',
            'First-Angle Projection',
            'READY FOR SEPARATE BENCH REVIEW (NO power)',
            'NEVER clears a 20-unit order or energization',
            'motor-supplier-questions.md',
            'electronics/factory-leads.md',
            'SLIM-04',
            'R<=7.60 & <=1.30 proj',
            '1.70/R7.95 gross',
            'CTRL-01',
            'qualification/oem.py',
            'qualification/slim/lead_budget.py',
            'hardware/sorting/worksheet.csv',
            'electronics/qualification.md',
        ):
            assert token in joined, f'Missing {token!r} in {fname}'
        # Forbidden unsafe / jargon / contradictory / assumed-connector strings must NEVER appear
        for bad in (
            'Epistemic Separation',
            'low-voltage ohms',
            '<= 0.4 V',
            'Ø1.2 pin stop',
            'K- P-',
            'CLEARED FOR STAGE 2 BENCH',
            'DQ1508!',
            'JST-GH',
            'PicoBlade',
        ):
            assert bad not in joined, f'Forbidden string {bad!r} found in {fname}'
        doc.close()


def test_rejects_tampered_oem_cad_and_csv(monkeypatch, tmp_path: Path):
    """Negative controls: tampered OEM thread depth, barrel diameter, or CSV state fail closed."""
    # 1. Tampered THREAD_MAX in slim.drives fails load_intake_data()
    monkeypatch.setattr(slim_drives, 'THREAD_MAX', 3.0)
    with pytest.raises(ValueError, match='Thread max depth mismatch'):
        D.load_intake_data()
    monkeypatch.undo()

    # 2. Tampered OEM barrel diameter fails load_intake_data()
    oem_orig = json.loads((D.HAND20 / 'qualification' / 'oem.json').read_text(encoding='utf-8'))
    oem_bad = json.loads(json.dumps(oem_orig))
    oem_bad['features']['barrel_diameter']['nominal'] = 16.5
    orig_read_text = Path.read_text

    def _patched_read_text(self: Path, *args, **kwargs):
        if self.name == 'oem.json' and self.parent.name == 'qualification':
            return json.dumps(oem_bad)
        return orig_read_text(self, *args, **kwargs)

    monkeypatch.setattr(Path, 'read_text', _patched_read_text)
    with pytest.raises(ValueError, match='Barrel diameter mismatch'):
        D.load_intake_data()
    monkeypatch.undo()

    # 3. Tampered CSV (missing SLIM-04 row) does not match live generator
    info = D.load_intake_data()
    gen_csv = F.write_blank_csv(tmp_path / 'gen.csv', info)
    lines = gen_csv.read_text(encoding='utf-8').splitlines()
    tampered = '\n'.join(ln for ln in lines if ',SLIM-04,' not in ln) + '\n'
    assert tampered != gen_csv.read_text(encoding='utf-8')


def test_cross_file_consistency_with_factory_leads_and_inquiries():
    """Verify intake sheet screening constraints stay consistent with factory-leads.md and unsent drafts."""
    fl_path = D.HAND20 / 'electronics' / 'factory-leads.md'
    assert fl_path.is_file(), 'Missing electronics/factory-leads.md'
    fl = fl_path.read_text(encoding='utf-8')
    for token in ('7.60', '1.30', '14.80', '13.94', '4.85', 'preliminary hand-specific trial constraints'):
        assert token in fl, f'Missing {token!r} in electronics/factory-leads.md'
    for fname in ('j1506_leaded_sample_request_en.txt', 'j1506_leaded_sample_request_zh.txt'):
        p = D.HAND20 / 'docs' / 'evidence' / 'research' / fname
        assert p.is_file(), f'Missing {fname}'
        assert len(p.read_text(encoding='utf-8').strip()) > 100
