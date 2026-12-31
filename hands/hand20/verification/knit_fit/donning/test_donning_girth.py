"""Portable verification tests for donning139 geometry-only wrist pass-over girth audit."""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest


def test_donning139_report_integrity():
    rp = Path(os.environ.get('DONNING139_REPORT') or (Path(__file__).resolve().parents[4] / 'out' / 'donning139_report.json'))
    if not rp.is_file():
        pytest.skip(f'Report not found at {rp}; set DONNING139_REPORT or run ./reproduce_donning139.sh')
    txt = rp.read_text(encoding='utf-8')
    assert '/Users/' not in txt and '/home/' not in txt and '/mnt/rw/' not in txt
    rep = json.loads(txt)

    assert rep['schema'] == 'hand20.donning139_wrist_passover.v1'
    assert rep['rigid_assembly_parts_included'] == 423
    assert set(rep['postures'].keys()) >= {'neutral_rigid', 'thumb_tucked_mild', 'thumb_folded_deep'}

    # Monotonic geometric bounds: oblique minimax <= Y-normal; palm_no_thumb <= neutral_rigid
    nr = rep['postures']['neutral_rigid']
    nt = rep['palm_excluding_thumb_staged']
    assert nr['oblique_minimax_pass_over']['minimax_girth_mm'] <= nr['y_normal_palm_plus_thumb_peak_mm'] + 1.5
    assert nt['y_normal_peak_mm'] <= nr['y_normal_palm_plus_thumb_peak_mm']
    assert rep['sew114_unstretched_mm']['inner_collar_skirt'] < 150.0
