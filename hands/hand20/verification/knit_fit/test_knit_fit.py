"""Standalone clean-snapshot regression tests for hand20.verification.knit_fit (`knit-fit92`).

Runs WITHOUT any outside report or environment and exercises:
  1. Bad controls (clocking 39 deg, stale -6% label, +30% cap bulge).
  2. Good control with asymmetric palmar eased tuck (NO forced equal seam lengths), curvilinear clocking, grain alignment.
  3. Drape solver buckling contrast (taut -5.5% vs +15% slack).
  4. Optional live `KNIT_FIT92_REPORT` assertions (matched pairs PASS, swapped forms REJECT, knit81/knit76 FAIL, zero path leaks).
"""
from __future__ import annotations
import importlib.util, json, math, os
from pathlib import Path
import numpy as np


def _load_mod(name: str):
    spec = importlib.util.spec_from_file_location(name, str(Path(__file__).resolve().parent / f'{name}.py'))
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def test_bad_controls_clocking_stale_label_and_cap_bulge(tmp_path: Path):
    audit = _load_mod('audit_knit_fit')
    bad_svg = """<svg xmlns="http://www.w3.org/2000/svg" width="120.00mm" height="140.00mm" viewBox="0 0 120.00 140.00">
<text x="10" y="10">Ease: -6% circ / -3% axial</text>
<rect x="10" y="10" width="100.00" height="15.00"/>
<g id="MIDDLE_TRIAL">
  <polygon class="cut" points="10.00,133.00 10.00,130.00 10.00,50.00 24.00,45.00 24.00,40.00 33.30,38.00 42.50,45.00 51.70,38.00 61.00,40.00 61.00,45.00 75.00,50.00 78.00,50.00 78.00,130.00 78.00,133.00"/>
  <polygon class="stitch" points="10.00,130.00 10.00,50.00 24.10,45.00 24.40,42.50 33.30,40.00 42.20,42.50 42.50,45.00 42.80,42.50 51.70,40.00 60.60,42.50 60.90,45.00 75.00,50.00 75.00,130.00"/>
  <polyline class="ref" points="33.30,130.00 33.30,40.00"/>
  <polyline class="fold" points="42.50,130.00 42.50,45.00"/>
  <polyline class="ref" points="51.70,130.00 51.70,40.00"/>
</g>
</svg>"""
    p = tmp_path / 'bad_ctrl.svg'
    p.write_text(bad_svg)
    res = audit.parse_svg_pattern(p)
    assert res['clocking_by_station']['root']['max_clocking_angle_deg'] > 35.0
    assert res['header_ease_claimed']['circ_pct'] == -6.0
    w_cap = audit._horiz_width_at_y(res['_stitch_pts'], res['_root_y'] - 87.5)
    assert (w_cap / 26.0 - 1.0) > 0.30


def test_asymmetric_palmar_tuck_and_grain_alignment(tmp_path: Path):
    audit = _load_mod('audit_knit_fit')
    good_svg = """<svg xmlns="http://www.w3.org/2000/svg" width="120.00mm" height="140.00mm" viewBox="0 0 120.00 140.00">
<text x="10" y="10">Ease: -5.5% circ / -3.0% axial</text>
<rect x="10" y="10" width="100.00" height="15.00"/>
<g id="PASSIVE_MIDDLE_TRIAL">
  <polygon class="cut" points="10.00,133.00 10.00,130.00 10.00,50.00 24.10,45.00 33.30,38.00 42.50,45.00 51.70,37.00 60.90,45.00 75.00,50.00 78.00,50.00 78.00,130.00 78.00,133.00"/>
  <polygon class="stitch" points="10.00,130.00 10.00,50.00 24.10,45.00 33.30,40.00 42.50,45.00 51.70,39.00 60.90,45.00 75.00,50.00 75.00,130.00"/>
  <polyline class="ref" points="26.25,130.00 26.25,50.00 33.30,45.00 33.30,40.00"/>
  <polyline class="fold" points="42.50,130.00 42.50,45.00"/>
  <polyline class="ref" points="58.75,130.00 58.75,50.00 51.70,45.00 51.70,39.00"/>
  <line class="grain" x1="42.50" y1="80.00" x2="42.50" y2="100.00"/>
  <line class="grain" x1="32.50" y1="90.00" x2="52.50" y2="90.00"/>
</g>
</svg>"""
    p = tmp_path / 'asymm_good.svg'
    p.write_text(good_svg)
    res = audit.parse_svg_pattern(p)
    assert res['piece_id'] == 'PASSIVE_MIDDLE_TRIAL'
    assert res['clocking_by_station']['root']['max_clocking_angle_deg'] < 0.2
    assert res['apex_seam_balance']['palmar_eased_tuck_pct'] > 0.0  # palmar lobe legitimately longer
    assert res['grain_alignment']['warp_axis_err_deg'] == 0.0
    assert res['grain_alignment']['course_axis_err_deg'] == 0.0
    assert res['grain_alignment']['centered_on_fold_err_mm'] == 0.0


def test_drape_taut_vs_slack_negative_control():
    drape = _load_mod('drape_sim')
    s = np.linspace(0.0, 60.0, 10)
    r_f = np.full_like(s, 11.0)
    g = 2.0 * math.pi * 11.0
    assert drape.simulate_sleeve_drape(s, r_f, np.full_like(s, g * 0.945), axial_scale=1.0)['max_radial_lift_mm'] < 0.02
    assert drape.simulate_sleeve_drape(s, r_f, np.full_like(s, g * 1.15), axial_scale=1.0)['max_radial_lift_mm'] > 1.2


def test_live_knit_fit92_report_if_provided():
    rp = os.environ.get('KNIT_FIT92_REPORT')
    if not rp:
        return
    rep = json.loads(Path(rp).read_text())
    mf, mp = rep['matched_knit90_form74'], rep['matched_knit90_passive']
    swf, swp = rep['swapped_form74_on_passive'], rep['swapped_passive_on_form74']
    n81, n76 = rep['negctrl_knit81'], rep['negctrl_knit76']

    # 1. Both matched knit90 adaptations pass shaft, tip, clocking, G1 smoothness (<15 deg kink), and 1:1 PDF fidelity
    for m in (mf, mp):
        assert m['header_label_audit']['consistent'] is True
        assert m['shaft_summary']['positive_slack_rings'] == []
        assert m['tip_summary_y89p6_to_102p6']['positive_slack_tip_rings'] == []
        assert m['svg_audit']['clocking_by_station']['root']['max_clocking_angle_deg'] < 0.2
        assert m['svg_audit']['apex_seam_balance']['max_cap_kink_deg'] < 15.0
        assert m['svg_audit']['apex_seam_balance']['palmar_eased_tuck_pct'] > 0.0
        assert m['drape_neutral']['root_max_lift_mm'] < 0.05
        for paper in ('A4', 'LETTER'):
            assert m['pdf_vs_svg_1to1'][paper]['max_stitch_bbox_err_vs_svg_mm'] < 0.15
            assert m['pdf_vs_svg_1to1'][paper]['max_cut_bbox_err_vs_svg_mm'] < 0.15

    # 2. Swapped forms MUST BE REJECTED!
    assert len(swf['tip_summary_y89p6_to_102p6']['positive_slack_tip_rings']) >= 5  # form74 sleeve bags on passive tip!
    assert swp['tip_summary_y89p6_to_102p6']['weft_strain_min_max_pct'][1] > 35.0  # passive sleeve over-strains on form74 tip!

    # 3. Legacy negative controls MUST STILL FAIL!
    assert n81['header_label_audit']['consistent'] is False
    assert n81['svg_audit']['clocking_by_station']['root']['max_clocking_angle_deg'] > 35.0
    assert 16 in n81['tip_summary_y89p6_to_102p6']['positive_slack_tip_rings']
    assert 0 in n76['shaft_summary']['positive_slack_rings']
    assert n76['drape_neutral']['root_max_lift_mm'] > 1.5

    # 4. Zero host/snapshot paths in exported JSON
    txt = Path(rp).read_text()
    assert '/Users/' not in txt and '/home/' not in txt and '/mnt/rw/' not in txt
