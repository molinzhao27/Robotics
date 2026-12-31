"""Unit tests and hand-calculation checks for slim.loads.variants. No CAD needed."""
from __future__ import annotations

import copy
from pathlib import Path

import numpy as np
import pytest

from slim import profile as P
from slim.loads import variants as V


def _base_manifest():
    F = P.frames()
    return dict(
        schema='hand20.export.v1',
        profile='slim',
        skeleton_sha256='abc123',
        variant='mechanism',
        pose='neutral',
        world_from_body={k: t.tolist() for k, t in F.items()},
        parts=[
            dict(name='palm_frame', link='palm', group='palm', process='print',
                 material='PETG', volume_mm3=50000.0, center_mm=[0.0, 40.0, 0.0], meta={}),
            dict(name='middle_mcp_link', link='middle_mcp', group='finger', process='machine',
                 material='17-4PH H900 stainless steel', volume_mm3=4112.8, center_mm=[0.0, 90.0, 0.0], meta={}),
        ],
    )


def test_prove_base_identity_detects_exact_match_and_drift():
    base = _base_manifest()
    with_skin = copy.deepcopy(base)
    with_skin['variant'] = 'balanced'
    with_skin['parts'].append(dict(
        name='balanced_cuff', link='palm', group='balanced', process='print',
        material='White PETG', volume_mm3=1524.87, center_mm=[0.0, 0.0, 0.0], meta={'deformable': False},
    ))
    proof = V.prove_base_identity(base, with_skin)
    assert proof['identical'] is True
    assert proof['base_mechanism_parts'] == 2
    assert proof['extra_variant_parts'] == 1
    assert proof['changed'] == []

    drifted = copy.deepcopy(with_skin)
    drifted['parts'][0]['volume_mm3'] += 12.5
    bad = V.prove_base_identity(base, drifted)
    assert bad['identical'] is False
    assert len(bad['changed']) == 1 and bad['changed'][0]['name'] == 'palm_frame'


def test_knit_uses_areal_density_never_solid_volume_hand_calc():
    # Two-sided closed shell STL area = 111,275 mm2 -> single-sided outer area = 0.0556375 m2.
    two_sided_mm2 = 111275.0
    area_m2 = two_sided_mm2 * 1e-6 / 2.0
    row_a = dict(
        name='balanced_glove', link='palm', group='balanced', process='textile',
        material='White nylon/elastane engineered knit', volume_mm3=30963.27,
        meta={'deformable': True},
    )
    row_b = {**row_a, 'volume_mm3': 99999.0}  # changing apparent CAD volume must not affect knit mass
    a = V._skin_part_interval(Path('.'), row_a, {'balanced_glove': two_sided_mm2})
    b = V._skin_part_interval(Path('.'), row_b, {'balanced_glove': two_sided_mm2})

    want_lo = round(area_m2 * V.KNIT_GSM[0] + V.KNIT_SKIRT_CORD_G[0], 2)
    want_hi = round(area_m2 * V.KNIT_GSM[1] + V.KNIT_SKIRT_CORD_G[1], 2)
    assert a['method'] == 'knit_areal_density'
    assert a['com_justified'] is False
    assert a['mass_g'] == [want_lo, want_hi]
    assert b['mass_g'] == a['mass_g']
    # Confirm knit mass is well below naive solid nylon (30.96 cm3 * 1.14 = 35.3 g)
    assert a['mass_g'][1] < 25.0


def test_organic_silicone_dip_on_knit_hand_calc_and_solid_cap():
    two_sided_mm2 = 107581.32
    area_m2 = two_sided_mm2 * 1e-6 / 2.0
    vol = 33435.65
    row = dict(
        name='organic_skin', link='palm', group='organic', process='cast',
        material='White silicone dip on seamless knit liner, Shore 10A target',
        volume_mm3=vol, meta={'deformable': True},
    )
    res = V._skin_part_interval(Path('.'), row, {'organic_skin': two_sided_mm2})
    want_lo = area_m2 * (V.ORGANIC_LINER_GSM[0] + V.ORGANIC_DIP_MM[0] * 1000.0 * V.ORGANIC_SILICONE_RHO) + V.ORGANIC_TRIM_G[0]
    raw_hi = area_m2 * (V.ORGANIC_LINER_GSM[1] + V.ORGANIC_DIP_MM[1] * 1000.0 * V.ORGANIC_SILICONE_RHO) + V.ORGANIC_TRIM_G[1]
    solid_hi = vol * V.ORGANIC_SILICONE_RHO / 1000.0 + V.ORGANIC_TRIM_G[1]
    assert res['method'] == 'silicone_dip_on_knit_area'
    assert res['com_justified'] is False
    assert res['mass_g'] == [round(want_lo, 2), round(min(raw_hi, solid_hi), 2)]


def test_rigid_skin_parts_counted_once_and_hand_calc():
    cuff = dict(name='balanced_cuff', link='palm', process='print', material='White PETG',
                volume_mm3=1524.87, meta={'deformable': False})
    nail = dict(name='balanced_index_nail', link='index_dip', process='print', material='White satin PETG',
                volume_mm3=27.15, meta={'deformable': False})
    pad = dict(name='balanced_index_pad', link='index_dip', process='print', material='White TPU 95A',
               volume_mm3=80.39, meta={'deformable': True})

    r_cuff = V._skin_part_interval(Path('.'), cuff)
    r_nail = V._skin_part_interval(Path('.'), nail)
    r_pad = V._skin_part_interval(Path('.'), pad)

    cuff_solid = 1524.87 * 1.23 / 1000.0
    assert r_cuff['mass_g'] == [round(cuff_solid * 0.78, 3), round(cuff_solid * 1.00, 3)]
    assert r_cuff['com_justified'] is True
    assert r_nail['com_justified'] is True
    assert r_pad['com_justified'] is False
    assert r_pad['mass_g'][0] == pytest.approx(80.39 * 1.20 / 1000.0 * 0.90, abs=1e-3)


def test_cast_elastomer_dip_cup_supported_for_working_and_plate():
    cup = dict(name='plate_index_dip_cup', link='index_dip', group='mechanical', process='cast',
               material='Cast elastomer, nominal Shore A 40, soft warm white',
               volume_mm3=1285.7, meta={'deformable': False})
    res = V._skin_part_interval(Path('.'), cup)
    assert res['method'] == 'cast_solid_volume'
    assert res['density_g_cm3'] == 1.15
    assert res['com_justified'] is True
    solid_g = 1285.7 * 1.15 / 1000.0
    assert res['mass_g'] == [round(solid_g * 0.95, 3), round(solid_g * 1.05, 3)]


def test_report_has_no_personal_paths_and_marks_provisional():
    mech = dict(
        manifest_sha256='1' * 64, skeleton_sha256='2' * 64,
        massed_parts=357, omitted_reference_parts=55, drawn_wire_length_m=4.196,
        dense_assumed_g=844.5035,
        components_dense_g=dict(drives_published=520.0, machined_metal=206.22,
                                printed_petg_100pct=84.92, modelled_fasteners_inserts=21.11,
                                pcb_elastomer_pet=12.25),
        intervals_g=dict(drives_published=[520.0, 520.0], machined_metal=[202.1, 210.3],
                         printed_petg_4wall_40pct=[63.7, 76.4], modelled_fasteners_inserts=[19.0, 23.2],
                         pcb_elastomer_pet=[11.6, 12.9], bare_manufacturable=[816.4, 842.8],
                         omitted_harness_connectors_taps=[9.0, 16.0],
                         wired_mechanism_manufacturable=[825.4, 858.8]),
        wrist_dense_assumed=dict(personal=dict(arm_face_moment_Nm=0.9737)),
        wrist_wired_personal_arm_face_bound_Nm=[0.950, 0.995],
    )
    txt = V.format_report('core93/mechanism', mech, {}, {})
    assert 'Provisional' in txt and 'not' in txt.lower()
    assert '/Users/' not in txt and '/home/' not in txt
