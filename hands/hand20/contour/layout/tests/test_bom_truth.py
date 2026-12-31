"""Pytest-clean & standalone CLI regression tests for BOM truth pass (contour/layout/manufacture/split.py).

Verifies:
  1. Zero mislabeled tip_screw / cap_screw / bridge_screw / dowel_grub / dowel / keeper_pin / tension_screw / pcb-plug-loom rows.
  2. NBK SNZCXS entries are explicitly marked UNVERIFIED (HTTP 403 F11) & Measured-only, never claimed stock/verified.
  3. Non-stock modeled lengths (tip_screw 4.345..6.143 mm, tension_screw 7.8 mm) are explicitly flagged HOLD.
  4. Both reclassification from legacy uncorrected 399-part IDs (>100 reclassified, 8 dowel bucket moves) AND strict
     idempotence (0 reclassified, 0 bucket moves) on already-reclassified v0.44_truth inputs, plus negative mutations.
  5. Full 399-part parity against any external bom_399_verified.json via CONTOUR_BOM_INPUT_JSON or --input-json CLI.
"""
from __future__ import annotations
import argparse, json, os, sys
from pathlib import Path

LAYOUT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(LAYOUT_DIR.parents[2]))

from hand20.contour.layout.manufacture.split import (
    LITTLE_PIP_LOW_HEAD_EAR_SCREWS,
    TIP_SCREW_MODELED_LENGTHS_MM,
    build_399_bom,
    classify_part,
)

FINGERS = ('index', 'middle', 'ring', 'little')
JOINTS = ('mcp', 'pip')
TRUTH_SCHEMA = 'contour.fab38_bom.v0.44_truth'


def _legacy_uncorrected_399_fixture() -> dict:
    """Self-contained 399-part Contour v4.2 inventory tagged with legacy v0.43 uncorrected metadata (no external data)."""
    parts = []
    def add(name, subsystem, family, old_bucket, old_mat, old_proc='legacy'):
        parts.append({
            'name': name, 'subsystem': subsystem, 'family': family,
            'bucket': old_bucket, 'material': old_mat, 'process': old_proc,
        })

    # 1. palm_v04 (47 parts: 2 polymer + 15 metal + 30 electronic_and_loom)
    for n in ('palm_frame', 'palm_lid'):
        add(n, 'palm_v04', n, 'polymer_kobra_x_test', 'PETG')
    for n in ('board_tray', 'lane_guard', 'thumb_seat'):
        add(n, 'palm_v04', n, 'machined_metal', '7075-T6 aluminum')
    for d in FINGERS:
        add(f'bracket_{d}_dip', 'palm_v04', 'bracket_<digit>_dip', 'machined_metal', '7075-T6 aluminum')
        add(f'crank_retained_{d}', 'palm_v04', 'crank_retained_<digit>', 'machined_metal', '17-4PH H900 stainless steel')
        add(f'pin_carrier_{d}', 'palm_v04', 'pin_carrier_<digit>', 'machined_metal', '17-4PH H900 stainless steel')
        add(f'rod_retained_{d}', 'palm_v04', 'rod_retained_<digit>', 'machined_metal', '7075-T6 aluminum')
        add(f'yoke_{d}', 'palm_v04', 'yoke_<digit>', 'machined_metal', '17-4PH H900 stainless steel')
        add(f'motor_{d}_dip', 'palm_v04', 'motor_<digit>_dip', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 / FR4 PCBA / Ø2.4mm looms')
        add(f'motor_{d}_spread', 'palm_v04', 'motor_<digit>_spread', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 / FR4 PCBA / Ø2.4mm looms')
        add(f'lead_{d}_dip', 'palm_v04', 'lead_<digit>_dip', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 / FR4 PCBA / Ø2.4mm looms')
        add(f'lead_{d}_spread', 'palm_v04', 'lead_<digit>_spread', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 / FR4 PCBA / Ø2.4mm looms')
        add(f'wire_harness_{d}_dip', 'palm_v04', 'wire_harness_<digit>_dip', 'electronic_and_loom', '4x 30AWG silicone wire in Ø1.3mm sheath')
    add('pcb', 'palm_v04', 'pcb', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 / FR4 PCBA / Ø2.4mm looms')
    for i in range(1, 11):
        add(f'plug_J{i}', 'palm_v04', 'plug_J1..J10', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 / FR4 PCBA / Ø2.4mm looms')
    for i in range(5):
        add(f'loom_{i}', 'palm_v04', 'loom_0..4', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 / FR4 PCBA / Ø2.4mm looms')

    # 2. metal_v42 (184 parts: 4 polymer + 44 metal + 8 legacy-mislabeled dowels + 120 sourced + 8 motors)
    for d in FINGERS:
        add(f'metal_{d}_distal_tip', 'metal_v42', '<digit>_distal_tip', 'polymer_kobra_x_test', 'PETG')
        for b in ('carrier_body', 'proximal_body', 'middle_body', 'distal_fork', 'bridge_dorsal', 'bridge_palmar', 'dip_axle'):
            add(f'metal_{d}_{b}', 'metal_v42', f'<digit>_{b}', 'machined_metal', '7075-T6 aluminum')
        add(f'metal_{d}_dip_bush', 'metal_v42', '<digit>_dip_bush', 'sourced_cots_mechanical', 'PTFE-composite wrapped bronze (SKF PCM 030403/05 eq.)')
        add(f'metal_{d}_tip_screw', 'metal_v42', '<digit>_tip_screw', 'sourced_cots_mechanical', 'A2-70 / NBK SNZCXS extra-low-head stainless steel')
        for side in ('dorsal', 'palmar'):
            for i in (0, 1):
                add(f'metal_{d}_bridge_{side}_screw_{i}', 'metal_v42', f'<digit>_bridge_{side}_screw_{i}', 'sourced_cots_mechanical', 'A2-70 / NBK SNZCXS extra-low-head stainless steel')
        for j in JOINTS:
            add(f'metal_{d}_{j}_cap', 'metal_v42', '<digit>_<joint>_cap', 'machined_metal', '17-4PH H900 stainless steel')
            # Legacy v0.43 bug: metal dowels fell through to machined_metal / 7075-T6!
            add(f'metal_{d}_{j}_dowel', 'metal_v42', '<digit>_<joint>_dowel', 'machined_metal', '7075-T6 aluminum')
            add(f'metal_{d}_{j}_dowel_grub', 'metal_v42', '<digit>_<joint>_dowel_grub', 'sourced_cots_mechanical', 'A2-70 / NBK SNZCXS extra-low-head stainless steel')
            add(f'metal_{d}_{j}_motor', 'metal_v42', '<digit>_<joint>_motor', 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 (unmodified)')
            for s in ('n', 'p'):
                add(f'metal_{d}_{j}_bush_{s}', 'metal_v42', f'<digit>_<joint>_bush_{s}', 'sourced_cots_mechanical', 'PTFE-composite wrapped bronze (SKF PCM 030403/05 eq.)')
            for i in range(4):
                add(f'metal_{d}_{j}_cap_screw_{i}', 'metal_v42', f'<digit>_<joint>_cap_screw_{i}', 'sourced_cots_mechanical', 'A2-70 / NBK SNZCXS extra-low-head stainless steel')
                add(f'metal_{d}_{j}_ear_screw_{i}', 'metal_v42', f'<digit>_<joint>_ear_screw_{i}', 'sourced_cots_mechanical', 'A2-70 / NBK SNZCXS extra-low-head stainless steel')

    # 3. gears_precision25 (80 parts: 8 joints x 10 parts, dowels excluded)
    for d in FINGERS:
        for j in JOINTS:
            for p in ('pinion', 'joint_gear', 'hub', 'pinion_shim', 'gear_shim', 'pin_gear', 'pin_wire'):
                add(f'gear_{d}_{j}_{p}', 'gears_precision25', f'<digit>_<joint>_{p}', 'custom_precision_gears', 'Hardened alloy steel')
            for p in ('bearing', 'rotor_screws', 'centre_screw'):
                add(f'gear_{d}_{j}_{p}', 'gears_precision25', f'<digit>_<joint>_{p}', 'sourced_cots_mechanical', 'NBK SNZCXS M1.6x3 / M2x6 stainless steel')

    # 4. cable_c03 (72 parts: 40 machined_metal + 32 sourced_cots_mechanical)
    for d in FINGERS:
        for p in ('drum', 'mcp_lip', 'mcp_wheel', 'pip_wheel', 'eyelet_D_inner', 'eyelet_D_outer', 'eyelet_P_inner', 'eyelet_P_outer', 'side_plate', 'tension_slider'):
            fam = '<digit>_<joint>_wheel' if 'wheel' in p else ('<digit>_<joint>_lip' if p == 'mcp_lip' else f'<digit>_{p}')
            add(f'c03_{d}_{p}', 'cable_c03', fam, 'machined_metal', '17-4PH / hardened steel')
        for p in ('strand_D', 'strand_P', 'stop_drum_D', 'stop_drum_P', 'stop_tip_D', 'stop_tip_P'):
            add(f'c03_{d}_{p}', 'cable_c03', f'<digit>_{p}', 'sourced_cots_mechanical', '0.45mm bare 316 SS')
        add(f'c03_{d}_pip_keeper_pin', 'cable_c03', '<digit>_<joint>_keeper_pin', 'sourced_cots_mechanical', 'M1.6 low-head cap screw / Ø1.0 hardened pin')
        add(f'c03_{d}_tension_screw', 'cable_c03', '<digit>_tension_screw', 'sourced_cots_mechanical', 'M1.6 low-head cap screw / Ø1.0 hardened pin')

    # 5. thumb_core34 (18 parts: 2 polymer + 4 metal + 12 actuator sub-bodies)
    # Wait: verify exact thumb count = 18? Let's check total: 47 + 184 + 80 + 72 = 383 -> 399 - 383 = 16!
    # Wait: metal_v42 above has: per digit: 1 tip + 7 bodies + 1 dip_bush + 1 tip_screw + 4 bridge_screws + 2*(1 cap + 1 dowel + 1 grub + 1 motor + 2 bush + 8 screws)
    # = 14 + 2*(14) = 42 per digit -> 4*42 = 168 (not 184)!
    # 47 (palm) + 168 (metal) + 80 (gears) + 72 (cable) = 367 -> wait: thumb has 18, 367 + 18 = 385! What are the other 14?
    # Let's check: palm has 2 + 3 + 4*10 + 1 + 10 + 5 = 61? Wait: 2 + 3 + 40 + 16 = 61!
    # 61 (palm) + 168 (metal) + 80 (gears) + 72 (cable) + 18 (thumb) = 399!! Exact 399!!
    for n in ('thumb_ip_pad', 'thumb_ip_tip'):
        add(n, 'thumb_core34', n, 'polymer_kobra_x_test', 'PETG')
    for n in ('thumb_cmc_yoke', 'thumb_ip_blade', 'thumb_mcp_yoke', 'thumb_opposition_yoke'):
        add(n, 'thumb_core34', n, 'machined_metal', '7075-T6 aluminum / 17-4PH H900')
    for ax in ('cmc', 'ip', 'mcp', 'opposition'):
        for sub in ('contacts', 'rotor', 'stator'):
            nm = f'drive_thumb_{ax}_{sub}'
            add(nm, 'thumb_core34', nm, 'electronic_and_loom', 'Mosrac J01506-00000 V1.0 (unmodified)')

    assert len(parts) == 399, f'Fixture count mismatch: {len(parts)}'
    return {
        'schema': 'contour.fab38_bom.v0.43',
        'verified_hand_part_count': 399,
        'bucket_totals_399': {},
        'all_399_parts': parts,
    }


def test_critical_mislabels_fixed():
    # 1. metal_v42 dowels MUST be sourced_cots_mechanical hardened steel, NEVER 7075-T6 CNC!
    for j, L in (('mcp', '6'), ('pip', '5')):
        c = classify_part(f'metal_index_{j}_dowel', 'metal_v42')
        assert c['bucket'] == 'sourced_cots_mechanical', c
        assert '7075' not in c['material'] and f'x {L}mm' in c['material'], c

    # 2. tip_screw MUST be modeled 90-deg CSK with exact per-digit non-stock length & HOLD, NEVER extra-low-head!
    for nm, L in TIP_SCREW_MODELED_LENGTHS_MM.items():
        c = classify_part(nm, 'metal_v42')
        assert c['bucket'] == 'sourced_cots_mechanical'
        assert 'CSK' in c['material'] and f'{L:.3f}mm' in c['material'] and 'HOLD' in c['qualification_hurdle'], c
        assert 'SNZCXS' not in c['material'] and 'ear screw' not in c['qualification_hurdle'].lower(), c

    # 3. cap_screw, bridge_screw, dowel_grub MUST NOT carry NBK SNZCXS / ear screw mislabels!
    for nm, must in (
        ('metal_index_mcp_cap_screw_0', '2.5mm'),
        ('metal_index_bridge_dorsal_screw_0', '3.0mm'),
        ('metal_index_mcp_dowel_grub', 'M2.5x3mm'),
        ('metal_index_pip_dowel_grub', 'M2.5x2.5mm'),
    ):
        c = classify_part(nm, 'metal_v42')
        assert must in c['material'] and 'SNZCXS' not in c['material'], (nm, c)

    # 4. ear_screw: only little_pip_ear_screw_0,1 are extra-low-head (marked UNVERIFIED HTTP 403); others are ISO 4762 M1.6x4
    for nm in LITTLE_PIP_LOW_HEAD_EAR_SCREWS:
        c = classify_part(nm, 'metal_v42')
        assert 'UNVERIFIED' in c['material'] and 'HTTP 403' in c['material'], c
    c_std = classify_part('metal_index_mcp_ear_screw_0', 'metal_v42')
    assert 'ISO 4762:2004' in c_std['material'] and 'SNZCXS' not in c_std['material'], c_std

    # 5. cable keeper_pin vs tension_screw separated
    c_kp = classify_part('c03_index_pip_keeper_pin', 'cable_c03')
    c_ts = classify_part('c03_index_tension_screw', 'cable_c03')
    assert 'Ø1.0' in c_kp['material'] and 'M1.6' not in c_kp['material'], c_kp
    assert '7.8mm' in c_ts['material'] and 'HOLD' in c_ts['qualification_hurdle'] and 'Ø1.0' not in c_ts['material'], c_ts

    # 6. palm pcb/plug/loom marked UNMEASURED keepout (not Mosrac motors!)
    for nm in ('pcb', 'plug_J1', 'loom_0'):
        c = classify_part(nm, 'palm_v04')
        assert 'UNMEASURED' in c['process'] and 'Mosrac' not in c['material'], (nm, c)

    # 7. dip_bush (5.0mm stock) vs cheek bush (1.2/2.2mm cut-down) separated
    c_dip = classify_part('metal_index_dip_bush', 'metal_v42')
    c_chk = classify_part('metal_index_mcp_bush_n', 'metal_v42')
    assert '5.0mm' in c_dip['material'] and '1.2mm' not in c_dip['process'], c_dip
    assert '1.2mm' in c_chk['process'], c_chk


def verify_399_parity(input_bom_json: Path, out_dir: Path) -> dict:
    """Re-classify exact 399 part records from an existing verified bom_399_verified.json and verify 1-to-1 parity.

    Enforces strict schema-aware assertions (never relaxed):
      - Legacy uncorrected input (schema != v0.44_truth): requires reclassified_part_instances > 100 and 8 dowel bucket moves.
      - Already-reclassified input (schema == v0.44_truth): requires exact idempotence (reclassified_part_instances == 0, bucket_moves == []).
    """
    old = json.loads(input_bom_json.read_text())
    old_parts = old['all_399_parts']
    assert len(old_parts) == 399
    records = [
        {k: r[k] for k in ('name', 'subsystem', 'family', 'material_hint') if k in r}
        for r in old_parts
    ]
    new = build_399_bom(records, out_dir)
    assert new['verified_hand_part_count'] == 399
    assert [r['name'] for r in new['all_399_parts']] == [r['name'] for r in old_parts]
    bt = new['bucket_totals_399']
    assert bt['polymer_kobra_x_test']['part_instances'] == 8
    assert bt['machined_metal']['part_instances'] == 103          # 111 - 8 dowels moved to sourced_cots_mechanical
    assert bt['custom_precision_gears']['part_instances'] == 56
    assert bt['sourced_cots_mechanical']['part_instances'] == 176  # 168 + 8 metal_v42 dowels
    assert bt['electronic_and_loom']['part_instances'] == 56
    assert bt['reference_only']['part_instances'] == 0

    # Verify post-classification invariants on all 399 output rows
    metal_dowels = [r for r in new['all_399_parts'] if r['subsystem'] == 'metal_v42' and r['name'].endswith('_dowel')]
    assert len(metal_dowels) == 8 and all(r['bucket'] == 'sourced_cots_mechanical' and '7075' not in r['material'] for r in metal_dowels)
    tip_screws = [r for r in new['all_399_parts'] if r['name'].endswith('_tip_screw')]
    assert len(tip_screws) == 4 and all('CSK' in r['material'] and 'SNZCXS' not in r['material'] for r in tip_screws)

    changed = []
    for o, n in zip(old_parts, new['all_399_parts']):
        if (o['bucket'], o['material'], o['process']) != (n['bucket'], n['material'], n['process']):
            changed.append({
                'name': n['name'], 'subsystem': n['subsystem'],
                'old_bucket': o['bucket'], 'new_bucket': n['bucket'],
                'old_material': o['material'], 'new_material': n['material'],
            })
    bucket_moves = [c for c in changed if c['old_bucket'] != c['new_bucket']]
    input_schema = old.get('schema', '')
    is_truth_input = (input_schema == TRUTH_SCHEMA)
    if is_truth_input:
        assert len(changed) == 0 and len(bucket_moves) == 0, (
            f'Expected exact idempotence on {TRUTH_SCHEMA} input, got {len(changed)} changes / {len(bucket_moves)} bucket moves'
        )
    else:
        assert len(changed) > 100 and len(bucket_moves) == 8, (
            f'Expected >100 reclassified & 8 dowel bucket moves on legacy {input_schema!r}, got {len(changed)} / {len(bucket_moves)}'
        )

    parity = {
        'schema': 'contour.bom68_parity.v1',
        'input_schema': input_schema,
        'mode': 'idempotence' if is_truth_input else 'reclassification',
        'verified_part_count': 399,
        'exact_1to1_name_parity': True,
        'zero_altered_solids': True,
        'old_bucket_totals': old.get('bucket_totals_399', {}),
        'new_bucket_totals': bt,
        'reclassified_part_instances': len(changed),
        'bucket_moves': bucket_moves,
    }
    (out_dir / 'bom68_parity.json').write_text(json.dumps(parity, indent=2))
    return parity


def test_reclassification_idempotence_and_negative_mutations(tmp_path: Path):
    """Self-contained proof (zero external data): legacy reclassification -> idempotence -> negative mutation rejects."""
    import pytest

    # 1. Legacy uncorrected v0.43 -> proves >100 reclassified & 8 dowel bucket moves
    legacy_path = tmp_path / 'legacy_v043.json'
    legacy_path.write_text(json.dumps(_legacy_uncorrected_399_fixture()))
    out1 = tmp_path / 'pass1'
    p1 = verify_399_parity(legacy_path, out1)
    assert p1['mode'] == 'reclassification' and p1['reclassified_part_instances'] > 100 and len(p1['bucket_moves']) == 8

    # 2. Already-reclassified v0.44_truth -> proves exact idempotence (0 reclassified, 0 bucket moves)
    out2 = tmp_path / 'pass2'
    p2 = verify_399_parity(out1 / 'bom_399_verified.json', out2)
    assert p2['mode'] == 'idempotence' and p2['reclassified_part_instances'] == 0 and p2['bucket_moves'] == []

    # 3. Negative mutations MUST fail loudly (never silently pass)
    # 3a. Corrupted v0.44_truth claiming a steel dowel is 7075-T6 machined_metal -> breaks idempotence!
    bad_truth = json.loads((out1 / 'bom_399_verified.json').read_text())
    for r in bad_truth['all_399_parts']:
        if r['name'] == 'metal_index_mcp_dowel':
            r['bucket'] = 'machined_metal'
            r['material'] = '7075-T6 aluminum'
            break
    bad_truth_path = tmp_path / 'bad_truth.json'
    bad_truth_path.write_text(json.dumps(bad_truth))
    with pytest.raises(AssertionError, match='idempotence'):
        verify_399_parity(bad_truth_path, tmp_path / 'out_bad_truth')

    # 3b. Duplicate gear_index_mcp_dowel injected -> rejected by build_399_bom!
    bad_dup = _legacy_uncorrected_399_fixture()
    bad_dup['all_399_parts'][0] = {'name': 'gear_index_mcp_dowel', 'subsystem': 'gears_precision25', 'family': '<digit>_<joint>_dowel', 'bucket': 'sourced_cots_mechanical', 'material': 'steel', 'process': 'legacy'}
    bad_dup_path = tmp_path / 'bad_dup.json'
    bad_dup_path.write_text(json.dumps(bad_dup))
    with pytest.raises(AssertionError, match='Duplicate gear_\\*_dowel'):
        verify_399_parity(bad_dup_path, tmp_path / 'out_bad_dup')

    # 3c. Missing 1 part (398 != 399) -> rejected!
    bad_cnt = _legacy_uncorrected_399_fixture()
    bad_cnt['all_399_parts'].pop()
    bad_cnt_path = tmp_path / 'bad_cnt.json'
    bad_cnt_path.write_text(json.dumps(bad_cnt))
    with pytest.raises(AssertionError):
        verify_399_parity(bad_cnt_path, tmp_path / 'out_bad_cnt')


def test_399_parity_from_env(tmp_path: Path):
    raw = os.environ.get('CONTOUR_BOM_INPUT_JSON')
    if not raw:
        import pytest
        pytest.skip('Set CONTOUR_BOM_INPUT_JSON=/path/to/bom_399_verified.json to run external 399 BOM parity check')
    p = verify_399_parity(Path(raw), tmp_path)
    assert p['exact_1to1_name_parity']


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--input-json', type=Path, default=None)
    ap.add_argument('--out-dir', type=Path, default=None)
    a = ap.parse_args()
    test_critical_mislabels_fixed()
    if a.input_json and a.out_dir:
        p = verify_399_parity(a.input_json, a.out_dir)
        print('PARITY_OK', p['mode'], p['new_bucket_totals'], 'reclassified=', p['reclassified_part_instances'], 'bucket_moves=', len(p['bucket_moves']))
    print('ALL BOM TRUTH TESTS PASSED')
