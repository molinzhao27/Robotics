"""Programmatic 399-part hierarchy verification & truthful manufacturing split for Contour v4.2.

Every single part in the actual 399-part deduplicated Contour v4.2 assembly is mapped to one of:
  - polymer_kobra_x_test     : Kobra X FDM geometric/fit prototype shells ONLY (NOT load-qualified)
  - machined_metal           : 5-axis CNC / wire-EDM / turned 7075-T6, 17-4PH H900, 301 spring steel, steel wheels/drums
  - custom_precision_gears   : 100% custom hardened alloy steel m0.5 z20 miter pairs, hubs, selective shims, M2-tail pins (NEVER printed)
  - sourced_cots_mechanical  : MR106 bearings, ISO 3547 bushes, hardened dowels, 0.45mm SS 7x19 tendons, miniature fasteners (NEVER printed)
  - electronic_and_loom      : 20x unmodified Mosrac J1506 actuators + lead shoes, 4 internal DIP harnesses, + 16 unmeasured PCB/plug/loom keepout envelopes
  - reference_only           : non-manufactured reference geometry (0 in v4.2 real-CAD build)

Separate test hardware (outside the 399 hand parts):
  - fit_coupon_kobra_x       : 1x Kobra X geometric tolerance & insert fit coupon printed before palm_frame/palm_lid

Truth & anti-claim policy:
  - No unverified ISO, SKU stock availability, or fastener strength claims.
  - NBK SNZCXS-M1.6 / SNZCXS-M2 entries are explicitly marked UNVERIFIED (HTTP 403 search-extract-only per
    docs/evidence/research/sources/fasteners.csv F11; Measured-only lot screening required).
  - Non-stock modeled screw lengths (tip_screw 4.345-6.143 mm, tension_screw 7.8 mm) and unmeasured palm
    electronics keepout envelopes (pcb, plug_J1..J10, loom_0..4) are flagged explicitly.
"""
from __future__ import annotations
import csv, json
from pathlib import Path

BUCKETS = (
    'polymer_kobra_x_test',
    'machined_metal',
    'custom_precision_gears',
    'sourced_cots_mechanical',
    'electronic_and_loom',
    'reference_only',
)

# Measured CAD lengths of baseline metal.py:669 tip_screws (DIP-local X_range = [0.1, x_surf], 90-deg CSK Ø3.0x0.8 head)
TIP_SCREW_MODELED_LENGTHS_MM = {
    'metal_index_tip_screw': 5.785,
    'metal_middle_tip_screw': 6.143,
    'metal_ring_tip_screw': 5.790,
    'metal_little_tip_screw': 4.345,
}
# Only little PIP -X ear screws use extra-low-head in metal.py:630 (_ear_low_head)
LITTLE_PIP_LOW_HEAD_EAR_SCREWS = {
    'metal_little_pip_ear_screw_0',
    'metal_little_pip_ear_screw_1',
}


def classify_part(name: str, subsystem: str, material_hint: str = '') -> dict:
    """Classify one actual part from the 399-part Contour v4.2 hierarchy with CAD-grounded labels."""
    # 1. Palm v0.4 & palm electronics
    if subsystem == 'palm_v04':
        if name in ('palm_frame', 'palm_lid'):
            return dict(bucket='polymer_kobra_x_test', process='FDM Kobra X (0.4 nozzle, 0.16mm PETG) [GEOMETRIC/FIT TEST ONLY]',
                        material='PETG (prototype; PA12-MJF/PETG-CF target)',
                        qualification_hurdle='NOT load-qualified; 1.12% palm_frame / 0.27% palm_lid local <0.8mm corner feathers; verify M3/M2 inserts on fit coupon first.')
        if name.startswith('wire_harness_'):
            return dict(bucket='electronic_and_loom', process='Custom 4-wire silicone harness assembly',
                        material='4x 30AWG silicone wire in Ø1.3mm sheath (assumed)',
                        qualification_hurdle='Verify flex strain relief at J6..J9 plugs; D1 fixed (2.0mm clear of c03_middle_strand_D).')
        if name == 'lane_guard':
            return dict(bucket='machined_metal', process='Laser/wire-EDM + deburr',
                        material='301 spring steel (0.4 mm, assumed)',
                        qualification_hurdle='Tightest palm-thumb gap (0.59mm in pinch_little); edge deburr mandatory.')
        if name.startswith(('yoke_', 'crank_retained_', 'pin_carrier_')):
            return dict(bucket='machined_metal', process='5-axis CNC / Swiss turn',
                        material='17-4PH H900 stainless steel (assumed)',
                        qualification_hurdle='Verify Ø6 spread journal & Ø2.0 crank-pin running fits + E-clip retention.')
        if name.startswith(('bracket_', 'rod_retained_')) or name in ('board_tray', 'thumb_seat'):
            return dict(bucket='machined_metal', process='3/5-axis CNC',
                        material='7075-T6 aluminum (assumed)',
                        qualification_hurdle='Verify M2 thread engagement in DIP brackets & thumb_seat; board_tray needs 0.3mm insulating washers.')
        if name == 'pcb':
            return dict(bucket='electronic_and_loom', process='Custom PCBA (UNMEASURED 46.0x30.0x1.2mm keepout envelope)',
                        material='FR4 PCBA (reference keepout only; no component/pinout geometry)',
                        qualification_hurdle='HOLD: Unmeasured reference envelope (omitted from mech383 STEP, ref_env_pcb in complete399); actual PCBA layout & standoffs TBD.')
        if name.startswith('plug_'):
            return dict(bucket='electronic_and_loom', process='Connector keepout (UNMEASURED 7.4x6.0x3.0mm box envelope)',
                        material='Assumed board-to-wire header/plug envelope (vendor SKU TBD)',
                        qualification_hurdle='HOLD: Unmeasured reference envelope (omitted from mech383 STEP, ref_env_plug_* in complete399); actual connector height & mating latch TBD.')
        if name.startswith('loom_'):
            return dict(bucket='electronic_and_loom', process='Wrist loom keepout (UNMEASURED Ø2.4x11.99mm cylinder envelope)',
                        material='Assumed Ø2.4mm multi-wire loom bundle (5x at 3.1mm pitch)',
                        qualification_hurdle='HOLD: Unmeasured reference envelope (omitted from mech383 STEP, ref_env_loom_* in complete399); 0.7mm inter-loom gap, bend radius unverified.')
        if name.startswith(('motor_', 'lead_')):
            return dict(bucket='electronic_and_loom', process='Sourced actuator / rear lead shoe envelope',
                        material='Mosrac J01506-00000 V1.0 (unmodified; transcribed drawing)',
                        qualification_hurdle='Mosrac publishes no axial/radial bearing load limit; physical actuator sample unmeasured.')

    # 2. Metal delivery_v42 (4 fingers)
    if subsystem == 'metal_v42':
        if 'distal_tip' in name:
            return dict(bucket='polymer_kobra_x_test', process='FDM Kobra X (0.4 nozzle, 0.16mm PETG) [GEOMETRIC/FIT TEST ONLY]',
                        material='PETG (prototype; PA12-MJF / PETG-CF target)',
                        qualification_hurdle='NOT load-qualified; cosmetic/tactile cap only (bending/shear carried by 7075-T6 distal_fork tenon); bare v4.2 little tenon corner wall 0.21mm (superseded by 0.889mm in contour.tip tip70).')
        if any(k in name for k in ('_motor', '_lead')):
            return dict(bucket='electronic_and_loom', process='Sourced actuator',
                        material='Mosrac J01506-00000 V1.0 (unmodified; transcribed drawing)',
                        qualification_hurdle='Unmodified J1506; Mosrac axial/radial bearing ratings unpublished.')
        if name.endswith('_dip_bush'):
            return dict(bucket='sourced_cots_mechanical', process='Sourced ISO 3547 PTFE-bronze bush (2x 5.0mm nominal width)',
                        material='PTFE-composite wrapped bronze Ø3xØ4.5x5.0mm (SKF PCM 030405 eq., assumed)',
                        qualification_hurdle='Verify housing H7 / dip_axle Ø3 g6 running fit; 5.0mm is standard catalog width (unlike 1.2/2.2mm cheek bushes).')
        if '_bush_' in name:
            return dict(bucket='sourced_cots_mechanical', process='Custom cut-down ISO 3547 PTFE-bronze bush (1.2mm wire / 2.2mm gear cheek)',
                        material='PTFE-composite wrapped bronze Ø3xØ4.5 (cut from 3.0mm stock, e.g. SKF PCM 030403 eq.)',
                        qualification_hurdle='HOLD: Stocked ISO 3547 Ø3xØ4.5 bushes start at 3.0mm width; 1.2mm & 2.2mm cheek bushes require precision parting/custom quote.')
        if name.endswith('_dowel'):
            is_mcp = '_mcp_' in name
            L_mm = 6.0 if is_mcp else 5.0
            return dict(bucket='sourced_cots_mechanical', process='Sourced dowel pin (nominal Ø2x%gmm; modeled Ø1.990mm for Ø2 H7 fit)' % L_mm,
                        material='Hardened steel dowel pin Ø2 m6 x %gmm (sole owner: metal_v42; gears duplicate excluded)' % L_mm,
                        qualification_hurdle='Dorsal-only Ø2 dowel; verify bearing stress in 7075-T6 child hub & press/slip retention under M2.5 grub. No strength claim.')
        if name.endswith('_dowel_grub'):
            L_mm = 3.0 if '_mcp_' in name else 2.5
            return dict(bucket='sourced_cots_mechanical', process='Sourced miniature set/grub screw (modeled M2.5x%gmm, Ø2.48 OD, 1.3 hex)' % L_mm,
                        material='Stainless steel set/grub screw M2.5x%gmm (assumed A2-70; stock availability of L=2.5mm unverified)' % L_mm,
                        qualification_hurdle='HOLD: Verify stock availability of M2.5x2.5mm PIP grub & threadlocker retention in 7075-T6 child hub. No strength claim.')
        if name.endswith('_tip_screw'):
            L_mod = TIP_SCREW_MODELED_LENGTHS_MM.get(name)
            L_str = f'{L_mod:.3f}mm' if L_mod is not None else 'per-digit custom'
            return dict(bucket='sourced_cots_mechanical', process=f'HOLD NON-STOCK modeled 90-deg CSK M1.6x{L_str} (Ø3.0x0.8 head; 1.70mm tenon engagement)',
                        material=f'Assumed stainless 90-deg CSK M1.6 (modeled L={L_str}; NOT extra-low-head, NOT stock ISO 10642 integer length)',
                        qualification_hurdle='HOLD: Non-stock modeled lengths (4.345/5.785/5.790/6.143mm) & CSK head breaches Y=16.20 split face; standardize to verified stock SKU in next metal rev.')
        if '_cap_screw_' in name:
            return dict(bucket='sourced_cots_mechanical', process='Sourced miniature 90-deg CSK screw (modeled M1.6x2.5mm, Ø3.0x0.8 head)',
                        material='Assumed stainless 90-deg CSK M1.6x2.5mm (ISO 10642 / DIN 7991 nominal class; L=2.5mm stock unverified)',
                        qualification_hurdle='HOLD: Verify stock availability & actual head diameter/height of M1.6x2.5mm CSK; threadlocker in 7075-T6 legs. No strength claim.')
        if '_bridge_dorsal_screw_' in name or '_bridge_palmar_screw_' in name:
            return dict(bucket='sourced_cots_mechanical', process='Sourced miniature 90-deg CSK screw (modeled M1.6x3.0mm, Ø3.0x0.8 head)',
                        material='Assumed stainless 90-deg CSK M1.6x3.0mm (ISO 10642 / DIN 7991 nominal class)',
                        qualification_hurdle='Verify actual head dk/k vs 17-4PH bridge countersink & M1.6 thread engagement in 7075-T6 carrier. No strength claim.')
        if '_ear_screw_' in name:
            if name in LITTLE_PIP_LOW_HEAD_EAR_SCREWS:
                return dict(bucket='sourced_cots_mechanical', process='Assumed extra-low-head screw (modeled M1.6x2.95mm, Ø2.4x0.5 head; T4)',
                            material='Assumed NBK SNZCXS-M1.6-3 SUSXM7 (UNVERIFIED HTTP 403 search-extract-only F11; Measured-only)',
                            qualification_hurdle='HOLD: Little PIP -X ear requires 0.5mm head; NBK F11 is HTTP 403 unverified (no published tolerances) -> vendor datasheet + 100% lot screen required. 0.10 N·m is tighten limit, not strength.')
            return dict(bucket='sourced_cots_mechanical', process='Sourced socket head cap screw (modeled M1.6x3.95mm, Ø3.0x1.6 head)',
                        material='Stainless socket cap M1.6x4mm (ISO 4762:2004 verified-pdf F10: dk=2.86-3.00mm, k=1.46-1.60mm; 1.5 hex)',
                        qualification_hurdle='Verify unknurled head OD <=3.00mm (knurled reaches 3.14mm per F10) & ear-front protrusion <=0.05mm.')
        if any(k in name for k in ('_cap', 'bridge_', 'dip_axle')):
            return dict(bucket='machined_metal', process='5-axis CNC / wire-EDM / precision ground',
                        material='17-4PH H900 stainless steel (assumed)',
                        qualification_hurdle='Uncut Ø10 H6 MR106 seat needs Loctite 609/680 bonding or rear lip for 34-56N bevel thrust; D2 fan relief verified in v4.2.')
        return dict(bucket='machined_metal', process='5-axis CNC',
                    material='7075-T6 aluminum (assumed)',
                    qualification_hurdle='Verify Ø2 torque-dowel bearing stress in 7075-T6 child hub; D2 spread-fan relief & R5.275 little shoe verified in v4.2.')

    # 3. Precision25 Miter Gears (8 final sets; 80 parts after excluding duplicate dowels)
    if subsystem == 'gears_precision25':
        if 'bearing' in name:
            return dict(bucket='sourced_cots_mechanical', process='Sourced COTS miniature ball bearing',
                        material='NSK MR106ZZ1 (7x shielded 3.0mm) / MR106 (1x open 2.5mm little PIP) [C_r=495N, C_0r=218N NSK E126h]',
                        qualification_hurdle='HURDLE: C0r=218N gives fs<1.5 at 0.55Nm & <1.0 at 0.90Nm peak (brinelling risk); MC3 axial play (0.05-0.10mm) can consume backlash; little PIP open bearing contamination risk.')
        if 'rotor_screws' in name:
            return dict(bucket='sourced_cots_mechanical', process='Assumed extra-low-head screw set (5x M1.6x3 per joint = 40 physical screws; modeled Ø2.4x0.5 head)',
                        material='Assumed NBK SNZCXS-M1.6-3 SUSXM7 (UNVERIFIED HTTP 403 F11; Measured-only, no published tolerances)',
                        qualification_hurdle='HOLD: NBK F11 unverified HTTP 403; 100% lot length sort mandatory (hard reject protrusion >2.20mm into J1506 rotor). 0.10 N·m tighten limit is NOT joint slip strength.')
        if 'centre_screw' in name:
            return dict(bucket='sourced_cots_mechanical', process='Assumed extra-low-head screw (modeled M2x6, Ø3.0x0.6 head)',
                        material='Assumed NBK SNZCXS-M2-6 SUSXM7 (UNVERIFIED HTTP 403; Measured-only, no published tolerances)',
                        qualification_hurdle='HOLD: NBK PDF blocked HTTP 403; vendor 0.22 N·m is tightening limit (550-688N preload est vs 617N needed at 0.55Nm -> 0.35Nm bench cap suggested).')
        if 'dowel' in name:
            return dict(bucket='sourced_cots_mechanical', process='Sourced dowel pin (duplicate — excluded in 399-part build)',
                        material='Hardened alloy steel Ø2x6 (MCP) / Ø2x5 (PIP)',
                        qualification_hurdle='Excluded in 399-part assembly (metal_v42 owns dowels).')
        if 'shim' in name:
            return dict(bucket='custom_precision_gears', process='Precision-ground selective shim kit (±0.005mm)',
                        material='Hardened spring/stainless steel (0.05..0.35mm selective steps; NOT standard DIN 988)',
                        qualification_hurdle='HURDLE: Standard DIN 988 (-0.04/0) shifts backlash ~0.019mm on 1 shim; MUST use micrometer-sorted ±0.005mm precision shims & verify thrust wear under 34-56N.')
        if 'pin_' in name:
            return dict(bucket='custom_precision_gears', process='Custom Swiss-turned & ground + M2 thread',
                        material='Hardened steel Ø3 body w/ M2 tail (custom)',
                        qualification_hurdle='Custom turned pin; tight Ø3 H7 shaft register mandatory so radial load does not bend M2 minor diameter (1.567mm).')
        if name.endswith('_hub'):
            return dict(bucket='custom_precision_gears', process='Custom CNC turned/5-axis milled 12-tooth 60-deg face-coupling rotor hub',
                        material='Hardened alloy steel (assumed; Ø12.8 flange, Ø7.0 stem, M2 centre tap)',
                        qualification_hurdle='Custom coupling hub (no bevel teeth); finish 12-tooth face coupling & M2 tap after heat treat; vendor quote required.')
        return dict(bucket='custom_precision_gears', process='100% custom precision bevel-cut / 5-axis / wire-EDM + heat treat >=58 HRC',
                    material='Hardened alloy steel (assumed SCM415 / 20MnCr5 / 4340 >=58 HRC; stock KG M50S20 0.14-0.15Nm NOT substitutable)',
                    qualification_hurdle='HURDLE: 100% custom (no stocked hardened m0.5 z20 exists); 0.55Nm cap unqualified (bench cap 0.35Nm suggested); no ISO 10300/AGMA 2003 fatigue proof; vendor quote required.')

    # 4. Cable26 c0.3 (ss045 default)
    if subsystem == 'cable_c03':
        if 'strand_' in name:
            return dict(bucket='sourced_cots_mechanical', process='Sourced bare 6x19-WSC (7x19) rope (factory swaged)',
                        material='0.45mm bare 316 SS 7x19 (Carl Stahl SE000022 145N / Strand CB-0018-719-CS) [w035 0.35mm stranded W custom OEM test only]',
                        qualification_hurdle='HURDLE: No firmware cap assumed -> 0.90Nm uncapped stall = 119.7N (82.6% MBL, unsafe); D_root/d=23.0 (<24 pref); bench T1 static pull & T2 reversing-bend CBOS + R5.275 shoe fatigue required.')
        if 'stop_' in name:
            return dict(bucket='sourced_cots_mechanical', process='Factory-swaged micro stop (Carl Stahl KU000016 / custom)',
                        material='Stainless steel Ø1.3-1.5mm swaged ball/barrel stop',
                        qualification_hurdle='Factory-swaged only (loose stops not sold by Carl Stahl); verify pull-out >=75% MBL in T1.')
        if 'pip_keeper_pin' in name:
            return dict(bucket='sourced_cots_mechanical', process='Sourced/cut miniature dowel pin (modeled Ø1.0x3.75mm)',
                        material='Hardened steel Ø1.0x3.75mm pin (non-standard cut length from Ø1x4 stock, assumed)',
                        qualification_hurdle='Verify Ø1.02 cheek hole retention & non-standard 3.75mm length cut-down.')
        if 'tension_screw' in name:
            return dict(bucket='sourced_cots_mechanical', process='HOLD NON-STOCK modeled low-head cap screw M1.6x7.8mm (Ø2.90x1.25 head, 1.3 hex)',
                        material='Assumed stainless low-head M1.6x7.8mm (NON-STOCK length & assumed Ø2.90x1.25 head; NOT ISO 4762)',
                        qualification_hurdle='HOLD: Non-stock 7.8mm length & non-ISO low-head envelope; standardize to stock M1.6x8 + verify +X hex driver access & 7075-T6 thread retention.')
        return dict(bucket='machined_metal', process='5-axis CNC / Swiss turn / wire-EDM',
                    material='17-4PH / hardened steel (assumed: drums, crossover wheels, lips, eyelets, slider, side_plate)',
                    qualification_hurdle='0.12mm groove-to-groove rib on 0.60mm pitch for ss045 GROOVE_R=0.24mm; polish R5.3 lips/eyelets to Ra<=0.2um.')

    # 5. Live reshaped core34 s0.2 thumb
    if subsystem == 'thumb_core34':
        if 'drive_thumb_' in name:
            return dict(bucket='electronic_and_loom', process='Sourced actuator sub-body (direct-drive thumb)',
                        material='Mosrac J01506-00000 V1.0 (unmodified; transcribed drawing)',
                        qualification_hurdle='4x direct-drive thumb actuators (3 modeled bodies each: stator/rotor/contacts); Mosrac bearing limits unpublished.')
        if any(k in name for k in ('pad', 'tip', 'core', 'cap')):
            return dict(bucket='polymer_kobra_x_test', process='FDM Kobra X (0.4 nozzle, 0.16mm PETG) [GEOMETRIC/FIT TEST ONLY]',
                        material='PETG (prototype; PA12-MJF / silicone pad target)',
                        qualification_hurdle='NOT load-qualified; Contour thumb rule CMC>=-5 deg when opp>=40 deg, opp<=83.5 deg (distinct from Slim).')
        return dict(bucket='machined_metal', process='5-axis CNC',
                    material='7075-T6 aluminum / 17-4PH H900 (assumed; core34 reshaped s0.2 thumb links)',
                    qualification_hurdle='Exact s0.2 registration (0.0mm error); Contour-distinct thumb rule validated across all 5 poses & 12 path samples.')

    return dict(bucket='reference_only', process='Unclassified reference', material=material_hint or 'TBD', qualification_hurdle='Review classification.')


def build_399_bom(part_records: list[dict], out_dir: Path) -> dict:
    """Verify exact 399-part deduplicated hierarchy (407 minus 8 duplicate gear_*_dowel; metal v4.2 owns dowels),
    group into BOM.csv + bom_399_verified.json, and append Kobra X fit coupon."""
    dup_dowels = [r['name'] for r in part_records if r['subsystem'] == 'gears_precision25' and 'dowel' in r['name']]
    assert not dup_dowels, f'Duplicate gear_*_dowel found (metal v4.2 owns dowels): {dup_dowels}'
    assert len(part_records) == 399, f'Expected exact 399 deduplicated parts from Contour v4.2, got {len(part_records)}'

    bucket_summary = {b: {'part_instances': 0, 'unique_groups': 0} for b in BUCKETS}
    grouped = {}
    detailed = []
    for rec in part_records:
        cls = classify_part(rec['name'], rec['subsystem'], rec.get('material_hint', ''))
        row = {**rec, **cls}
        detailed.append(row)
        b = cls['bucket']
        bucket_summary[b]['part_instances'] += 1
        # Group identical/symmetric families (keeping distinct fastener lengths/types separate!)
        gkey = (rec['subsystem'], cls['bucket'], rec['family'], cls['material'], cls['process'])
        if gkey not in grouped:
            grouped[gkey] = dict(
                subsystem=rec['subsystem'],
                bucket=cls['bucket'],
                family=rec['family'],
                qty=0,
                material=cls['material'],
                process=cls['process'],
                qualification_hurdle=cls['qualification_hurdle'],
                sample_part_names=[],
            )
        grouped[gkey]['qty'] += 1
        if len(grouped[gkey]['sample_part_names']) < 4:
            grouped[gkey]['sample_part_names'].append(rec['name'])

    for g in grouped.values():
        bucket_summary[g['bucket']]['unique_groups'] += 1

    # Add separate Kobra X fit coupon (clearly tagged qty=1 outside the 399 hand assembly count)
    fit_coupon_row = dict(
        subsystem='kobra_x_preflight',
        bucket='fit_coupon_kobra_x',
        family='contour_kobra_fit_coupon',
        qty=1,
        material='PETG (Anycubic Kobra X 0.4mm nozzle, 0.16mm Standard)',
        process='FDM Kobra X pre-print tolerance coupon',
        qualification_hurdle='Print & measure M3 insert Ø4.2, M2 post Ø1.7, M1.6 clear Ø1.9, Ø2.4 loom pitch 3.1mm, 0.30/0.50mm gaps BEFORE printing palm_frame/palm_lid.',
        sample_part_names=['contour_kobra_fit_coupon'],
    )

    bom_rows = sorted(grouped.values(), key=lambda r: (BUCKETS.index(r['bucket']), r['subsystem'], r['family'], r['process']))
    assert sum(r['qty'] for r in bom_rows) == 399

    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / 'BOM.csv'
    fields = ['bucket', 'subsystem', 'family', 'qty', 'material', 'process', 'qualification_hurdle', 'sample_part_names']
    with csv_path.open('w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        for r in [*bom_rows, fit_coupon_row]:
            w.writerow({**r, 'sample_part_names': '; '.join(r['sample_part_names'])})

    summary = {
        'schema': 'contour.fab38_bom.v0.44_truth',
        'verified_hand_part_count': 399,
        'deduplicated_gear_dowels': 8,
        'dowel_owner': 'metal_v42 (modeled Ø1.990mm clearance fit + M2.5 grub; sourced_cots_mechanical)',
        'unmeasured_reference_envelopes_in_399': 16,
        'bucket_totals_399': bucket_summary,
        'separate_fit_coupons': 1,
        'grouped_bom': bom_rows,
        'fit_coupon': fit_coupon_row,
        'all_399_parts': detailed,
    }
    (out_dir / 'bom_399_verified.json').write_text(json.dumps(summary, indent=2))
    return summary


# Backward-compatible alias for untouched manufacture/__init__.py
build_407_bom = build_399_bom
