"""Source-linked J1506 intake facts, model dimensions, and provenance.

Reads directly from canonical repo files (no duplicated magic numbers) and
explicitly separates published drawing facts, CAD/STEP model assumptions,
unpowered visual/dimensional observations, written supplier questions (Q1-Q9),
and hold gates before ordering 20 motors.
"""
from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]


def _ensure_hand20_path() -> None:
    s = str(HAND20)
    if s not in sys.path:
        sys.path.insert(0, s)


def load_intake_data() -> dict:
    """Load and cross-check live J1506 facts and CAD datums from the repo."""
    _ensure_hand20_path()
    from handcad import drives as hc_drives
    from slim import drives as slim_drives
    from slim import profile as slim_profile

    oem_path = HAND20 / 'qualification' / 'oem.json'
    ev_path = HAND20 / 'config' / 'actuator-evidence.json'
    prof_path = HAND20 / 'slim' / 'architecture' / 'profile.json'

    oem = json.loads(oem_path.read_text())
    ev = json.loads(ev_path.read_text())
    prof_sha = hashlib.sha256(prof_path.read_bytes()).hexdigest()
    skel_sha = hashlib.sha256(
        json.dumps(slim_profile.CONFIG, sort_keys=True).encode()
    ).hexdigest()

    # Cross-check CAD datums against oem.json and actuator-evidence.json
    if abs(hc_drives._RADIUS * 2.0 - oem['features']['barrel_diameter']['nominal']) > 1e-9:
        raise ValueError('Barrel diameter mismatch between handcad/drives.py and oem.json')
    if abs((hc_drives._FRONT - hc_drives._REAR) - oem['features']['length']['nominal']) > 1e-9:
        raise ValueError('Motor length mismatch between handcad/drives.py and oem.json')
    if abs(slim_drives.THREAD_MAX - oem['features']['output_thread_depth']['nominal']) > 1e-9:
        raise ValueError('Thread max depth mismatch between slim/drives.py and oem.json')
    if tuple(slim_drives.PAD_CENTRES) != tuple(hc_drives.PAD_CENTRES):
        raise ValueError('PAD_CENTRES mismatch between slim/drives.py and handcad/drives.py')

    # Rear face view: looking from -X toward +X with +Z UP => +Y is LEFT, -Y is RIGHT.
    # handcad/drives.py orders PAD_CENTRES with z in (+5.3, -5.3) and y in (+3, +1, -1, -3),
    # matching left-to-right order in rear view (+Y -> -Y).
    upper_pads = [(y, z) for (y, z) in hc_drives.PAD_CENTRES if z > 0]
    lower_pads = [(y, z) for (y, z) in hc_drives.PAD_CENTRES if z < 0]
    upper_labels = ev['contacts_rear_view_left_to_right']['upper']
    lower_labels = ev['contacts_rear_view_left_to_right']['lower']
    if len(upper_pads) != 4 or len(lower_pads) != 4:
        raise ValueError('Expected 4 upper and 4 lower rear pads in handcad/drives.py')
    if [y for y, _ in upper_pads] != [3.0, 1.0, -1.0, -3.0]:
        raise ValueError(f'Unexpected upper pad Y order: {upper_pads}')
    if [y for y, _ in lower_pads] != [3.0, 1.0, -1.0, -3.0]:
        raise ValueError(f'Unexpected lower pad Y order: {lower_pads}')

    dmm = ev['drawing_mm']
    return {
        'sku': slim_drives.SKU,
        'outline_doc': oem['part'],
        'drawing_sha256': oem['drawing_sha256'],
        'step_sha256': oem['step_sha256'],
        'profile_sha256': prof_sha,
        'skeleton_sha256': skel_sha,
        'step_conflict': ev['step_conflict'],
        'frame_note': oem['frame'],
        'clocking_verified_on_hardware': bool(ev['step_check']['clocking_verified_on_hardware']),
        'cad': {
            'diameter_mm': hc_drives._RADIUS * 2.0,
            'length_mm': hc_drives._FRONT - hc_drives._REAR,
            'front_x_mm': hc_drives._FRONT,
            'rear_x_mm': hc_drives._REAR,
            'shoulder_x_mm': hc_drives._SHOULDER,
            'front_section_range_mm': dmm['front_section_range'],
            'shoulder_to_rear_seam_mm': dmm['front_shoulder_to_rear_seam'],
            'shoulder_to_near_ear_mm': dmm['front_shoulder_to_near_ear'],
            'ear_x_mm': [hc_drives._EAR_BACK, hc_drives._EAR_FRONT],
            'ear_near_from_output_mm': oem['features']['ear_near']['nominal'],
            'ear_far_from_output_mm': oem['features']['ear_far']['nominal'],
            'ear_thickness_mm': dmm['ear_thickness'],
            'ear_pcd_mm': oem['features']['ear_pcd']['nominal'],
            'ear_angles_deg': oem['geometry']['ear_angles_deg'],
            'ear_holes_yz_mm': list(hc_drives.EAR_HOLES),
            'ear_sweep_diam_mm': ev['ear_sweep_diameter_mm'],
            'output_diam_mm': oem['features']['output_diameter']['nominal'],
            'output_proj_mm': oem['features']['projection']['nominal'],
            'output_pcd_mm': oem['features']['output_pcd']['nominal'],
            'output_angles_deg': oem['geometry']['output_angles_deg'],
            'blank_angle_deg': oem['geometry']['blank_angle_deg'],
            'output_holes_yz_mm': list(hc_drives.OUTPUT_HOLES),
            'flange_thickness_step_mm': oem['geometry']['flange_thickness_step'],
            'thread_max_mm': slim_drives.THREAD_MAX,
            'thread_limit_x_mm': slim_drives.THREAD_LIMIT_X,
            'pad_diameter_model_mm': float(slim_drives.PAD_DIAMETER),
            'pad_thickness_model_mm': float(hc_drives._PAD_THICKNESS),
            'upper_pads_yz_mm': upper_pads,
            'lower_pads_yz_mm': lower_pads,
            'upper_labels_lr': upper_labels,
            'lower_labels_lr': lower_labels,
            'bare_rear_from_ear_mm': hc_drives._EAR_BACK - hc_drives._REAR,  # 10.30 mm
            'slim_rear_reserve_mm': 1.70,
            'slim_ear_to_rail_max_mm': 11.60,
            'slim_rear_gap_min_mm': 0.40,
            'mass_pub_g': ev['mass_g'],
            'ratio_pub': ev['ratio'],
        },
        'published_bands': {
            'barrel_od_mm': oem['features']['barrel_diameter']['band'],
            'front_section_mm': dmm['front_section_range'],
            'shoulder_to_rear_seam_mm': dmm['front_shoulder_to_rear_seam'],
            'ear_pcd_mm': oem['features']['ear_pcd']['band'],
            'output_pcd_mm': oem['features']['output_pcd']['band'],
            'output_od_mm': oem['features']['output_diameter']['band'],
            'projection_mm': oem['features']['projection']['band'],
            'thread_depth_max_mm': oem['features']['output_thread_depth']['band'],
        },
        'unverified': ev['unverified'],
    }


def csv_rows(data: dict) -> list[dict]:
    """Canonical blank-template rows mapped 1-to-1 (ID for ID) with the printed PDF form."""
    c = data['cad']
    b = data['published_bands']
    return [
        # 1. Identity & Mass
        dict(category='identity', item_id='ID-01',
             feature='Label part number, ratio (100:1) & rev vs DQ1508 STEP',
             basis='physical_observation', nominal='J1506 / 100:1 / V1.0', unit='text',
             limit='Must match written supplier Q1 (STEP = DQ1508)',
             notes='Photograph label before handling; title block lists SUS304'),
        dict(category='identity', item_id='ID-02',
             feature='Unit mass (bare, disconnected)',
             basis='published_fact', nominal=str(c['mass_pub_g']), unit='g',
             limit='Record only (no published tolerance)',
             notes='Drawing lists 26 g; note if flying leads or plug are attached'),

        # 2. Published Outline & Axial Datum Dimensions (Non-Contact / External Only)
        dict(category='geometry', item_id='DIM-01',
             feature='Barrel OD (3 axial stations, 2 orthogonal axes)',
             basis='published_fact', nominal=f"{c['diameter_mm']:.2f}", unit='mm',
             limit=f"Published: {b['barrel_od_mm'][0]:.2f}..{b['barrel_od_mm'][1]:.2f} (0.001 mm mic)",
             notes='0.010 mm band is tighter than digital calipers; verify via oem.py'),
        dict(category='geometry', item_id='DIM-02',
             feature='Front section length from fixed housing shoulder',
             basis='published_fact', nominal='5.00', unit='mm',
             limit=f"Published: {b['front_section_mm'][0]:.2f}..{b['front_section_mm'][1]:.2f} (5 +0/-0.07)",
             notes='Published toleranced axial dimension on J01506-00000 V1.0'),
        dict(category='geometry', item_id='DIM-03',
             feature='Fixed housing shoulder to rear seam',
             basis='published_fact', nominal='14.80', unit='mm',
             limit=f"Published: {b['shoulder_to_rear_seam_mm'][0]:.2f}..{b['shoulder_to_rear_seam_mm'][1]:.2f} (14.8 ±0.1)",
             notes='Published toleranced axial dimension on J01506-00000 V1.0'),
        dict(category='geometry', item_id='DIM-04',
             feature='Overall length incl. output projection',
             basis='cad_model_dim', nominal=f"{c['length_mm']:.2f}", unit='mm',
             limit='Reference (19.10), no pub tol; oem.py screen ±0.10',
             notes='Parenthesized reference on drawing; excludes rear leads/plug'),
        dict(category='geometry', item_id='DIM-05',
             feature='Near ear face from fixed shoulder (7.20) & ear thickness (1.50)',
             basis='cad_model_dim', nominal=f"{c['shoulder_to_near_ear_mm']:.2f} / {c['ear_thickness_mm']:.2f}", unit='mm',
             limit='Untoleranced on drawing (7.30/8.80 derived from output)',
             notes='Measure from fixed shoulder to avoid loading rotating flange'),
        dict(category='geometry', item_id='DIM-06',
             feature='Ear spans across flats (Y and Z)',
             basis='cad_model_dim', nominal='16.00', unit='mm',
             limit='Reference (16), no pub tol; STEP ear sweep Ø21.49',
             notes='Check corner-arc clearance in seat / G1'),
        dict(category='geometry', item_id='DIM-07',
             feature='Output flange OD (turning face only)',
             basis='published_fact', nominal=f"{c['output_diam_mm']:.2f}", unit='mm',
             limit=f"Published: {b['output_od_mm'][0]:.3f}..{b['output_od_mm'][1]:.3f} (0.001 mm mic)",
             notes='0.005 mm band requires 0.001 mm mic; do NOT clamp or twist output'),
        dict(category='geometry', item_id='DIM-08',
             feature='Output flange projection over fixed shoulder (4 places)',
             basis='published_fact', nominal=f"{c['output_proj_mm']:.2f}", unit='mm',
             limit=f"Published: {b['projection_mm'][0]:.3f}..{b['projection_mm'][1]:.3f}",
             notes='Visual check blank +Z station for any proud insert'),
        dict(category='geometry', item_id='DIM-09',
             feature='Output holes: 5x M1.6x0.35, drawing label "2.2 MAX"',
             basis='hold_gate', nominal='DO NOT PROBE', unit='text',
             limit='HOLD: design limit <=2.20 engagement; NO pins or screws yet',
             notes='Min usable full thread & whether holes are blind or through are UNKNOWN (STEP shows 2.40 through-flange, no floor); wait for written Q9'),
        dict(category='geometry', item_id='DIM-10',
             feature='Ear PCD (Ø19.20±0.01) & Output PCD (Ø10.20±0.01, +Z blank)',
             basis='published_fact', nominal=f"{c['ear_pcd_mm']:.2f} / {c['output_pcd_mm']:.2f}", unit='mm',
             limit='Published: ±0.01 each (optical or G1/root_trial visual only)',
             notes='Calipers cannot settle ±0.01; do NOT insert pins/screws into motor holes'),

        # 3. Slim Rear Space & Root Clearance (Unpowered, External)
        dict(category='slim_fit', item_id='SLIM-01',
             feature='Rear bare body & highest lead/joint above rear ear face',
             basis='design_screen', nominal='10.30 bare / <=11.60 max', unit='mm',
             limit='Slim screen: <=11.60 incl. bound (0.40 gap in 1.70 reserve)',
             notes='Use qualification/slim/tail_gauge + lead_budget.py; bare motor cannot prove joint'),
        dict(category='slim_fit', item_id='SLIM-02',
             feature='Rear termination visual inspection & exit envelope (NO probing)',
             basis='physical_observation', nominal='CAD model: 2x4 @ Z=±5.3', unit='text/mm',
             limit='Record pads/pins/plug/leads; inside Ø16 & 12 mm gate',
             notes='Visual & caliper envelope only; clocking vs +Z blank is unverified'),
        dict(category='slim_fit', item_id='SLIM-03',
             feature='root_trial visual clocking (+Z blank) & axial gap under R7.3 collar',
             basis='design_screen', nominal='0.50 axial nom', unit='mm',
             limit='Slim screen: 0.35 axial feeler on metal root (0.409 radial)',
             notes='No screws or pins in motor holes; see qualification/slim/measurements.csv'),
        dict(category='slim_fit', item_id='SLIM-04',
             feature='Factory pigtail/plug, rear exit & clocking vs ear (trial screen)',
             basis='physical_observation', nominal='Prelim trial (not OEM)', unit='mm/text',
             limit='Fixed exit <=1.30 proj & R<=7.60 (incl. uncert.; 1.70/R7.95 gross only); plug diag <=14.80 ctr / <=13.94 inline',
             notes='Pass plug through detached yoke BEFORE motor (long axis // X); larger sample needs CAD check; see electronics/factory-leads.md'),

        # 4. Electrical Contacts & Closed-Loop Sensing — VISUAL ONLY / HOLD ON ALL PROBING
        dict(category='unpowered_elec', item_id='ELEC-01',
             feature='Rear contact markings/colors & physical form (VISUAL ONLY)',
             basis='physical_observation', nominal='Upper G/Y/Blk/Red', unit='text',
             limit='Record observed markings/order; DO NOT probe with DMM',
             notes='Drawing upper L->R: Green 485-, Yellow 485+, Black P-, Red P+; lower reversed'),
        dict(category='unpowered_elec', item_id='ELEC-02',
             feature='Electrical continuity / isolation probing (HOLD)',
             basis='hold_gate', nominal='STOP / HOLD', unit='text',
             limit='NO DMM, continuity, diode, or insulation test until written Q6',
             notes='No arbitrary safe voltage; wait for supplier pinout, ESD & test procedure'),
        dict(category='unpowered_elec', item_id='CTRL-01',
             feature='Closed-loop RS485 position readback, feedback side & power-off homing (HOLD)',
             basis='hold_gate', nominal='HOLD until Q4', unit='text',
             limit='Go: closed-loop angle cmd + readback w/o ext encoder; confirm motor vs output side & homing',
             notes='No power until Stage 2 bench; confirm Q4 & electronics/factory-leads.md before buying encoders'),

        # 5. Mandatory Written Supplier Questions (Q1-Q9, mapped 1-to-1)
        dict(category='supplier_question', item_id='SUP-01',
             feature='Q1: Exact shipping P/N & HW/FW rev vs DQ1508 / CD-1606-100-2 STEP',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing before buying 20',
             notes='motor-supplier-questions.md Q1'),
        dict(category='supplier_question', item_id='SUP-02',
             feature='Q2: Official RS485 protocol manual & confirm integrated FOC driver',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing before buying 20',
             notes='motor-supplier-questions.md Q2'),
        dict(category='supplier_question', item_id='SUP-03',
             feature='Q3: Control modes, telemetry, max rate (4/bus), fault & watchdog',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing before buying 20',
             notes='motor-supplier-questions.md Q3'),
        dict(category='supplier_question', item_id='SUP-04',
             feature='Q4: Encoder type, resolution, motor vs output side, power-off homing',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing before buying 20',
             notes='motor-supplier-questions.md Q4'),
        dict(category='supplier_question', item_id='SUP-05',
             feature='Q5: Supply range, regen clamp, 1.5A DC vs phase, enclosed thermal',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing before buying 20',
             notes='motor-supplier-questions.md Q5'),
        dict(category='supplier_question', item_id='SUP-06',
             feature='Q6: Rear pads/pins/plug, pass-through, ESD & safe test procedure',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing BEFORE any DMM or bench probing',
             notes='motor-supplier-questions.md Q6'),
        dict(category='supplier_question', item_id='SUP-07',
             feature='Q7: Allowable radial, axial & overturning bearing loads (0.32-0.54 N·m)',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing before buying 20',
             notes='motor-supplier-questions.md Q7'),
        dict(category='supplier_question', item_id='SUP-08',
             feature='Q8: Rated 0.35 N·m @ 150 rpm simultaneous? Peak dur? Manual backdrive?',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing before buying 20',
             notes='motor-supplier-questions.md Q8'),
        dict(category='supplier_question', item_id='SUP-09',
             feature='Q9: Min usable M1.6 thread depth (2.2 MAX), floor, max torque, tolerances',
             basis='supplier_question', nominal='Written reply', unit='pass/hold',
             limit='Required in writing BEFORE inserting pins or screws in output holes',
             notes='motor-supplier-questions.md Q9 (Q10 commercial/MOQ tracked separately)'),

        # 6. Hold Gates Before Ordering 20 Motors (mapped 1-to-1)
        dict(category='hold_gate', item_id='GATE-01',
             feature='Identity & lineage: label P/N, 100:1 ratio & rev match written Q1',
             basis='hold_gate', nominal='Cleared', unit='pass/hold',
             limit='HOLD buying 20 until DQ1508 STEP conflict resolved in writing',
             notes='Links to ID-01, SUP-01'),
        dict(category='hold_gate', item_id='GATE-02',
             feature='Published outline bands pass with ±uncertainty inside limit (oem.py)',
             basis='hold_gate', nominal='Cleared', unit='pass/hold',
             limit='HOLD buying 20 / machining metal until all published bands pass',
             notes='Run python qualification/oem.py --log ... on real micrometer readings'),
        dict(category='hold_gate', item_id='GATE-03',
             feature='Slim rear clearance passes with real wire + termination (lead_budget.py)',
             basis='hold_gate', nominal='Cleared', unit='pass/hold',
             limit='HOLD buying 20 until <=11.60 mm above rear ear face verified',
             notes='Bare motor alone cannot clear GATE-03'),
        dict(category='hold_gate', item_id='GATE-04',
             feature='Passive tilt/play logged & separated fastener sorting gates verified',
             basis='hold_gate', nominal='Cleared', unit='pass/hold',
             limit='S1r 2.80-3.10; S2e/S4t 3.80-4.05; S3c 3.80-4.10; ear <=0.05; S8/S8p',
             notes='qualification/play/measurements_template.csv & hardware/sorting/worksheet.csv'),
        dict(category='hold_gate', item_id='GATE-05',
             feature='Written supplier answers received for all 9 technical questions (Q1-Q9)',
             basis='hold_gate', nominal='Cleared', unit='pass/hold',
             limit='HOLD buying 20; no fabricated bearing, torque, thread, or protocol limits',
             notes='SUP-01 through SUP-09'),
        dict(category='hold_gate', item_id='GATE-06',
             feature='No hole/contact probing done prematurely; Stage 2 powered bench stays HOLD',
             basis='hold_gate', nominal='Cleared', unit='pass/hold',
             limit='WAIT for written Q6 & Q9 procedures; see electronics/qualification.md',
             notes='Zero power, zero human tests, zero arbitrary safe DMM voltage'),
    ]
