"""Unpowered single-finger spread-zero alignment & metrology carrier (mm, deg).

    python fixture.py --hand PATH_TO_HAND20 --out .work/zero29

Holds any removed Slim finger module (index, middle, ring, little) via its
machined `palm.seat()` datum while keeping:
  - 100% open +Z access to all 5 x M1.6x3 spread rotor screws (T4 Ø2.5 x 40)
  - 100% open +Z access to both M2x6 seat mounting screws (Wera 2054 Ø3.0 x 40)
  - 100% open +X metal-to-metal metrology corridor (`palm.seat()` +X = +8.90 flat
    overhangs the printed carrier by 0.60 mm; MCP/PIP/DIP machined +X = +11.20
    root faces are fully exposed — zero reliance on printed tips, cheeks, or print
    surfaces as precision datums).

Engineering verification only. Never modifies CAD or profile.json.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from math import atan, degrees
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_HAND = HERE.parents[2]
DEFAULT_STAGE = Path('.work/zero29')

# Carrier geometry in `{finger}_spread` frame (+X metrology side, +Y distal, +Z dorsal/up).
# Seat back face sits at Z = -1.75; spread motor stator ends at Z = -9.55, tail keepout at -11.25.
BASE_Z0, BASE_Z1 = -16.50, -12.50      # 4.0 mm flat base on surface plate (1.25 mm below tail keepout)
PAD_Z1 = -1.75                         # matches stack.SEAT_BACK exactly
CARRIER_X0, CARRIER_X1 = -18.00, 8.30  # +8.30 stays 0.60 mm inboard of palm.seat() +X = +8.90 flat
PAD_X0, PAD_X1 = -9.50, 8.30           # >= 1.40 mm PETG wall around X = +5.30 ruthex M2 insert (r=1.60)
PAD_Y0, PAD_Y1 = -21.00, -10.00        # clears Ø16 motor barrel (Y=-8.0) & ear screw head (Y=-7.99) by >= 2.0 mm
BASE_Y0, BASE_Y1 = -21.00, 22.00       # compact stable footprint on surface plate
INSERT_XY = ((-5.30, -15.20), (5.30, -15.20))
INSERT_R, INSERT_DEPTH = 1.60, 5.10    # ruthex RX-M2x4 pocket matching slim/palm.py
CLAMP_HOLES_XY = ((-14.00, -15.20), (-14.00, 15.00))
CLAMP_HOLE_R = 2.25                    # M4 hold-down clearance on -X side (away from +X metrology)

# Machined metal datum planes in `{finger}_spread` frame (never printed surfaces).
SEAT_FLAT_X = 8.90                     # palm.seat() +X machined flat, Y in [-6.80, +6.80], Z in [-1.75, +0.75]
TAB_FLAT_X = 7.25                      # palm.seat() tab +X machined flat, Y in [-15.2, -10.9], Z in [-1.75, +0.75]
LINK_ROOT_X = 11.20                    # MCP, PIP, DIP machined +X output faces
NOMINAL_STEP_MM = LINK_ROOT_X - SEAT_FLAT_X  # 2.30 mm nominal step from seat flat to finger +X faces
DATUM_SPAN_MM = 20.50                  # Y = -14.5 (tab +7.25) to Y = +6.0 (seat +8.90)
SEAT_FLAT_SPAN_MM = 12.00              # Y = -6.0 to +6.0 on single seat +8.90 flat

# Instrument uncertainties (deterministic worst-case, no synthetic probabilities).
DTI_POINT_ERR_MM = 0.01                # 0.01 mm dial test indicator repeatability per contact
DTI_DIFF_ERR_MM = 0.02                 # worst-case difference between two readings
FEELER_GO_MM = 0.05                    # 0.05 mm metal feeler gauge
PRINT_ERR_MM = 0.20                    # Kobra X PETG held print band (NOT a precision datum)


def use_hand(hand: Path):
    sys.dont_write_bytecode = True
    path = str(Path(hand).resolve())
    if sys.path[:1] != [path]:
        sys.path.insert(0, path)
    from slim import profile
    return profile


def metrology_budget(profile) -> dict:
    """Deterministic angle-uncertainty budget across all 4 fingers (no synthetic probabilities)."""
    # Datum A alignment error: external ground parallel registered to machined palm.seat() (+X flat + tab step).
    datum_two_step_deg = degrees(atan(DTI_DIFF_ERR_MM / DATUM_SPAN_MM))
    datum_single_flat_deg = degrees(atan(DTI_DIFF_ERR_MM / SEAT_FLAT_SPAN_MM))

    fingers = {}
    for f in profile.FINGERS:
        l1, l2, _ = profile.lengths(f)
        y_mcp = float(profile.CONFIG['spread_offset'])
        y_pip = y_mcp + l1
        y_dip = y_pip + l2
        span_mcp_dip = l1 + l2

        chord_dti_deg = degrees(atan(DTI_DIFF_ERR_MM / span_mcp_dip))
        seat_to_dip_dti_deg = degrees(atan(DTI_DIFF_ERR_MM / y_dip))
        total_dti_deg = datum_two_step_deg + seat_to_dip_dti_deg
        feeler_005_deg = degrees(atan(FEELER_GO_MM / span_mcp_dip))
        feeler_010_deg = degrees(atan(0.10 / span_mcp_dip))

        # Runout signal at DIP for 0.10 deg target and 3.80 deg uncalibrated clocking fault.
        signal_010_mm = y_dip * (0.10 * 3.141592653589793 / 180.)
        signal_380_mm = y_dip * (3.80 * 3.141592653589793 / 180.)

        fingers[f] = {
            'y_mcp_mm': round(y_mcp, 2),
            'y_pip_mm': round(y_pip, 2),
            'y_dip_mm': round(y_dip, 2),
            'span_mcp_to_dip_mm': round(span_mcp_dip, 2),
            'dti_chord_uncertainty_deg': round(chord_dti_deg, 3),
            'dti_seat_to_dip_uncertainty_deg': round(seat_to_dip_dti_deg, 3),
            'dti_total_worst_deg': round(total_dti_deg, 3),
            'meets_010_deg_budget': total_dti_deg <= 0.10,
            'feeler_005_equiv_deg': round(feeler_005_deg, 3),
            'feeler_010_equiv_deg': round(feeler_010_deg, 3),
            'dip_signal_at_010_deg_mm': round(signal_010_mm, 3),
            'dip_signal_at_380_deg_fault_mm': round(signal_380_mm, 2),
        }

    # Negative controls: why printed gauges and plain calipers fail the 0.10 deg budget.
    print_over_yoke_deg = degrees(atan(PRINT_ERR_MM / 24.0))
    print_over_middle_deg = degrees(atan(PRINT_ERR_MM / fingers['middle']['span_mcp_to_dip_mm']))
    return {
        'datum_registration': {
            'seat_flat_x_mm': SEAT_FLAT_X,
            'tab_flat_x_mm': TAB_FLAT_X,
            'machined_step_seat_to_tab_mm': round(SEAT_FLAT_X - TAB_FLAT_X, 3),
            'nominal_step_seat_to_links_mm': round(NOMINAL_STEP_MM, 3),
            'carrier_max_x_mm': CARRIER_X1,
            'seat_overhang_past_carrier_mm': round(SEAT_FLAT_X - CARRIER_X1, 3),
            'datum_two_step_span_mm': DATUM_SPAN_MM,
            'datum_two_step_uncertainty_deg': round(datum_two_step_deg, 3),
            'datum_single_flat_uncertainty_deg': round(datum_single_flat_deg, 3),
        },
        'fingers': fingers,
        'not_achievable_controls': {
            'printed_gauge_over_24mm_yoke_deg': round(print_over_yoke_deg, 3),
            'printed_gauge_over_77mm_chord_deg': round(print_over_middle_deg, 3),
            'why_print_not_datum': 'Kobra X PETG +-0.20 mm print band gives 0.48 deg over 24 mm yoke and 0.15 deg over 77 mm chord; print holds parts only, never defines Datum A.',
            'why_caliper_insufficient': 'Handheld digital caliper lacks square registration to palm.seat() and suffers >= 0.10 mm jaw-yaw error (> 0.24 deg).',
        },
    }


def build_carrier(omit_ear_clearance: bool = False):
    """Build the Kobra X PETG single-finger carrier solid (support-free, -Z down)."""
    import cadquery as cq

    # Flat base plate on surface plate (Z = -16.5..-12.5), rounded corners in plan.
    base = (cq.Workplane('XY', origin=(0, 0, BASE_Z0))
            .moveTo(CARRIER_X0, BASE_Y0).lineTo(CARRIER_X1, BASE_Y0)
            .lineTo(CARRIER_X1, BASE_Y1).lineTo(CARRIER_X0, BASE_Y1).close()
            .extrude(BASE_Z1 - BASE_Z0).edges('|Z').fillet(2.0).val())

    # Raised seat mounting block under palm.seat() tab (Y = -21..-10, Z = -12.5..-1.75).
    # If omit_ear_clearance=True (negative fault control), extend pad into Y=+9 under ear screws!
    pad_y1 = 9.0 if omit_ear_clearance else PAD_Y1
    pad = (cq.Workplane('XY', origin=(0, 0, BASE_Z1))
           .moveTo(PAD_X0, PAD_Y0).lineTo(PAD_X1, PAD_Y0)
           .lineTo(PAD_X1, pad_y1).lineTo(PAD_X0, pad_y1).close()
           .extrude(PAD_Z1 - BASE_Z1).edges('|Z').fillet(1.5).val())

    body = base.fuse(pad).clean()

    # Two ruthex RX-M2x4 heat-set insert pockets at SEAT_YZ = (+-5.30, -15.20).
    for x, y in INSERT_XY:
        pocket = cq.Solid.makeCylinder(INSERT_R, INSERT_DEPTH + 0.1, (x, y, PAD_Z1 - INSERT_DEPTH))
        body = body.cut(pocket)

    # Two M4 hold-down holes on the -X side (away from +X metrology corridor).
    for x, y in CLAMP_HOLES_XY:
        hole = cq.Solid.makeCylinder(CLAMP_HOLE_R, BASE_Z1 - BASE_Z0 + 1.0, (x, y, BASE_Z0 - 0.5))
        body = body.cut(hole)

    solids = body.clean().Solids()
    if len(solids) != 1:
        raise RuntimeError(f'Expected 1 solid carrier, got {len(solids)}')
    return solids[0]


def verify_cad(profile, hand: Path, stage: Path | None = None) -> dict:
    """Verify carrier against all 4 real finger modules, drivers, and negative controls."""
    from OCP.BOPAlgo import BOPAlgo_Options
    from OCP.OSD import OSD_ThreadPool
    BOPAlgo_Options.SetParallelMode_s(False)
    OSD_ThreadPool.DefaultPool_s(1).Init(1)
    import cadquery as cq
    import numpy as np
    from handcad.core import place
    from slim import drives, fingers, palm
    from slim.architecture import stack

    start = time.time()
    carrier = build_carrier(omit_ear_clearance=False)
    bb = carrier.BoundingBox()

    all_palm = palm.build()
    all_fingers = fingers.build()
    local_stator = drives.local_shapes()['stator']

    # Build real driver swept shafts in `{finger}_spread` frame:
    # 5 x M1.6x3 spread rotor screws: Wiha 26704 / Wera 2067 TX 4 (Ø2.5 x 40 from +Z).
    clock = np.linalg.inv(profile.frames()['index_spread']) @ profile.drive_frame('index_spread')
    motor = place(local_stator, clock)
    t4_shafts = cq.Compound.makeCompound([
        place(stack.axial(stack.FRONT - 0.5, stack.FRONT + 45.0, 1.25, y, z), clock)
        for y, z in stack.ROTOR_YZ
    ])
    # 2 x M2x6 seat screws: Wera 2054 1.3 hex (Ø3.0 x 40 from +Z).
    hex_shafts = cq.Compound.makeCompound([
        cq.Solid.makeCylinder(1.50, 45.0, (x, y, PAD_Z1 + 2.5))
        for x, y in INSERT_XY
    ])
    # External ground steel parallel sitting on surface plate (Z=-16.5..+2.0) against X=+8.90 seat flat.
    parallel = cq.Solid.makeBox(10.0, 140.0, 18.5, (SEAT_FLAT_X, -22.0, BASE_Z0))
    # +X DTI metrology corridor (X = +8.5..+20.0, Y = -18..+108, Z = -1.2..+7.5).
    dti_corridor = cq.Solid.makeBox(11.5, 126.0, 8.7, (8.50, -18.0, -1.20))

    per_finger = {}
    for f in profile.FINGERS:
        inv = np.linalg.inv(profile.frames()[f'{f}_spread'])
        seat = next(place(p.shape, inv) for p in all_palm if p.name == f'palm_{f}_spread_seat')
        ears = cq.Compound.makeCompound([
            place(p.shape, inv) for p in all_palm if p.name.startswith(f'{f}_spread_ear_screw_')
        ])
        tail = place(stack.tail_keepout(), clock)
        moving_metal = cq.Compound.makeCompound([
            place(p.shape, inv) for p in all_fingers
            if p.link.startswith(f'{f}_') and p.process == 'machine'
        ])
        moving_print = cq.Compound.makeCompound([
            place(p.shape, inv) for p in all_fingers
            if p.link.startswith(f'{f}_') and p.process == 'print'
        ])
        # Seat is bolted flush on Z = -1.75 (zero penetration check via Boolean intersection volume).
        seat_overlap_mm3 = float(carrier.intersect(seat).Volume())
        per_finger[f] = {
            'seat_contact_mm': round(float(carrier.distance(seat)), 4),
            'seat_overlap_mm3': round(seat_overlap_mm3, 6),
            'ear_screws_clearance_mm': round(float(carrier.distance(ears)), 3),
            'spread_stator_clearance_mm': round(float(carrier.distance(motor)), 3),
            'tail_keepout_clearance_mm': round(float(carrier.distance(tail)), 3),
            'moving_metal_clearance_mm': round(float(carrier.distance(moving_metal)), 3),
            'moving_print_clearance_mm': round(float(carrier.distance(moving_print)), 3),
            'parallel_to_seat_contact_mm': round(float(parallel.distance(seat)), 4),
            'parallel_to_carrier_gap_mm': round(float(parallel.distance(carrier)), 3),
        }

    # Negative fault control: omitting ear clearance causes hard overlap with spread ear screws & motor!
    bad_carrier = build_carrier(omit_ear_clearance=True)
    inv_idx = np.linalg.inv(profile.frames()['index_spread'])
    idx_ears = cq.Compound.makeCompound([
        place(p.shape, inv_idx) for p in all_palm if p.name.startswith('index_spread_ear_screw_')
    ])
    bad_ear_overlap_mm3 = float(bad_carrier.intersect(idx_ears).Volume())

    # Printability & wall thickness check on carrier.
    insert_min_wall_x = round(PAD_X1 - (INSERT_XY[1][0] + INSERT_R), 3)

    out = {
        'carrier_bbox_mm': {
            'x': [round(bb.xmin, 2), round(bb.xmax, 2)],
            'y': [round(bb.ymin, 2), round(bb.ymax, 2)],
            'z': [round(bb.zmin, 2), round(bb.zmax, 2)],
            'volume_cm3': round(float(carrier.Volume()) / 1000.0, 2),
        },
        'printability': {
            'bed_face': '-Z (Z = -16.50 mm, flat)',
            'support_required': False,
            'min_insert_wall_mm': insert_min_wall_x,
            'beads_at_042mm': round(insert_min_wall_x / 0.42, 2),
        },
        'tool_access_mm': {
            't4_5x_rotor_screws_to_carrier': round(float(carrier.distance(t4_shafts)), 3),
            'wera_2x_seat_screws_to_carrier': round(float(carrier.distance(hex_shafts)), 3),
            'dti_corridor_to_carrier': round(float(carrier.distance(dti_corridor)), 3),
            'external_parallel_to_carrier': round(float(carrier.distance(parallel)), 3),
        },
        'per_finger_cad': per_finger,
        'negative_controls': {
            'omit_ear_clearance_overlap_mm3': round(bad_ear_overlap_mm3, 4),
            'fault_detected': bad_ear_overlap_mm3 > 0.5,
        },
        'elapsed_s': round(time.time() - start, 2),
    }

    if stage is not None:
        stage.mkdir(parents=True, exist_ok=True)
        step_path = stage / 'spread_setup_carrier.step'
        stl_path = stage / 'spread_setup_carrier.stl'
        cq.exporters.export(carrier, str(step_path))
        cq.exporters.export(carrier, str(stl_path), tolerance=0.02, angularTolerance=0.1)
        out['staged_exports'] = {
            'step': step_path.name,
            'stl': stl_path.name,
            'step_sha256': hashlib.sha256(step_path.read_bytes()).hexdigest(),
            'stl_sha256': hashlib.sha256(stl_path.read_bytes()).hexdigest(),
        }
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--hand', type=Path, default=DEFAULT_HAND, help='hand20 folder to read')
    p.add_argument('--cad', action='store_true', help='verify carrier against real finger solids & export STEP/STL')
    p.add_argument('--stage', type=Path, default=DEFAULT_STAGE, help='staging dir for STEP/STL exports')
    p.add_argument('--out', type=Path, default=HERE / 'setup_results.json', help='JSON report path')
    a = p.parse_args()

    profile = use_hand(a.hand)
    sources = ('slim/palm.py', 'slim/links.py', 'slim/fingers.py', 'slim/tipshape.py',
               'slim/architecture/stack.py', 'slim/profile.py')
    data = {
        'contract': profile.CONFIG['schema'],
        'physical_test': False,
        'sha256': {s: hashlib.sha256((a.hand / s).read_bytes()).hexdigest() for s in sources},
        'metrology': metrology_budget(profile),
    }
    if a.cad:
        data['cad'] = verify_cad(profile, a.hand, a.stage)
        if a.stage is not None:
            (a.stage / 'setup_results.json').write_text(json.dumps(data, indent=1) + '\n')

    a.out.write_text(json.dumps(data, indent=1) + '\n')
    print(json.dumps(data['metrology']['fingers'], indent=2))
    if 'cad' in data:
        print('TOOL ACCESS:', data['cad']['tool_access_mm'])
        print('NEGATIVE CONTROL:', data['cad']['negative_controls'])
        for f, v in data['cad']['per_finger_cad'].items():
            print(f'  {f:8s} {v}')


if __name__ == '__main__':
    main()
