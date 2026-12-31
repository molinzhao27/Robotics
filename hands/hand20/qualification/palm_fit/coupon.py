"""HAND20 Slim radial palm/guard fit trial (`qualification/palm_fit`, mm, g).

    python -m qualification.palm_fit.coupon --hand . --transfer PATH_TO_TRANSFER

Genuine boolean intersection of canonical `slim.palm` (`palm_frame` + `palm_guard`)
covering the two un-couponed OPEN (±0.50 mm) desktop FDM risks (Rows 1 + 5):
  - Flat `index_spread` 14.90 mm seat-tab slot + 1.50 mm cheeks + 2x RX-M2x4 pockets
  - 20 deg tilted `thumb_opposition` 14.90 mm seat-tab slot + 2x RX-M2x4 pockets
  - Both radial `palm_guard` towers (`guard_1` (-22, 3.2) & `guard_3` (-21, 44), 40.81 mm pitch)
    + matching `palm_guard` strip (`Ø2.40` bores + `Ø4.0 x 90 deg` countersinks)
  - Off-motor flat `14.50 mm` tab proxy (`tab_gauge_14p50`, for future caliper measurement)

Unpowered mechanical geometry trial only. Does NOT prove full-palm warping,
horizontal M3 pocket droop, full-hand seat/tool access, or insert pullout strength.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_HAND = HERE.parents[1]
CURRENT_REPORT = HERE / 'report_r120_l8.json'
PETG_DENSITY_G_CM3 = 1.23

# Canonical crop boxes in Slim palm world frame (mm).
# Chosen strictly to preserve 1 connected solid per part with zero tiny islands.
FRAME_CROP = (-42.0, -14.5, -0.5, 62.0, -10.5, 10.0)
GUARD_CROP = (-32.0, -14.5, 0.0, 53.0, 7.0, 11.0)
SOURCES = ('slim/palm.py', 'slim/architecture/stack.py', 'slim/profile.py', 'slim/architecture/profile.json')


def _box(x0, x1, y0, y1, z0, z1):
    import cadquery as cq
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def _use_hand(hand: Path):
    sys.dont_write_bytecode = True
    root = str(Path(hand).resolve())
    if sys.path[:1] != [root]:
        sys.path.insert(0, root)


def _bed_contact_area(shape, z_plane: float) -> float:
    faces = [f for f in shape.Faces()
             if abs(f.BoundingBox().zmin - z_plane) < 1e-3 and abs(f.BoundingBox().zmax - z_plane) < 1e-3]
    return float(sum(f.Area() for f in faces))


def _tab_gauge(width: float):
    """Flat off-motor seat-tab proxy matching slim/palm.py TAB geometry (2.50 mm thick)."""
    import cadquery as cq
    from slim import palm
    from slim.architecture import stack

    t = stack.SEAT_FRONT - stack.SEAT_BACK  # 2.50 mm
    y0, y1 = palm.TAB[0], -8.5              # -19.2..-8.5 (10.7 mm long, clears seat lugs)
    plate = (cq.Workplane('XY', origin=(0, (y0 + y1) / 2, 0))
             .rect(width, y1 - y0).extrude(t).edges('|Z').fillet(min(palm.TAB_R, width / 2 - 0.5)).val())
    # Real Ø2.40 M2 holes at exact SEAT_YZ pitch (+-5.30, Y=-15.20).
    for y, z_off in palm.SEAT_YZ:
        plate = plate.cut(cq.Solid.makeCylinder(1.20, t + 1.0, (z_off, y, -0.5)))
    return plate.clean().Solids()[0]


def _place_tab_in_seat(tab_shape, joint: str):
    """Map local XY tab gauge into a canonical palm seat frame (local +X = thickness, +Y = tab Y, +Z = tab width)."""
    import numpy as np
    from handcad.core import place
    from slim import palm
    from slim.architecture import stack

    # Tab gauge is drawn with width along X, tab-Y along Y, thickness [0, 2.5] along Z.
    # Pure +90 deg rotation about Y (det = +1) maps local +Z -> +X, +Y -> +Y, +X -> -Z.
    M_local = np.array([
        [0., 0., 1., stack.SEAT_BACK],
        [0., 1., 0., 0.],
        [-1., 0., 0., 0.],
        [0., 0., 0., 1.],
    ])
    return place(tab_shape, palm.seat_frame(joint) @ M_local)


def build_parts(hand: Path) -> dict:
    """Extract canonical radial frame & guard crops + flat 14.50 mm tab gauge."""
    _use_hand(hand)
    from slim import palm

    return _crop({p.name: p.shape for p in palm.build()}, palm.TAB_W)


def _crop(all_palm, tab_width):
    frame_crop = all_palm['palm_frame'].intersect(_box(*FRAME_CROP)).clean()
    guard_crop = all_palm['palm_guard'].intersect(_box(*GUARD_CROP)).clean()
    tab_14p50 = _tab_gauge(tab_width)

    for name, s in (('palm_frame_radial_crop', frame_crop),
                    ('palm_guard_radial_crop', guard_crop),
                    ('tab_gauge_14p50', tab_14p50)):
        sols = s.Solids()
        if len(sols) != 1 or not s.isValid():
            raise RuntimeError(f'{name}: expected 1 valid solid, got {len(sols)} (valid={s.isValid()})')

    return {
        'palm_frame_radial_crop': frame_crop.Solids()[0],
        'palm_guard_radial_crop': guard_crop.Solids()[0],
        'tab_gauge_14p50': tab_14p50,
    }


def _to_print_pose(name: str, shape):
    """Orient part into its canonical Kobra X print pose sitting flat at Z = 0."""
    if name == 'palm_guard_radial_crop':
        # +Z dorsal outer face down (rx = 180 deg), matching recipes-slim.json.
        s = shape.rotate((0, 0, 0), (1, 0, 0), 180.0)
        transform = {'rotate_xyz_deg': [180.0, 0.0, 0.0], 'down_local': '+z', 'support': 'none', 'brim_mm': 3}
    elif name == 'palm_frame_radial_crop':
        # -Z palm floor down (0 deg), matching recipes-slim.json.
        s = shape
        transform = {'rotate_xyz_deg': [0.0, 0.0, 0.0], 'down_local': '-z', 'support': 'part', 'brim_mm': 3}
    else:
        # Flat tab gauge -Z down, no supports.
        s = shape
        transform = {'rotate_xyz_deg': [0.0, 0.0, 0.0], 'down_local': '-z', 'support': 'none', 'brim_mm': 0}

    sbb = s.BoundingBox()
    cx, cy = (sbb.xmin + sbb.xmax) / 2.0, (sbb.ymin + sbb.ymax) / 2.0
    placed = s.translate((-cx, -cy, -sbb.zmin))
    transform['translate_mm'] = [round(-cx, 3), round(-cy, 3), round(-sbb.zmin, 3)]
    return placed, transform


def verify_and_export(hand: Path, transfer_dir: Path | None = None) -> dict:
    """Run deterministic CAD verification + negative controls, and optionally stage STEP/STL."""
    from OCP.BOPAlgo import BOPAlgo_Options
    from OCP.OSD import OSD_ThreadPool
    BOPAlgo_Options.SetParallelMode_s(False)
    OSD_ThreadPool.DefaultPool_s(1).Init(1)
    import cadquery as cq

    start = time.time()
    _use_hand(hand)
    from math import hypot
    from slim import palm, profile

    from qualification.production_tip.lineage import source_identity
    identity = source_identity(hand)
    all_palm = {p.name: p.shape for p in palm.build()}
    coupons = _crop(all_palm, palm.TAB_W)
    frame_c = coupons['palm_frame_radial_crop']
    guard_c = coupons['palm_guard_radial_crop']
    tab_go = coupons['tab_gauge_14p50']

    idx_seat = all_palm['palm_index_spread_seat']
    thm_seat = all_palm['palm_thumb_opposition_seat']
    g1_screw = all_palm['palm_guard_1_screw']
    g3_screw = all_palm['palm_guard_3_screw']

    # Positive fits against canonical seats, guard, and 14.50 mm tab gauge.
    tab_go_idx = _place_tab_in_seat(tab_go, 'index_spread')
    tab_go_thm = _place_tab_in_seat(tab_go, 'thumb_opposition')

    # Negative control 1: oversized 14.95 mm tab (+0.45 over 14.50, simulating OPEN -0.20 closure).
    tab_nogo = _tab_gauge(14.95)
    tab_nogo_idx = _place_tab_in_seat(tab_nogo, 'index_spread')
    tab_nogo_thm = _place_tab_in_seat(tab_nogo, 'thumb_opposition')

    # Negative control 2: 0.30 mm lateral insert drift on guard_1 ISO 14581 M2x6 countersunk screw.
    g1_screw_drift = g1_screw.translate((0.30, 0.0, 0.0))

    positive_checks = {
        'index_real_seat_overlap_mm3': round(float(frame_c.intersect(idx_seat).Volume()), 6),
        'thumb_real_seat_overlap_mm3': round(float(frame_c.intersect(thm_seat).Volume()), 6),
        'guard_to_frame_contact_mm': round(float(frame_c.distance(guard_c)), 4),
        'guard_to_frame_overlap_mm3': round(float(frame_c.intersect(guard_c).Volume()), 6),
        'guard_1_screw_overlap_mm3': round(float(guard_c.intersect(g1_screw).Volume()), 6),
        'guard_3_screw_overlap_mm3': round(float(guard_c.intersect(g3_screw).Volume()), 6),
        'tab_14p50_index_overlap_mm3': round(float(frame_c.intersect(tab_go_idx).Volume()), 6),
        'tab_14p50_thumb_overlap_mm3': round(float(frame_c.intersect(tab_go_thm).Volume()), 6),
    }

    negative_controls = {
        'tab_nogo_14p95_index_overlap_mm3': round(float(frame_c.intersect(tab_nogo_idx).Volume()), 4),
        'tab_nogo_14p95_thumb_overlap_mm3': round(float(frame_c.intersect(tab_nogo_thm).Volume()), 4),
        'guard_1_csk_drift_0p30_overlap_mm3': round(float(guard_c.intersect(g1_screw_drift).Volume()), 4),
    }
    negative_controls['all_faults_caught'] = (
        negative_controls['tab_nogo_14p95_index_overlap_mm3'] > 0.1
        and negative_controls['tab_nogo_14p95_thumb_overlap_mm3'] > 0.1
        and negative_controls['guard_1_csk_drift_0p30_overlap_mm3'] > 0.1
    )

    if any(v != 0.0 for v in positive_checks.values()) or not negative_controls['all_faults_caught']:
        raise ValueError(f'Palm coupon fit failed: {positive_checks}, {negative_controls}')

    parts_meta = {}
    total_vol = 0.0
    if transfer_dir is not None:
        (transfer_dir / 'step').mkdir(parents=True, exist_ok=True)
        (transfer_dir / 'stl').mkdir(parents=True, exist_ok=True)

    for name, shape in coupons.items():
        vol_cm3 = float(shape.Volume()) / 1000.0
        total_vol += vol_cm3
        printed, tf = _to_print_pose(name, shape)
        pbb = printed.BoundingBox()
        wbb = shape.BoundingBox()
        bed_area = _bed_contact_area(printed, 0.0)
        entry = {
            'solids': len(shape.Solids()),
            'valid': bool(shape.isValid()),
            'volume_cm3': round(vol_cm3, 3),
            'est_mass_petg_g': round(vol_cm3 * PETG_DENSITY_G_CM3, 2),
            'bed_contact_mm2': round(bed_area, 1),
            'world_bbox_mm': {
                'x': [round(wbb.xmin, 2), round(wbb.xmax, 2)],
                'y': [round(wbb.ymin, 2), round(wbb.ymax, 2)],
                'z': [round(wbb.zmin, 2), round(wbb.zmax, 2)],
            },
            'print_size_mm': [round(pbb.xlen, 2), round(pbb.ylen, 2), round(pbb.zlen, 2)],
            'print_transform': tf,
            'recipe_hint': {
                'printer': 'Anycubic Kobra X',
                'material': 'PETG',
                'nozzle_mm': 0.40,
                'layer_mm': 0.16,
                'first_layer_mm': 0.20,
                'first_layer_width_mm': 0.42,
                'walls': 4,
                'infill_pct': 40,
                'support': tf['support'],
                'brim_mm': tf['brim_mm'],
            },
        }
        if transfer_dir is not None:
            step_p = transfer_dir / 'step' / f'{name}.step'
            stl_p = transfer_dir / 'stl' / f'{name}.stl'
            cq.exporters.export(shape, str(step_p))
            cq.exporters.export(printed, str(stl_p), tolerance=0.02, angularTolerance=0.1)
            entry['files'] = {
                'step': f'step/{name}.step',
                'stl': f'stl/{name}.stl',
                'step_sha256': hashlib.sha256(step_p.read_bytes()).hexdigest(),
                'stl_sha256': hashlib.sha256(stl_p.read_bytes()).hexdigest(),
            }
        parts_meta[name] = entry

    pf_bb = all_palm['palm_frame'].BoundingBox()
    g1, g3 = palm.GUARD_XY[0], palm.GUARD_XY[2]
    report = {
        'schema': 'hand20.palm_fit.v1',
        'source': identity,
        'physical_test': False,
        'sha256': {s: hashlib.sha256((hand / s).read_bytes()).hexdigest() for s in SOURCES},
        'skeleton_sha256': hashlib.sha256(
            json.dumps(profile.CONFIG, sort_keys=True).encode()
        ).hexdigest(),
        'palm_datums': {
            'slot_y_mm': round(float(palm.SLOT_Y), 3),
            'guard_xy_mm': [[round(float(x), 3), round(float(y), 3)] for x, y in palm.GUARD_XY],
            'radial_guard_pitch_mm': round(hypot(g3[0] - g1[0], g3[1] - g1[1]), 2),
            'full_palm_frame_bbox_mm': [round(pf_bb.xlen, 2), round(pf_bb.ylen, 2), round(pf_bb.zlen, 2)],
        },
        'assumed_actuators': {
            'model': 'Mosrac J1506 (published outline J01506-00000 V1.0 / CAD assumption only)',
            'physically_measured': False,
            'note': 'Seat-tab and guard-tower fits here are evaluated in nominal CAD only; no actuator or printed coupon has been physically measured or energized.',
        },
        'crop_boxes_world_mm': {'frame': list(FRAME_CROP), 'guard': list(GUARD_CROP)},
        'kit_totals': {
            'volume_cm3': round(total_vol, 3),
            'est_mass_petg_g': round(total_vol * PETG_DENSITY_G_CM3, 2),
        },
        'parts': parts_meta,
        'positive_checks': positive_checks,
        'negative_controls': negative_controls,
        'explicitly_unqualified': [
            f'Full-span palm_frame warping across {pf_bb.xlen:.1f}x{pf_bb.ylen:.1f} mm tray and ulnar side (guard_4 {list(palm.GUARD_XY[3])}, SLOT_Y={palm.SLOT_Y:.2f})',
            'Actual heat-set insert pullout strength or thermal drift (supplier ruthex process required; no authorization to heat inserts here)',
            'Horizontal M3 wrist pocket droop on palm_frame arm face (Y=-25)',
            'Full-hand digit seat insertion and tool access',
            'Any electrical, motor, or powered operation',
        ],
        'elapsed_s': round(time.time() - start, 2),
    }

    if transfer_dir is not None:
        (transfer_dir / 'manifest.json').write_text(json.dumps(report, indent=2) + '\n')
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--hand', type=Path, default=DEFAULT_HAND, help='hand20 folder to read')
    p.add_argument('--transfer', type=Path, default=None, help='optional portable STEP/STL transfer output directory')
    p.add_argument('--out', type=Path, default=CURRENT_REPORT, help='JSON report output path')
    a = p.parse_args()

    if a.out.resolve() == (HERE / 'report.json').resolve():
        p.error('report.json is archived. Choose a separate output.')
    report = verify_and_export(a.hand, a.transfer)
    a.out.write_text(json.dumps(report, indent=2) + '\n')
    print(f"Kit total: {report['kit_totals']['volume_cm3']} cm3 ({report['kit_totals']['est_mass_petg_g']} g PETG)")
    print('Positive checks:', report['positive_checks'])
    print('Negative controls:', report['negative_controls'])
    for name, m in report['parts'].items():
        print(f"  {name:24s} {m['est_mass_petg_g']:5.2f} g  bed={m['bed_contact_mm2']:5.1f} mm2  size={m['print_size_mm']}  support={m['recipe_hint']['support']}")


if __name__ == '__main__':
    main()
