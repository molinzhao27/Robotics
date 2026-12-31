"""Reproducible R120 L8 builder for the active 23-part unpowered passive fit hand + gauge.

Reuses only the three canonical in-repo generators:
  - slim/mockup/export.py                    -> palm, 15 digit links (I/M/R/L 1..3, T 1..3), separate gauge
  - qualification/passive_tips/export.py     -> 5 approved swept tips (no engraved marks)
  - qualification/true_cuff/true_cuff_cad.py -> 2 split wrist halves (true_cuff_wrist_proximal/distal)

Hardware for this hand
  - revised-18-14-washer (82 solids = 23 PETG + 59 hardware)
      17x M3x18 (15 flex + 2 wrist) + 5x M3x14 (spread/opp) full-thread ISO 4762/DIN 912,
      22x DIN 985 M3 locknuts, 15x DIN 433 / ISO 7092 M3 small washers (3.2x6.0x0.50 mm)
      under the 15 flexion socket HEADS only (never under nut, none on wrist or spread).

Never generates .3mf or G-code, never slices, and never includes drive parts or material estimates.
"""
from __future__ import annotations

import argparse
import contextlib
from dataclasses import replace
import hashlib
import itertools
import json
import re
import shutil
import sys
import tempfile
from pathlib import Path

import cadquery as cq
import manifold3d as mf
import numpy as np
import trimesh

from . import plates, target

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]


def _ensure_paths(root: Path):
    for p in (str(root / 'qualification' / 'true_cuff'), str(root / 'slim' / 'mockup'), str(root)):
        if p not in sys.path:
            sys.path.insert(0, p)


# Canonical 23 active assembled hand parts (in assembly order) + 1 separate gauge.
MOCKUP_BODY_PARTS = (
    'palm',
    'index_1_knuckle', 'index_2_proximal', 'index_3_middle',
    'middle_1_knuckle', 'middle_2_proximal', 'middle_3_middle',
    'ring_1_knuckle', 'ring_2_proximal', 'ring_3_middle',
    'little_1_knuckle', 'little_2_proximal', 'little_3_middle',
    'thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal',
)
SWEPT_TIP_DIGITS = ('index', 'middle', 'ring', 'little', 'thumb')
TRUE_CUFF_WRIST_PARTS = ('true_cuff_wrist_proximal', 'true_cuff_wrist_distal')

FORBIDDEN_IN_ASSEMBLY = {
    'gauge', 'wrist', 'stand', 'passive_cuff_shoe',
    'true_cuff_coupon_base', 'true_cuff_coupon_plug',
}

# Nominal DIN 433 / ISO 7092 M3 small-OD washer (ID 3.20-3.38, OD 5.70-6.00, t 0.45-0.55 mm).
DIN433_M3 = dict(standard='DIN 433 / ISO 7092 M3', id_mm=3.20, od_mm=6.00, thickness_mm=0.50,
                 id_range_mm=[3.20, 3.38], od_range_mm=[5.70, 6.00], thickness_range_mm=[0.45, 0.55])

HARDWARE_SETS = {
    'revised-18-14-washer': dict(
        label='Default unpowered passive hardware (17x M3x18 + 5x M3x14 full-thread ISO 4762/DIN 912 + 22x DIN 985 M3 + 15x DIN 433 / ISO 7092 M3 under flexion HEADS only)',
        long_mm=18,
        short_mm=14,
        washer=DIN433_M3,
        washer_qty=15,
        flex_tail_vs_petg_mm=-0.30,
        flex_head_recess_mm=1.10,
        expected_fastener_solids=59,
    ),
}

PALETTE_RGB = {
    'palm': (0.90, 0.89, 0.85),
    'link': (0.94, 0.64, 0.29),
    'thumb': (0.50, 0.70, 0.79),
    'tip': (0.88, 0.48, 0.24),
    'tip_thumb': (0.31, 0.55, 0.66),
    'wrist_proximal': (0.16, 0.52, 0.72),
    'wrist_distal': (0.20, 0.68, 0.62),
    'bolt': (0.35, 0.37, 0.40),
    'nut': (0.78, 0.64, 0.16),
    'washer': (0.68, 0.72, 0.76),
}

_PRIVACY_RE = re.compile(r'/(?:Users|home|tmp|mnt|private/var|Volumes)/|\.cache/')


def validate_washer_spec(washer: dict, counterbore_id_mm: float = 6.20, placement: str = 'flex_head'):
    """Reject incompatible washers (e.g. DIN 125 OD 7.0 mm) or disallowed placements."""
    if placement != 'flex_head':
        raise ValueError(f'Washers are permitted under the 15 flexion socket HEADS only, got placement={placement!r}')
    if washer['od_mm'] >= counterbore_id_mm:
        raise ValueError(f"Washer OD {washer['od_mm']} mm does not fit Ø{counterbore_id_mm} mm counterbore (DIN 125 OD 7.0 won't fit)")
    if not (3.1 <= washer['id_mm'] <= 3.5):
        raise ValueError(f"Washer ID {washer['id_mm']} mm outside M3 range")
    if not (0.40 <= washer['thickness_mm'] <= 0.60):
        raise ValueError(f"Washer thickness {washer['thickness_mm']} mm outside 0.45-0.55 mm DIN 433 target")


def _is_flexion_screw(s) -> bool:
    return bool(s.joint) and not s.joint.endswith(('spread', 'opposition'))


def _hardware_note(name: str, hw_set: str) -> str:
    cfg = HARDWARE_SETS[hw_set]
    long_l, short_l = cfg['long_mm'], cfg['short_mm']
    w_txt = ' + 1x DIN 433 M3 washer under HEAD only (never under nut)' if cfg['washer'] else ''
    if name == 'palm':
        return f'5x M3x{short_l} (dorsal, along each pivot, NO washer) + 5x DIN 985 M3 (knuckle pockets) + 2x DIN 985 M3 (palmar wrist slots)'
    if name == 'true_cuff_wrist_proximal':
        return f'2x M3x{long_l} (18 mm deep from -Y wrist end, NO washer, long arm 2.5 mm hex key); optional stand only: 4x M3x12 + 4x DIN 985 M3 (not used on hand)'
    if name == 'true_cuff_wrist_distal':
        return f'clamped between palm and true_cuff_wrist_proximal by 2x M3x{long_l} wrist screws (NO washer); -X key slot is thumb side only'
    if name == 'gauge':
        return 'test-fit tool only (slots 6.6/6.8/7.0, nuts 5.6/5.7/5.8, bores 3.3/3.4/3.5; no Ø6.20 counterbore — trial DIN 433 washer drop-in on index_3_middle); not assembled into hand'
    if name.endswith('_1_knuckle') or name == 'thumb_1_base':
        return f'1x M3x{short_l} + 1x DIN 985 M3 to palm shelf (dorsal insert, NO washer); 1x M3x{long_l}{w_txt} + 1x DIN 985 M3 to next link (off-palm first)'
    if name.endswith(('_2_proximal', '_3_middle', 'thumb_2_cross', 'thumb_3_proximal')):
        return f'1x M3x{long_l}{w_txt} + 1x DIN 985 M3 per flexion hinge (off-palm first; verify nylon drag, no binding)'
    if name.startswith('passive_') and name.endswith('_tip'):
        return f'1x M3x{long_l}{w_txt} + 1x DIN 985 M3 at distal hinge; no engraved letters (identify by 1:1 outline or length)'
    return ''


def _color_for(name: str) -> tuple[float, float, float]:
    if name == 'palm':
        return PALETTE_RGB['palm']
    if name == 'true_cuff_wrist_proximal':
        return PALETTE_RGB['wrist_proximal']
    if name == 'true_cuff_wrist_distal':
        return PALETTE_RGB['wrist_distal']
    if name == 'passive_thumb_tip':
        return PALETTE_RGB['tip_thumb']
    if name.startswith('passive_'):
        return PALETTE_RGB['tip']
    if name.startswith('thumb'):
        return PALETTE_RGB['thumb']
    return PALETTE_RGB['link']


def _solid(v, f) -> mf.Manifold:
    m = mf.Manifold(mf.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))
    if m.status() != mf.Error.NoError:
        raise ValueError(str(m.status()))
    return m


def _shape_sig(sh: cq.Shape) -> dict:
    bb = sh.BoundingBox()
    c = sh.Center()
    return dict(
        volume_mm3=float(sh.Volume()),
        center=[float(c.x), float(c.y), float(c.z)],
        bbox_min=[float(bb.xmin), float(bb.ymin), float(bb.zmin)],
        bbox_max=[float(bb.xmax), float(bb.ymax), float(bb.zmax)],
    )


def _check_neutral_pose(hand_records: list[dict], P) -> dict:
    """Native program-generated neutral pose check of all 23 assembled parts."""
    F = P.frames('neutral')
    placed = {}
    all_pts = []
    for rec in hand_records:
        T = F[rec['slim_link']]
        v = rec['_v'] @ T[:3, :3].T + T[:3, 3]
        all_pts.append(v)
        m = _solid(rec['_v'], rec['_f']).transform(np.asarray(T, float)[:3])
        placed[rec['name']] = (rec['slim_link'], m)

    pts = np.vstack(all_pts)
    hits = {}
    for a, b in itertools.combinations(placed, 2):
        A = np.array(placed[a][1].bounding_box()).reshape(2, 3)
        B = np.array(placed[b][1].bounding_box()).reshape(2, 3)
        if np.linalg.norm(np.maximum(0.0, np.maximum(A[0] - B[1], B[0] - A[1]))) > 0.0:
            continue
        vol = float((placed[a][1] ^ placed[b][1]).volume())
        if vol > 1e-3:
            hits[f'{a} x {b}'] = round(vol, 3)

    mid_rec = next(r for r in hand_records if r['name'] == 'passive_middle_tip')
    T_mid = F[mid_rec['slim_link']]
    mid_pts = mid_rec['_v'] @ T_mid[:3, :3].T + T_mid[:3, 3]
    mid_tip_idx = int(np.argmax(mid_pts[:, 1]))
    mid_tip_xyz = mid_pts[mid_tip_idx]
    return dict(
        pose='neutral',
        parts_placed=len(placed),
        bbox_min_mm=np.round(pts.min(0), 2).tolist(),
        bbox_max_mm=np.round(pts.max(0), 2).tolist(),
        overall_size_mm=np.round(pts.max(0) - pts.min(0), 2).tolist(),
        middle_tip_xyz_mm=np.round(mid_tip_xyz, 2).tolist(),
        middle_tip_y_mm=round(float(mid_tip_xyz[1]), 2),
        expected_middle_y_mm=round(float(P.tips('neutral')['middle'][1]), 2),
        self_hits=hits,
    )


def _bolt_nut_washer_solids(MC, s, washer: dict | None):
    """Build bolt, nut, and optional under-head washer in s.link frame.

    Screw local +Z runs from head seat (z=0) toward tip (z=s.length).
    With an under-head washer of thickness `t`:
      - washer occupies z in [-t, 0]
      - bolt shifts by -t along local +Z: head z in [-t-3.0, -t], shank z in [-t, s.length - t]
      - nut stays fixed on NUT_SEAT: z in [s.nut, s.nut + 4.0]
    """
    t = float(washer['thickness_mm']) if washer else 0.0
    bolt_local = MC.cz(2.75, -t - 3.0, -t).fuse(MC.cz(1.5, -t, s.length - t))
    nut_local = MC.hexagon(5.5, s.nut, s.nut + 4.0).cut(MC.cz(1.55, s.nut - 1.0, s.nut + 5.0))
    washer_local = None
    if washer is not None:
        washer_local = MC.cz(washer['od_mm'] / 2.0, -t, 0.0).cut(MC.cz(washer['id_mm'] / 2.0, -t - 0.5, 0.5))
    return (
        MC.place(bolt_local, s.T),
        MC.place(nut_local, s.T),
        MC.place(washer_local, s.T) if washer_local is not None else None,
    )


def _export_and_verify_assemblies(out_dir: Path, hand_items: list[dict], P, MC, *,
                                  with_hardware: bool, hw_set: str = 'revised-18-14-washer') -> dict:
    """Export neutral 23-solid assembly.step (+ 82/67-solid hardware assembly) and re-open verify."""
    if hw_set not in HARDWARE_SETS:
        raise ValueError(f'Unknown hardware_set {hw_set!r}')
    cfg = HARDWARE_SETS[hw_set]

    names = [r['name'] for r in hand_items]
    bad_names = [n for n in names if n in FORBIDDEN_IN_ASSEMBLY or n.endswith(('_4_tip', '_4_short')) or 'drive' in n]
    if bad_names or len(names) != 23 or len(set(names)) != 23:
        raise ValueError(f'Invalid 23-part assembly inventory: count={len(names)}, forbidden={bad_names}')

    if with_hardware and cfg['washer'] is not None:
        validate_washer_spec(cfg['washer'], counterbore_id_mm=float(MC.FIT['head_bore']), placement='flex_head')

    F = P.frames('neutral')
    asm = cq.Assembly(name='hand20_passive_fit_hand_neutral_23')
    expected_sigs: list[tuple[str, dict]] = []

    for r in hand_items:
        sh_world = MC.place(r['_shape'], F[r['slim_link']])
        asm.add(sh_world, name=r['name'], color=cq.Color(*_color_for(r['name'])))
        expected_sigs.append((r['name'], _shape_sig(sh_world)))

    asm_path = out_dir / 'assembly.step'
    asm.export(str(asm_path))

    # Re-open assembly.step and verify 1-to-1 correspondence (count, volume, centroid, per-body bbox).
    back = cq.importers.importStep(str(asm_path))
    back_solids = back.solids().vals()
    back_sigs = [_shape_sig(s) for s in back_solids]

    used = set()
    matched_rows = []
    max_bbox_err = max_center_err = max_vol_rel_err = 0.0
    unmatched = []
    for name, exp in expected_sigs:
        best_i, best_score = None, float('inf')
        for i, got in enumerate(back_sigs):
            if i in used:
                continue
            c_err = float(np.linalg.norm(np.array(exp['center']) - np.array(got['center'])))
            v_err = abs(exp['volume_mm3'] - got['volume_mm3']) / max(exp['volume_mm3'], 1e-6)
            score = c_err + 100.0 * v_err
            if score < best_score:
                best_i, best_score = i, score
        if best_i is None:
            unmatched.append(name)
            continue
        used.add(best_i)
        got = back_sigs[best_i]
        b_err = float(max(
            np.abs(np.array(exp['bbox_min']) - np.array(got['bbox_min'])).max(),
            np.abs(np.array(exp['bbox_max']) - np.array(got['bbox_max'])).max(),
        ))
        c_err = float(np.linalg.norm(np.array(exp['center']) - np.array(got['center'])))
        v_rel = abs(exp['volume_mm3'] - got['volume_mm3']) / max(exp['volume_mm3'], 1e-6)
        max_bbox_err = max(max_bbox_err, b_err)
        max_center_err = max(max_center_err, c_err)
        max_vol_rel_err = max(max_vol_rel_err, v_rel)
        matched_rows.append(dict(
            name=name,
            volume_cc=round(got['volume_mm3'] / 1000.0, 3),
            bbox_min_mm=np.round(got['bbox_min'], 2).tolist(),
            bbox_max_mm=np.round(got['bbox_max'], 2).tolist(),
            center_mm=np.round(got['center'], 2).tolist(),
            bbox_err_mm=round(b_err, 4),
            center_err_mm=round(c_err, 4),
            vol_rel_err=round(v_rel, 6),
        ))

    mid_row = next(r for r in matched_rows if r['name'] == 'passive_middle_tip')
    expected_mid_y = round(float(P.tips('neutral')['middle'][1]), 2)
    step_ok = bool(
        len(back_solids) == 23
        and not unmatched
        and max_bbox_err <= 0.05
        and max_center_err <= 0.05
        and max_vol_rel_err <= 1e-3
        and abs(mid_row['bbox_max_mm'][1] - expected_mid_y) <= 0.05
    )

    out = dict(
        assembly_step=dict(
            file=asm_path.name,
            sha256=hashlib.sha256(asm_path.read_bytes()).hexdigest(),
            pose='neutral',
            frame='Slim product frame (mm, +Y distal, +Z dorsal, wrist crease Y=0)',
            expected_solids=23,
            readback_solids=len(back_solids),
            max_bbox_err_mm=round(max_bbox_err, 4),
            max_center_err_mm=round(max_center_err, 4),
            max_vol_rel_err=round(max_vol_rel_err, 6),
            middle_tip_max_y_mm=mid_row['bbox_max_mm'][1],
            expected_middle_y_mm=expected_mid_y,
            unmatched=unmatched,
            verified_ok=step_ok,
            bodies=matched_rows,
        )
    )

    if with_hardware:
        washer_spec = cfg['washer']
        hw_asm = cq.Assembly(name=f'hand20_passive_fit_hand_neutral_{hw_set.replace("-", "_")}')
        petg_solids_neutral = {}
        for r in hand_items:
            sh_w = MC.place(r['_shape'], F[r['slim_link']])
            hw_asm.add(sh_w, name=r['name'], color=cq.Color(*_color_for(r['name'])))
            petg_solids_neutral[r['name']] = _solid(r['_v'], r['_f']).transform(np.asarray(F[r['slim_link']], float)[:3])

        import export as ME
        fastener_tags: list[str] = []
        long_count = short_count = washer_count = 0
        screw_rows = []
        hw_clashes = {}
        hw_manifolds: list[tuple[str, mf.Manifold]] = []

        for s in MC.screws():
            if s.name.startswith('stand'):
                continue
            is_short = bool(s.joint) and s.joint.endswith(('spread', 'opposition'))
            s_use = replace(s, length=float(cfg['short_mm'] if is_short else cfg['long_mm']))
            if abs(s_use.length - cfg['long_mm']) < 0.1:
                long_count += 1
            elif abs(s_use.length - cfg['short_mm']) < 0.1:
                short_count += 1
            use_washer = washer_spec if (washer_spec is not None and _is_flexion_screw(s_use)) else None
            bolt, nut, washer_sh = _bolt_nut_washer_solids(MC, s_use, use_washer)
            T = F[s_use.link]

            bolt_tag = s_use.name
            nut_tag = s_use.name.replace('screw', 'nut')
            hw_asm.add(MC.place(bolt, T), name=bolt_tag, color=cq.Color(*PALETTE_RGB['bolt']))
            hw_asm.add(MC.place(nut, T), name=nut_tag, color=cq.Color(*PALETTE_RGB['nut']))
            fastener_tags.extend([bolt_tag, nut_tag])

            items_this = [(bolt_tag, bolt), (nut_tag, nut)]
            if washer_sh is not None:
                washer_tag = s_use.name.replace('screw', 'head_washer')
                hw_asm.add(MC.place(washer_sh, T), name=washer_tag, color=cq.Color(*PALETTE_RGB['washer']))
                fastener_tags.append(washer_tag)
                items_this.append((washer_tag, washer_sh))
                washer_count += 1

            for lbl, sh_loc in items_this:
                m_raw = ME.mesh(sh_loc)
                fm = _solid(m_raw.vertices, m_raw.faces).transform(np.asarray(T, float)[:3])
                hw_manifolds.append((lbl, fm))
                for pname, pm in petg_solids_neutral.items():
                    A = np.array(pm.bounding_box()).reshape(2, 3)
                    B = np.array(fm.bounding_box()).reshape(2, 3)
                    if np.linalg.norm(np.maximum(0.0, np.maximum(A[0] - B[1], B[0] - A[1]))) > 0.0:
                        continue
                    v = float((pm ^ fm).volume())
                    if v > 1e-3:
                        hw_clashes[f'{lbl} x {pname}'] = round(v, 3)

            wt = float(use_washer['thickness_mm']) if use_washer else 0.0
            eng_mm = round(s_use.length - wt - s_use.nut, 2)
            past_nut_mm = round(eng_mm - 4.0, 2)
            screw_rows.append(dict(
                name=s_use.name,
                length_mm=s_use.length,
                under_head_washer_mm=wt,
                grip_mm=round(s_use.nut, 2),
                nut_engagement_mm=eng_mm,
                past_nut_top_mm=past_nut_mm,
                worst_case_eng_mm=round(eng_mm - 0.60 - (0.05 if wt > 0 else 0.0), 2),
            ))

        # Check all fastener-vs-fastener pairs for zero nominal overlap.
        for (na, ma), (nb, mb) in itertools.combinations(hw_manifolds, 2):
            A = np.array(ma.bounding_box()).reshape(2, 3)
            B = np.array(mb.bounding_box()).reshape(2, 3)
            if np.linalg.norm(np.maximum(0.0, np.maximum(A[0] - B[1], B[0] - A[1]))) > 0.0:
                continue
            v = float((ma ^ mb).volume())
            if v > 1e-3:
                hw_clashes[f'{na} x {nb}'] = round(v, 3)

        hw_path = out_dir / 'assembly_with_hardware.step'
        hw_asm.export(str(hw_path))
        hw_back = cq.importers.importStep(str(hw_path)).solids().vals()
        expected_fasteners = cfg['expected_fastener_solids']
        expected_total = 23 + expected_fasteners
        out['assembly_with_hardware_step'] = dict(
            file=hw_path.name,
            sha256=hashlib.sha256(hw_path.read_bytes()).hexdigest(),
            hardware_set=hw_set,
            pose='neutral',
            petg_solids=23,
            fastener_solids=len(fastener_tags),
            long_screw_count=long_count,
            short_screw_count=short_count,
            washer_count=washer_count,
            expected_solids=expected_total,
            readback_solids=len(hw_back),
            neutral_clashes=hw_clashes,
            fastener_tags=fastener_tags,
            verified_ok=bool(
                len(hw_back) == expected_total
                and len(fastener_tags) == expected_fasteners
                and len(set(fastener_tags)) == expected_fasteners
                and not hw_clashes
                and long_count == 17
                and short_count == 5
                and washer_count == cfg['washer_qty']
            ),
            screws=screw_rows,
        )
    return out


def _privacy_check(out_dir: Path) -> dict:
    """Verify no local user/cache paths, .3mf, or .gcode files exist in the release output."""
    leaks = {}
    for p in sorted(out_dir.rglob('*')):
        if not p.is_file():
            continue
        if p.suffix.lower() in ('.json', '.md', '.txt', '.step', '.stp'):
            text = p.read_text(errors='ignore')
            hits = sorted(set(_PRIVACY_RE.findall(text)))
            if hits:
                leaks[str(p.relative_to(out_dir))] = hits
    forbidden_exts = [str(p.relative_to(out_dir)) for p in out_dir.rglob('*')
                      if p.is_file() and p.suffix.lower() in ('.3mf', '.gcode')]
    return dict(
        clean=bool(not leaks and not forbidden_exts),
        path_leaks=leaks,
        forbidden_files=forbidden_exts,
    )


def _write_release_readme(out_dir: Path, manifest: dict):
    assemblies = manifest['assemblies'] or {}
    lines = [(HERE / 'ASSEMBLY.md').read_text().rstrip(), '', '## Build record', '']
    for item in assemblies.values():
        lines.append(f"- `{item['file']}` reopened with {item['readback_solids']} solids.")
    check = manifest['neutral_pose_check']
    lines += [f"- Neutral middle fingertip Y is {check['middle_tip_y_mm']:.2f} mm from the product origin.",
              f"- The neutral print check found {len(check['self_hits'])} interfering pairs.",
              f"- See `manifest.json` for all part hashes and geometry registration.",
              '']
    (out_dir / 'README.md').write_text('\n'.join(lines))


@contextlib.contextmanager
def _use_live_mockup_frames(root: Path, MK):
    """Temporarily bind slim/mockup/frames.py to live slim/profile.py while preserving inputs.json archive."""
    live = json.loads(json.dumps(MK.read_slim(root)))
    old_data, old_joints, old_poses = MK.DATA, MK.JOINTS, MK.POSES
    try:
        MK.DATA = live
        MK.JOINTS = {j['name']: j for j in live['joints']}
        MK.POSES = live['poses']
        yield live
    finally:
        MK.DATA, MK.JOINTS, MK.POSES = old_data, old_joints, old_poses


def build_kit(out_dir: Path, *, export_step: bool = True, with_hardware: bool = True,
              hardware_set: str = 'revised-18-14-washer', compare_3mf_dir: Path | None = None) -> int:
    if hardware_set not in HARDWARE_SETS:
        raise ValueError(f'Unknown hardware_set {hardware_set!r}')
    _ensure_paths(HAND20)
    import cad as MC
    import export as ME
    import frames as MK
    from qualification.passive_tips import cad as PC, export as PE
    import true_cuff_cad as TC
    from slim import profile as P

    if out_dir.exists() and any(out_dir.iterdir()):
        raise ValueError('Use an empty kit directory to avoid mixing print sets or old assemblies')
    out_dir.mkdir(parents=True, exist_ok=True)
    stl_dir = out_dir / 'stl'
    step_dir = out_dir / 'step'
    gauge_dir = out_dir / 'gauge'
    stl_dir.mkdir(exist_ok=True)
    gauge_dir.mkdir(exist_ok=True)
    if export_step:
        step_dir.mkdir(exist_ok=True)

    with _use_live_mockup_frames(HAND20, MK) as live, tempfile.TemporaryDirectory(prefix='.work_', dir=out_dir) as work_dir:
        work_p = Path(work_dir)
        model = target.registration(live, MK)
        # Use the original piece makers serially. Do not build a second wrist,
        # a stand, capsule tips or shortened spares as hidden intermediates.
        mk = dict(ME._make(n, work_p) for n in (*MOCKUP_BODY_PARTS, 'gauge'))
        cross = cq.Shape.importBrep(str(work_p / 'thumb_2_cross.brep'))
        model['physical_bores'] = target.check_bores(cross, model['cmc_from_mcp'])
        tk = PE.kit(work_dir=work_p)
        tc = TC.print_parts()

        items: list[dict] = []

        def _export_one(name: str, role: str, source_mod: str, link: str,
                        raw_mesh: trimesh.Trimesh, print_mesh: trimesh.Trimesh,
                        shape_fn, down, orient_note: str):
            target_stl = (gauge_dir if role == 'gauge' else stl_dir) / f'{name}.stl'
            T = target.print_from_local(raw_mesh, down)
            if not np.allclose(raw_mesh.copy().apply_transform(T).vertices, print_mesh.vertices, atol=1.e-7, rtol=0):
                raise ValueError(f'{name} print frame does not register the local mesh')
            print_mesh.export(target_stl)
            back_stl = trimesh.load(target_stl)
            stl_ok = bool(back_stl.is_volume and back_stl.body_count == 1 and print_mesh.is_volume
                          and abs(back_stl.volume / print_mesh.volume - 1.0) < 2e-3
                          and np.allclose(np.ptp(back_stl.bounds, 0), np.ptp(print_mesh.bounds, 0), atol=0.02))

            step_sha, step_ok, cached_shape = None, None, None
            if export_step:
                target_step = (gauge_dir if role == 'gauge' else step_dir) / f'{name}.step'
                cached_shape = shape_fn()
                cq.exporters.export(cq.Workplane(obj=cached_shape), str(target_step))
                back_step = cq.importers.importStep(str(target_step)).val()
                step_ok = bool(back_step.isValid() and len(back_step.Solids()) == 1
                               and abs(back_step.Volume() / cached_shape.Volume() - 1.0) < 1e-4)
                if name == 'thumb_2_cross':
                    model['step_bores'] = target.check_bores(back_step, model['cmc_from_mcp'])
                step_sha = hashlib.sha256(target_step.read_bytes()).hexdigest()

            items.append(dict(
                name=name,
                role=role,
                source_generator=source_mod,
                slim_link=link,
                volume_cc=round(float(print_mesh.volume / 1000.0), 3),
                print_size_mm=np.round(np.ptp(print_mesh.bounds, 0), 2).tolist(),
                triangles=int(len(print_mesh.faces)),
                watertight=bool(print_mesh.is_watertight),
                stl=str(target_stl.relative_to(out_dir)),
                stl_sha256=hashlib.sha256(target_stl.read_bytes()).hexdigest(),
                stl_ok=stl_ok,
                step=str(((gauge_dir if role == 'gauge' else step_dir) / f'{name}.step').relative_to(out_dir)) if export_step else None,
                step_sha256=step_sha,
                step_ok=step_ok,
                print_from_local=T.round(12).tolist(),
                print_orientation=orient_note,
                hardware_callout=_hardware_note(name, hardware_set),
                _v=raw_mesh.vertices.copy(),
                _f=raw_mesh.faces.copy(),
                _shape=cached_shape,
            ))

        # 1. 16 active body parts from slim/mockup/export.py (bound to live Slim profile)
        for name in MOCKUP_BODY_PARTS:
            r = mk[name]
            _export_one(
                name, 'hand_23', 'slim/mockup/export.py', r['link'],
                ME.as_mesh(r), ME.print_mesh(r),
                lambda n=name: cq.Shape.importBrep(str(work_p / f'{n}.brep')), r['down'],
                'CMC ears down, 6 mm outer brim' if name == 'thumb_2_cross' else 'canonical print orientation, z_bed = 0 mm',
            )

        # 2. 5 approved swept tips from qualification/passive_tips/export.py
        for d in SWEPT_TIP_DIGITS:
            r = tk[d]
            _export_one(
                r['name'], 'hand_23', 'qualification/passive_tips/export.py', r['link'],
                PE.as_mesh(r), PE.print_mesh(r),
                lambda dd=d: PE.shape(dd, work_dir=work_p), r['down'],
                'upright (y=-6.05 on z_bed=0, tip up; 0.16 mm PETG, 6 mm brim, no supports; no engraved marks)',
            )

        # 3. 2 split wrist halves from qualification/true_cuff/true_cuff_cad.py
        for name in TRUE_CUFF_WRIST_PARTS:
            sh, down, note = tc[name]
            raw_m = PE.mesh(sh)
            pm = raw_m.copy().apply_transform(down)
            pm.apply_translation(-np.r_[pm.bounds.mean(0)[:2], pm.bounds[0, 2]])
            _export_one(
                name, 'hand_23', 'qualification/true_cuff/true_cuff_cad.py', 'palm',
                raw_m, pm,
                lambda s=sh: s, down,
                f'{note} (0.16 mm PETG, no supports; -X key slot is thumb side only)',
            )

        # 4. Separate gauge from slim/mockup/export.py
        rg = mk['gauge']
        _export_one(
            'gauge', 'gauge', 'slim/mockup/export.py', 'palm',
            ME.as_mesh(rg), ME.print_mesh(rg),
            lambda: cq.Shape.importBrep(str(work_p / 'gauge.brep')), rg['down'],
            'flat on z_bed=0 (print first with index_3_middle to dial fit.json)',
        )

        hand_items = [r for r in items if r['role'] == 'hand_23']
        gauge_items = [r for r in items if r['role'] == 'gauge']
        neutral_check = _check_neutral_pose(hand_items, P)

        assemblies = None
        if export_step:
            assemblies = _export_and_verify_assemblies(out_dir, hand_items, P, MC,
                                                       with_hardware=with_hardware, hw_set=hardware_set)

        slim_mockup_source_sha = ME.source_hash()
        passive_tips_source_sha = PC.source_hash()

    clean_parts = [{k: v for k, v in r.items() if not k.startswith('_')} for r in items]

    plates.write_plan(out_dir, out_dir / 'reslice.json')
    for filename in ('bom.csv', 'fit.json'):
        shutil.copyfile(HAND20 / 'slim' / 'mockup' / filename, out_dir / filename)
    compare_report = None
    if compare_3mf_dir is not None:
        from tools.passive_kit.compare_3mf import compare_against_plates
        compare_report = compare_against_plates(out_dir, clean_parts, compare_3mf_dir)
        (out_dir / 'compare_3mf.json').write_text(json.dumps(compare_report, indent=1) + '\n')

    cfg = HARDWARE_SETS[hardware_set]
    profile_bytes = (HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()
    manifest = dict(
        schema='hand20.passive_kit.manifest.v4',
        target=model,
        reslice_sha256=hashlib.sha256((out_dir / 'reslice.json').read_bytes()).hexdigest(),
        kit='HAND20 Slim R120 L8 right unpowered passive fit hand (23 assembled PETG parts + separate gauge)',
        profile_sha256=hashlib.sha256(profile_bytes).hexdigest(),
        skeleton_sha256=hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest(),
        generator_hashes=dict(
            slim_mockup_source_sha256=slim_mockup_source_sha,
            passive_tips_source_sha256=passive_tips_source_sha,
        ),
        counts=dict(
            active_hand_parts=len(hand_items),
            separate_gauge_parts=len(gauge_items),
            total_stl_files=len(clean_parts),
            fastener_solids=cfg['expected_fastener_solids'],
            total_assembled_solids=len(hand_items) + cfg['expected_fastener_solids'],
        ),
        hardware_bom=dict(
            hardware_set=hardware_set,
            description=cfg['label'],
            long_screw_mm=cfg['long_mm'],
            long_screw_qty=17,
            short_screw_mm=cfg['short_mm'],
            short_screw_qty=5,
            din985_m3_locknuts=22,
            din433_m3_washers=cfg['washer_qty'],
            washer_spec=cfg['washer'],
            washer_placement='one under each of the 15 flexion socket HEADS only (never under nut, none on wrist or spread)' if cfg['washer'] else 'none',
            thread_model='full-thread ISO 4762 / DIN 912 socket head cap screws + DIN 985 M3 nylocs (smooth Ø3.00 shank / Ø3.10 nut bore in STEP)',
            flex_tail_vs_petg_wall_nom_mm=cfg['flex_tail_vs_petg_mm'],
            flex_head_recess_nom_mm=cfg['flex_head_recess_mm'],
            tools=['2.5 mm hex key (long arm needed for 18 mm deep wrist screws)', 'small file'],
            sourcing_advice='Buy 1 sample set for dry-fit first, then spares; do not assume stock.',
            optional_stand_extra='4x M3x12 + 4x DIN 985 M3 (stand not exported in 23-part hand set)',
        ),
        excluded_optional=['stand', 'true_cuff_coupon_base', 'true_cuff_coupon_plug'],
        historical_baseline_excluded=[
            'trial11 one-piece wrist (replaced by true_cuff_wrist_proximal + true_cuff_wrist_distal)',
            'trial11 rounded/short capsule tips *_4_tip / *_4_short (replaced by 5 swept passive_*_tip)',
            'legacy qualification/passive_dressing offset cuff shoe (-30.70 mm offset)',
        ],
        unpowered_caveats=[
            'Cold unpowered shape/reach stand-in only; no motors, drive parts, material estimates, torque, final-fit, or physical-test claims.',
            'Trial ONE flexion joint first: loose DIN 433 washer must drop freely into Ø6.20 mm counterbore and seat flat under head (ISO 4762 da_max=3.60 mm fillet may ride up); otherwise stop, no forcing; DIN 125 OD 7.0 will not fit.',
            'Measure tails before moving: <= +0.25 mm proud on bare flex joints, MUST be flush or recessed (<= 0.00 mm) on any fabric sleeve / covered joint; if over, swap for shorter measured screw or reject. No tape substitute; no improvised trimming as default.',
            'No slicer-reviewed .3mf plates or G-code are generated here; a stiff 55 mm closed cuff ring will not pass over the 93.2 mm palm.',
        ],
        neutral_pose_check=neutral_check,
        assemblies=assemblies,
        compare_3mf_summary=compare_report['summary'] if compare_report else None,
        parts=clean_parts,
    )
    _write_release_readme(out_dir, manifest)
    (out_dir / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n')
    privacy = _privacy_check(out_dir)
    manifest['privacy_check'] = privacy
    (out_dir / 'manifest.json').write_text(json.dumps(manifest, indent=1) + '\n')

    bad = [r['name'] for r in clean_parts if not r['stl_ok'] or (export_step and not r['step_ok'])]
    if neutral_check['self_hits']:
        bad.append(f"neutral_hits={neutral_check['self_hits']}")
    if assemblies:
        if not assemblies['assembly_step']['verified_ok']:
            bad.append('assembly.step verification failed')
        if with_hardware and not assemblies['assembly_with_hardware_step']['verified_ok']:
            bad.append('assembly_with_hardware.step verification failed')
    if compare_report and not compare_report['summary']['all_matched_ok']:
        bad.append('3MF inventory or physical shape mismatch')
    if not privacy['clean']:
        bad.append(f"privacy_check={privacy}")

    print(f"passive_kit built {len(hand_items)} hand parts + {len(gauge_items)} gauge -> {out_dir} "
          f"(hw={hardware_set}, neutral middle Y={neutral_check['middle_tip_y_mm']} mm, hits={len(neutral_check['self_hits'])}, "
          f"privacy_clean={privacy['clean']})")
    if assemblies:
        a = assemblies['assembly_step']
        print(f"  assembly.step: {a['readback_solids']}/23 solids, max_bbox_err={a['max_bbox_err_mm']} mm, "
              f"mid_y={a['middle_tip_max_y_mm']} mm, ok={a['verified_ok']}")
        if with_hardware:
            h = assemblies['assembly_with_hardware_step']
            print(f"  assembly_with_hardware.step: {h['readback_solids']}/{h['expected_solids']} solids "
                  f"(23 PETG + {h['fastener_solids']} hw, {h['washer_count']} washers, clashes={len(h['neutral_clashes'])}), ok={h['verified_ok']}")
    if bad:
        print('FAILED:', bad, file=sys.stderr)
        return 1
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True, help='Output directory (outside git)')
    ap.add_argument('--no-step', action='store_true', help='Skip per-part STEP and assembly STEP export')
    ap.add_argument('--no-hardware-step', action='store_true', help='Skip assembly_with_hardware.step')
    ap.add_argument('--hardware-set', choices=tuple(HARDWARE_SETS), default='revised-18-14-washer',
                    help='Use the R120 L8 fastener set with 15 head washers and 82 named solids.')
    ap.add_argument('--compare-3mf-dir', type=Path, default=None,
                    help='Optional directory containing seven approved .3mf projects for named mesh comparison')
    args = ap.parse_args(argv)
    return build_kit(args.out.resolve(), export_step=not args.no_step,
                     with_hardware=not args.no_hardware_step,
                     hardware_set=args.hardware_set,
                     compare_3mf_dir=args.compare_3mf_dir.resolve() if args.compare_3mf_dir else None)


if __name__ == '__main__':
    raise SystemExit(main())
