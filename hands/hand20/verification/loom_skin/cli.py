#!/usr/bin/env python3
"""Standalone portable CLI for loom-to-skin swept-solid clearance & deformation audit.

Zero edits to hand20 production sources; zero host paths written to out/.
"""
from __future__ import annotations

import os
for _var in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_var, '1')

import argparse
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np

# Allow running both as `python -m verification.loom_skin.cli` and as direct script
_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR.parent.parent) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR.parent.parent))

from verification.loom_skin.skin_topology import SkinTopology
from verification.loom_skin.swept_solid import evaluate_crossing_against_skin, WIRE_OD_MM, WIRE_R_MM
from verification.loom_skin.source_lookup import audit_cover_adaptation

MOVING_15 = [
    ('thumb_opposition', 'loom_thumb_cmc'),
    ('thumb_cmc', 'loom_thumb_mcp'),
    ('thumb_mcp', 'loom_thumb_ip'),
    ('index_spread', 'loom_index_mcp'),
    ('index_mcp', 'loom_index_pip'),
    ('index_pip', 'loom_index_dip'),
    ('middle_spread', 'loom_middle_mcp'),
    ('middle_mcp', 'loom_middle_pip'),
    ('middle_pip', 'loom_middle_dip'),
    ('ring_spread', 'loom_ring_mcp'),
    ('ring_mcp', 'loom_ring_pip'),
    ('ring_pip', 'loom_ring_dip'),
    ('little_spread', 'loom_little_mcp'),
    ('little_mcp', 'loom_little_pip'),
    ('little_pip', 'loom_little_dip'),
]


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(65536), b''):
            h.update(chunk)
    return h.hexdigest()


def load_world_wires_and_pose(wiring_dir: Path, hand20_dir: Path, pose_name: str) -> tuple[dict[str, np.ndarray], dict[str, float]]:
    """Load posed 3D world wire centerlines using hand20 slim.wiring.shapes with custom shapes.npz."""
    if str(hand20_dir) not in sys.path:
        sys.path.insert(0, str(hand20_dir))
    from slim.profile import pose as get_pose
    from slim.wiring import shapes as S

    raw = dict(np.load(wiring_dir / 'shapes.npz'))
    table = {k: np.asarray(v, float) for k, v in raw.items() if k != 'stamp'}
    orig_data_fn = S._data
    try:
        S._data = lambda: table
        wires = S.world(pose_name)
    finally:
        S._data = orig_data_fn
    q = {k: round(float(v), 4) for k, v in get_pose(pose_name).items()}
    return wires, q


def load_summary_metadata(wiring_dir: Path) -> dict | None:
    p = wiring_dir / 'summary.json'
    if not p.exists():
        return None
    data = json.loads(p.read_text(encoding='utf-8'))
    crossings = {}
    for k, v in data.get('crossings', {}).items():
        crossings[k] = {
            'solver_min_radius_mm': v.get('min_radius'),
            'solver_residual': v.get('residual'),
            'solver_wire_gap_mm': v.get('wire_gap'),
            'solver_obstacle_gap_mm': v.get('obstacle_gap'),
            'solver_outward_x_mm': v.get('outward_x'),
            'solver_length_error_mm': v.get('length_error'),
        }
    return {
        'stamp': data.get('stamp'),
        'summary_sha256': sha256_file(p),
        'wire_od_mm': data.get('wire_od'),
        'pitch_mm': data.get('pitch'),
        'crossings': crossings,
    }


def _classify_engineering_severity(rec: dict) -> str:
    """Distinguish clear, tolerable soft preload, significant soft tenting, and impossible rigid/breakthrough."""
    st = rec['status']
    relief = rec['swept_solid']['smallest_extra_relief_mm']
    if st == 'CLEAR_IN_CAVITY':
        return 'CLEAR'
    if st == 'TANGENT_OR_GRAZE':
        return 'TOLERABLE_SOFT_PRELOAD_GRAZE'
    if st == 'EMERGED_EXTERIOR':
        return 'BREAKTHROUGH_EMERGED_EXTERIOR'
    if st == 'CENTERLINE_IN_WALL':
        return 'WALL_PENETRATION_CONFLICT'
    if relief <= 0.315:
        return 'SOFT_PRELOAD_JACKET_INDENT'
    return 'HEAVY_WALL_INDENT_CONFLICT'


def render_handoff_md(report: dict) -> str:
    lines = [
        '# Loom-to-Skin Swept-Solid Clearance & Deformation Audit (`coverfit159`)',
        '',
        '## 1. Measurement Definition & Disambiguation',
        f'- **Swept Moving Solid:** Real closed watertight circular tube (`{WIRE_OD_MM} mm` OD, `r = {WIRE_R_MM} mm`, 12-gon Bishop frame) swept along all 15 moving crossings (`60` wires) at `neutral` and `hero`, tested via exact FCL mesh-to-mesh collision plus `0.35 mm` axial × 19-pt disk volume quadrature + 12-pt outer jacket ring.',
        '- **Exact 4-Way Hollow-Skin Disambiguation (Never Conflates Exterior vs Cavity):** Each watertight hollow skin STL is split above its open wrist cuff rim (`y > y_min + 4.0 mm`) via `scipy.sparse.csgraph.connected_components` into `OUTER` and `INNER` shells. Every point is classified as:',
        '  - `IN_CAVITY` (clear inside hand cavity; positive signed clearance to `INNER` wall)',
        '  - `IN_WALL` (inside solid silicone/knit wall; negative signed distance `-d_inner`)',
        '  - `EXTERIOR` (completely emerged outside `OUTER` skin into free air; negative signed distance `-d_inner` AND explicit `max_exterior_excursion_mm > 0`)',
        '  - `OPEN_END_RIM` (open wrist cuff rim, explicitly allowed)',
        '- **Separate Centerline Estimate:** Reported alongside swept-solid metrics for transparency.',
        '- **No Certification Claimed:** Phantom solver planes, knit textile, and silicone rubber do **not** provide certified mechanical wire retention; no artificial threshold relaxations are applied.',
        '',
        '## 2. Exported Skin & Source Lookup Evidence',
        '',
        '### Exported Skins',
        '| Cover / Pose | Faces (Outer / Inner / Rim) | Watertight | STL SHA256 (prefix) |',
        '|---|---:|:---:|---|',
    ]
    for k, meta in report['skins'].items():
        lines.append(
            f"| `{k}` | `{meta['faces']}` (`{meta['outer_faces']}` / `{meta['inner_faces']}` / `{meta['rim_faces']}`) "
            f"| `{meta['watertight']}` | `{meta['sha256'][:16]}` |"
        )

    adapt = report['cover_adaptation_source_lookup']
    lines += [
        '',
        '### Source Lookup: Pearl Autoadaptation vs Seam Static RIG Boxes',
        f"- **Method:** {adapt['method']}",
        f"- **Pearl (`slim/organic.py`, sha256 `{adapt['pearl_organic']['sha256'][:16]}`):** `auto_adapts_to_shapes_npz = {adapt['pearl_organic']['auto_adapts_to_shapes_npz']}` — {adapt['pearl_organic']['behavior_summary']}",
        f"- **Seam (`slim/balanced.py`, sha256 `{adapt['seam_balanced']['sha256'][:16]}`):** `auto_adapts_to_shapes_npz = {adapt['seam_balanced']['auto_adapts_to_shapes_npz']}` — {adapt['seam_balanced']['behavior_summary']}",
        f"- **Electronics Bridge (`slim/electronics.py`, sha256 `{adapt['electronics_bridge']['sha256'][:16]}`):** `reads_wiring_or_electronics = {adapt['electronics_bridge']['reads_wiring_or_electronics']}`",
        '',
        '## 3. Wiring Cases Evaluated',
        '',
        '| Case | Available | `shapes.npz` SHA256 (prefix) | Distinct from `stored`? | Notes |',
        '|---|:---:|---|:---:|---|',
    ]
    for cname, cdata in report['cases'].items():
        if not cdata.get('available'):
            lines.append(f"| `{cname}` | `False` | `-` | `-` | {cdata.get('reason', 'missing')} |")
        else:
            distinct = not cdata.get('identical_to_stored_sha256', False)
            note = 'Baseline stored table' if cname == 'stored' else (
                'SOLVED candidate distinct from stored' if distinct
                else 'STAGED COPY identical to stored SHA256 (solver run not yet written)'
            )
            lines.append(
                f"| `{cname}` | `True` | `{cdata['shapes_npz_sha256'][:16]}` | `{distinct}` | {note} |"
            )

    for cname, cdata in report['cases'].items():
        if not cdata.get('available') or (cname != 'stored' and cdata.get('identical_to_stored_sha256')):
            continue
        lines += [
            '',
            f"## 4. Swept-Solid Results — Case `{cname}` (`shapes.npz` `{cdata['shapes_npz_sha256'][:16]}`)",
            '',
            '| Crossing | Pose | Cover | Status | Swept `d_j` (mm) | Relief Needed (mm) | Wall Vol (`mm³`) | Ext Vol (`mm³`) | Contact Len (mm) | Centerline Est (mm) | Min `R_c / R_in` (mm) | Engineering Note |',
            '|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|',
        ]
        for pose_name in ('neutral', 'hero'):
            pdata = cdata['poses'][pose_name]
            for crossing, _ in MOVING_15:
                crec = pdata['crossings'][crossing]
                for cover_key, cover_lbl in (('vs_pearl_organic', 'Pearl'), ('vs_seam_balanced', 'Seam')):
                    m = crec[cover_key]
                    sw = m['swept_solid']
                    cl = m['centerline_estimate']
                    eng = _classify_engineering_severity(m)
                    lines.append(
                        f"| `{crossing}` | `{pose_name}` | `{cover_lbl}` | `{m['status']}` "
                        f"| `{sw['min_jacket_clearance_mm']:+.3f}` | `{sw['smallest_extra_relief_mm']:.3f}` "
                        f"| `{sw['total_wall_intersection_vol_mm3']:.4f}` | `{sw['total_exterior_emerged_vol_mm3']:.4f}` "
                        f"| `{sw['total_contact_arc_length_mm']:.2f}` | `{cl['min_signed_cavity_mm']:+.3f}` "
                        f"| `{m['min_centerline_bend_R_mm']:.2f}/{m['min_inner_bend_R_mm']:.2f}` | `{eng}` |"
                    )

        # Engineering summary of smallest extra relief needed across neutral & hero
        lines += [
            '',
            f"### Engineering Relief Summary (`{cname}`) — Smallest Extra Relief for Zero Physical Jacket Intersection",
            '',
            '| Crossing | Pearl Max Relief (mm) | Seam Max Relief (mm) | Pearl Peak Wall Vol (`mm³`) | Seam Peak Wall Vol (`mm³`) | Emerged Exterior? | Assessment |',
            '|---|---:|---:|---:|---:|:---:|---|',
        ]
        for crossing, _ in MOVING_15:
            p_rels = [cdata['poses'][p]['crossings'][crossing]['vs_pearl_organic']['swept_solid']['smallest_extra_relief_mm'] for p in ('neutral', 'hero')]
            s_rels = [cdata['poses'][p]['crossings'][crossing]['vs_seam_balanced']['swept_solid']['smallest_extra_relief_mm'] for p in ('neutral', 'hero')]
            p_vols = [cdata['poses'][p]['crossings'][crossing]['vs_pearl_organic']['swept_solid']['total_wall_intersection_vol_mm3'] for p in ('neutral', 'hero')]
            s_vols = [cdata['poses'][p]['crossings'][crossing]['vs_seam_balanced']['swept_solid']['total_wall_intersection_vol_mm3'] for p in ('neutral', 'hero')]
            emerged = any(
                cdata['poses'][p]['crossings'][crossing][ck]['status'] == 'EMERGED_EXTERIOR'
                for p in ('neutral', 'hero') for ck in ('vs_pearl_organic', 'vs_seam_balanced')
            )
            cl_in_wall = any(
                cdata['poses'][p]['crossings'][crossing][ck]['status'] == 'CENTERLINE_IN_WALL'
                for p in ('neutral', 'hero') for ck in ('vs_pearl_organic', 'vs_seam_balanced')
            )
            max_r = max(max(p_rels), max(s_rels))
            if emerged:
                assess = 'IMPOSSIBLE / BREAKTHROUGH: wire emerges outside cover; requires physical retainer or routing change'
            elif cl_in_wall:
                assess = 'WALL PENETRATION CONFLICT: centerline enters solid wall; requires relief or physical retainer'
            elif max_r == 0.0:
                assess = 'CLEAR: 0.000 mm extra relief needed'
            elif max_r <= 0.315:
                assess = f'TOLERABLE SOFT PRELOAD: jacket grazes/indents inner wall by <= {max_r:.3f} mm (0 centerline penetration); {max_r:.3f} mm relief gives zero contact'
            else:
                assess = f'HEAVY INDENT ({max_r:.3f} mm): exceeds wire radius; requires local relief or retainer'
            lines.append(
                f"| `{crossing}` | `{max(p_rels):.3f}` | `{max(s_rels):.3f}` | `{max(p_vols):.4f}` | `{max(s_vols):.4f}` | `{emerged}` | {assess} |"
            )

    lines += [
        '',
        '## 5. Reproducible Canonical Rerun Command',
        '',
        '```bash',
        'CUDA_VISIBLE_DEVICES= nice -n 15 taskset -c 1 timeout 300 <venv_python> -B \\',
        '  coverfit159/hand20/verification/loom_skin/cli.py \\',
        '  --hand20-dir snapshots/base158/hand20 \\',
        '  --pearl-out final-pearl141/out \\',
        '  --seam-out final-seam137/out \\',
        '  --wiring-case stored=snapshots/base158/hand20/slim/wiring \\',
        '  --wiring-case confined=rod158/confined/hand20/slim/wiring \\',
        '  --wiring-case free=rod158/free/hand20/slim/wiring \\',
        '  --out-dir coverfit159/out',
        '```',
        '',
    ]
    return '\n'.join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description='Swept-solid loom-to-skin clearance & deformation verifier')
    ap.add_argument('--hand20-dir', required=True, type=Path)
    ap.add_argument('--pearl-out', required=True, type=Path)
    ap.add_argument('--seam-out', required=True, type=Path)
    ap.add_argument('--wiring-case', action='append', required=True, help='label=/path/to/slim/wiring')
    ap.add_argument('--out-dir', required=True, type=Path)
    ap.add_argument('--step-mm', type=float, default=0.35)
    o = ap.parse_args(argv)

    t0 = time.time()
    o.out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Source lookup for Pearl vs Seam adaptation on active hand20 tree
    adapt_audit = audit_cover_adaptation(o.hand20_dir)

    # 2. Load all 4 exported watertight skins & build exact inner/outer/rim topology
    skins: dict[tuple[str, str], SkinTopology] = {}
    skins_meta: dict[str, dict] = {}
    for cover, base, fname in (
        ('pearl_organic', o.pearl_out, 'organic_skin.stl'),
        ('seam_balanced', o.seam_out, 'balanced_glove.stl'),
    ):
        for pose_name, sub in (('neutral', 'slim'), ('hero', 'hero')):
            vdir = 'organic' if cover == 'pearl_organic' else 'balanced'
            p = base / sub / vdir / 'reference' / fname
            topo = SkinTopology.from_stl(p)
            skins[(cover, pose_name)] = topo
            key = f'{cover}/{pose_name}'
            skins_meta[key] = {
                'filename': fname,
                'sha256': sha256_file(p),
                'faces': int(len(topo.mesh.faces)),
                'outer_faces': topo.outer_face_count,
                'inner_faces': topo.inner_face_count,
                'rim_faces': topo.rim_face_count,
                'outer_area_mm2': round(topo.outer_area_mm2, 1),
                'inner_area_mm2': round(topo.inner_area_mm2, 1),
                'watertight': bool(topo.mesh.is_watertight),
                'rim_cut_y_mm': round(topo.rim_cut, 2),
            }
            print(
                f'Loaded {key}: faces={len(topo.mesh.faces)} '
                f'(outer={topo.outer_face_count}, inner={topo.inner_face_count}, rim={topo.rim_face_count})',
                flush=True,
            )

    # 3. Evaluate wiring cases (deduplicating identical shapes.npz SHA256 against stored)
    cases_out: dict[str, dict] = {}
    stored_sha: str | None = None
    for spec in o.wiring_case:
        label, wdir_s = spec.split('=', 1)
        wdir = Path(wdir_s)
        shapes_p = wdir / 'shapes.npz'
        if not shapes_p.exists():
            cases_out[label] = {'available': False, 'reason': 'shapes.npz not present on disk'}
            print(f'[CASE {label}] NOT AVAILABLE (shapes.npz missing)', flush=True)
            continue

        cur_sha = sha256_file(shapes_p)
        if label == 'stored':
            stored_sha = cur_sha

        summary_meta = load_summary_metadata(wdir)
        if label != 'stored' and stored_sha is not None and cur_sha == stored_sha:
            cases_out[label] = {
                'available': True,
                'shapes_npz_sha256': cur_sha,
                'identical_to_stored_sha256': True,
                'summary_metadata': summary_meta,
                'reason': 'Candidate shapes.npz is byte-identical to stored baseline (solver output not yet written); skipped duplicate evaluation.',
            }
            print(f'[CASE {label}] SKIPPED (byte-identical to stored sha256={cur_sha[:16]})', flush=True)
            continue

        c_res = {
            'available': True,
            'shapes_npz_sha256': cur_sha,
            'identical_to_stored_sha256': False,
            'summary_metadata': summary_meta,
            'poses': {},
        }
        for pose_name in ('neutral', 'hero'):
            lines, q_pose = load_world_wires_and_pose(wdir, o.hand20_dir, pose_name)
            pose_res = {
                'pose_angles_deg': q_pose,
                'crossings': {},
            }
            worst_p = [999.0, '']
            worst_s = [999.0, '']
            for crossing, loom_nm in MOVING_15:
                w4 = lines[loom_nm]
                res_p = evaluate_crossing_against_skin(w4, skins[('pearl_organic', pose_name)], step_mm=o.step_mm)
                res_s = evaluate_crossing_against_skin(w4, skins[('seam_balanced', pose_name)], step_mm=o.step_mm)
                dp = res_p['swept_solid']['min_jacket_clearance_mm']
                ds = res_s['swept_solid']['min_jacket_clearance_mm']
                if dp < worst_p[0]:
                    worst_p = [dp, crossing]
                if ds < worst_s[0]:
                    worst_s = [ds, crossing]
                pose_res['crossings'][crossing] = {
                    'loom_name': loom_nm,
                    'vs_pearl_organic': res_p,
                    'vs_seam_balanced': res_s,
                }
            pose_res['worst_pearl_jacket_mm'] = worst_p
            pose_res['worst_seam_jacket_mm'] = worst_s
            c_res['poses'][pose_name] = pose_res
            print(
                f'[CASE {label} | {pose_name:7s}] worst Pearl={worst_p} | worst Seam={worst_s}',
                flush=True,
            )
        cases_out[label] = c_res

    report = {
        'schema': 'hand20.coverfit159.v1',
        'wire_od_mm': WIRE_OD_MM,
        'wire_radius_mm': WIRE_R_MM,
        'step_mm': o.step_mm,
        'no_certification_notice': (
            'Geometric clearance and swept-solid overlap report only. '
            'Phantom solver planes, knit textile, and silicone rubber do not provide certified wire retention.'
        ),
        'cover_adaptation_source_lookup': adapt_audit,
        'skins': skins_meta,
        'cases': cases_out,
        'elapsed_s': round(time.time() - t0, 2),
    }

    report_p = o.out_dir / 'coverfit159_report.json'
    handoff_p = o.out_dir / 'COVERFIT159_HANDOFF.md'
    sums_p = o.out_dir / 'SHA256SUMS'

    report_p.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    handoff_p.write_text(render_handoff_md(report) + '\n', encoding='utf-8')
    sums_p.write_text(
        f"{sha256_file(report_p)}  {report_p.name}\n"
        f"{sha256_file(handoff_p)}  {handoff_p.name}\n",
        encoding='utf-8',
    )
    print(f'Wrote {report_p.name}, {handoff_p.name}, {sums_p.name} ({report["elapsed_s"]}s)', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
