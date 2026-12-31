"""Geometry-only wrist pass-over circumference & staged donning audit for de-energized powered Slim (`donning139`).

Inputs (read-only):
  - `final-seam137/out/slim/balanced/` (real 423-part rigid neutral powered assembly excl. glove & dots)
  - `hand20_seam_full_p58_data.json` from a `seam_pattern` run (actual unstretched wrist/skirt/cord lengths)
  - `hand20` source root (`slim.profile.frames` for exact de-energized folded-thumb kinematics)

Determines:
  1. Exact horizontal `Y = const` convex-hull girth profiles (full neutral hand vs palm-excluding-thumb) and
     separates the real palm+thumb bottleneck from the empty convex-hull trap of splayed fingertips.
  2. True minimax oblique pass-over circumference (`min_n max_s perim(slice(hand, n, s))`) across oblique
     plane orientations for:
       - `neutral_rigid` (de-energized hand in neutral)
       - `thumb_tucked_mild` (de-energized thumb adducted into palm within `poses62` limits)
       - `thumb_folded_deep` (de-energized thumb folded across palm within `poses62` limits)
       - `palm_no_thumb` (staged entry over 4 fingers + palm body excluding thumb)
  3. Exact required stretch % (with +0%, +1%, +2%, +3% ease/friction allowance) for glove wrist (169.6 mm),
     collar skirt (143.91 mm), and cord loop (141.1 mm), plus open-cord protocol & measured temporary
     wrist/skirt opening split length to avoid 70%+ stretch with zero loose sections once closed.

Geometry-only conservative upper bounds; no unsupported physical/fabric guarantees; zero host paths in outputs.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
from typing import Any

import numpy as np
import trimesh
from scipy.spatial import ConvexHull


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 16), b''):
            h.update(chunk)
    return h.hexdigest()


def _hull_perimeter_2d(pts2d: np.ndarray) -> float:
    if len(pts2d) < 3:
        return 0.0
    try:
        hull = ConvexHull(pts2d)
    except Exception:
        return 0.0
    v = pts2d[hull.vertices]
    diffs = np.diff(np.vstack([v, v[0]]), axis=0)
    return float(np.linalg.norm(diffs, axis=1).sum())


def _orthonormal_basis(n: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    n = n / np.linalg.norm(n)
    ref = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 0.0, 1.0])
    u = np.cross(n, ref)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    return u, v


def _slab_hull_profile(
    pts3d: np.ndarray,
    normal: np.ndarray,
    *,
    s_min: float,
    s_max: float,
    step_mm: float = 2.0,
    half_slab_mm: float = 1.8,
) -> dict[str, Any]:
    """Compute 2D convex-hull perimeter of thin slices perpendicular to `normal` across [s_min, s_max]."""
    n = normal / np.linalg.norm(normal)
    u, v = _orthonormal_basis(n)
    s_vals = pts3d @ n
    u_vals = pts3d @ u
    v_vals = pts3d @ v

    stations = np.arange(s_min, s_max + 0.5 * step_mm, step_mm)
    peak_p = 0.0
    peak_s = 0.0
    profile = []
    for s in stations:
        mask = np.abs(s_vals - s) <= half_slab_mm
        if int(mask.sum()) < 8:
            continue
        p = _hull_perimeter_2d(np.column_stack([u_vals[mask], v_vals[mask]]))
        profile.append((round(float(s), 2), round(p, 2)))
        if p > peak_p:
            peak_p = p
            peak_s = float(s)
    return {'peak_girth_mm': round(peak_p, 2), 'peak_station_mm': round(peak_s, 2), 'profile': profile}


def _load_rigid_point_clouds_by_link(balanced_dir: Path) -> tuple[dict[str, np.ndarray], int, str]:
    """Load vertices of all 423 rigid assembly parts (excluding glove & dots), grouped by kinematic link."""
    m_path = balanced_dir / 'manifest.json'
    manifest = json.loads(m_path.read_text(encoding='utf-8'))
    by_link: dict[str, list[np.ndarray]] = {}
    rigid_count = 0
    for part in manifest['parts']:
        nm = part['name']
        if nm == 'balanced_glove' or nm.startswith('balanced_dots_'):
            continue
        stl_p = balanced_dir / part['stl']
        mesh = trimesh.load_mesh(stl_p, process=False)
        verts = np.asarray(mesh.vertices, dtype=np.float64)
        # Subsample very dense meshes (>1500 verts) evenly to keep RAM/CPU light while preserving outer envelope
        if len(verts) > 1500:
            step = max(1, len(verts) // 1500)
            verts = verts[::step]
        T_w = np.asarray(part['world_from_stl'], dtype=np.float64)
        if not np.allclose(T_w, np.eye(4), atol=1e-7):
            verts = verts @ T_w[:3, :3].T + T_w[:3, 3]
        link = part.get('link') or part.get('body') or 'palm'
        by_link.setdefault(link, []).append(verts)
        rigid_count += 1
    merged = {lk: np.vstack(vs) for lk, vs in by_link.items()}
    return merged, rigid_count, _sha256_file(m_path)


def _pose_point_cloud(
    by_link: dict[str, np.ndarray],
    f0_inv: dict[str, np.ndarray],
    fp: dict[str, np.ndarray],
    *,
    exclude_links: set[str] | None = None,
) -> np.ndarray:
    """Transform rigid point clouds into pose `fp` (optionally excluding specified kinematic links)."""
    excl = exclude_links or set()
    chunks = []
    for lk, pts in by_link.items():
        if lk in excl:
            continue
        if lk in fp and lk in f0_inv:
            T = fp[lk] @ f0_inv[lk]
            if not np.allclose(T, np.eye(4), atol=1e-7):
                pts = pts @ T[:3, :3].T + T[:3, 3]
        chunks.append(pts)
    return np.vstack(chunks)


def _minimax_oblique_pass_over(
    pts_full: np.ndarray,
    *,
    s_window: tuple[float, float] = (-5.0, 92.0),
) -> dict[str, Any]:
    """Search oblique plane normals n(alpha_xy, beta_yz) to find minimum peak pass-over girth over the palm+thumb bottleneck.

    Tilts normal from +Y in XY (alpha in [-45, +45] deg, 5 deg steps) and YZ (beta in [-20, +20] deg, 5 deg steps).
    To avoid the empty convex-hull trap of splayed fingertips, only points in the palm+thumb+knuckle body
    (Y <= 95 mm, or excluding distal fingers beyond MCP) are passed in `pts_full`.
    """
    best = {'minimax_girth_mm': 999.0, 'alpha_xy_deg': 0.0, 'beta_yz_deg': 0.0, 'peak_station_mm': 0.0}
    for alpha in range(-45, 46, 5):
        ar = math.radians(alpha)
        for beta in range(-20, 21, 10):
            br = math.radians(beta)
            n = np.array([math.sin(ar) * math.cos(br), math.cos(ar) * math.cos(br), math.sin(br)], dtype=np.float64)
            s_vals = pts_full @ n
            lo = max(float(s_vals.min()) + 2.0, s_window[0])
            hi = min(float(s_vals.max()) - 2.0, s_window[1])
            res = _slab_hull_profile(pts_full, n, s_min=lo, s_max=hi, step_mm=4.0, half_slab_mm=2.2)
            if res['peak_girth_mm'] < best['minimax_girth_mm']:
                best = {
                    'minimax_girth_mm': res['peak_girth_mm'],
                    'alpha_xy_deg': float(alpha),
                    'beta_yz_deg': float(beta),
                    'peak_station_mm': res['peak_station_mm'],
                }
    # Refine around best (alpha, beta) at 2-deg / 2.0 mm step resolution
    a0, b0 = int(best['alpha_xy_deg']), int(best['beta_yz_deg'])
    for alpha in range(a0 - 4, a0 + 5, 2):
        ar = math.radians(alpha)
        for beta in range(b0 - 6, b0 + 7, 3):
            br = math.radians(beta)
            n = np.array([math.sin(ar) * math.cos(br), math.cos(ar) * math.cos(br), math.sin(br)], dtype=np.float64)
            s_vals = pts_full @ n
            lo = max(float(s_vals.min()) + 2.0, s_window[0])
            hi = min(float(s_vals.max()) - 2.0, s_window[1])
            res = _slab_hull_profile(pts_full, n, s_min=lo, s_max=hi, step_mm=2.0, half_slab_mm=1.8)
            if res['peak_girth_mm'] < best['minimax_girth_mm']:
                best = {
                    'minimax_girth_mm': res['peak_girth_mm'],
                    'alpha_xy_deg': float(alpha),
                    'beta_yz_deg': float(beta),
                    'peak_station_mm': res['peak_station_mm'],
                }
    return best


def _stretch_table(req_girth_mm: float, *, wrist_flat: float, wrist_y8: float, skirt_flat: float, cord_loop: float) -> dict[str, Any]:
    """Compute exact stretch % at +0%, +1%, +2%, +3% practical ease/friction allowance."""
    out = {}
    for pct in (0, 1, 2, 3):
        eff = req_girth_mm * (1.0 + pct / 100.0)
        out[f'allow_{pct}pct'] = {
            'effective_girth_mm': round(eff, 2),
            'glove_wrist_y0_stretch_pct': round((eff / wrist_flat - 1.0) * 100.0, 1),
            'glove_y8_stretch_pct': round((eff / wrist_y8 - 1.0) * 100.0, 1),
            'collar_skirt_stretch_pct': round((eff / skirt_flat - 1.0) * 100.0, 1),
            'closed_cord_stretch_pct': round((eff / cord_loop - 1.0) * 100.0, 1),
        }
    return out


def _split_opening_recommendation(req_girth_mm: float, *, skirt_flat: float, wrist_flat: float, target_skirt_stretch_pct: float = 40.0) -> dict[str, Any]:
    """Derive exact temporary opening split geometry (with +3% allowance) to cap skirt stretch at target_pct.

    When a tubular cuff of circumference C_0 is given a longitudinal dorsal/ulnar split of length L_split
    (opening into a V-notch of angle ~60-90 deg during donning, adding ~2 * L_split * sin(theta/2) ~ 1.0..1.4 * L_split
    of usable pass-over perimeter; conservatively assuming 1.0 * L_split effective circumferential relief for a
    narrow ~60 deg V-opening, or 1.41 * L_split for a 90 deg V-opening, OR a full-height openable collar skirt
    joining flap of +delta_C).
    """
    eff_3pct = req_girth_mm * 1.03
    max_skirt_stretched = skirt_flat * (1.0 + target_skirt_stretch_pct / 100.0)
    circumferential_deficit_mm = max(0.0, eff_3pct - max_skirt_stretched)
    # Conservative V-slit relief: 1.0 * L_split (60 deg V-open) to 1.41 * L_split (90 deg V-open)
    return {
        'target_max_skirt_stretch_pct': target_skirt_stretch_pct,
        'effective_pass_girth_plus3pct_mm': round(eff_3pct, 2),
        'skirt_capacity_at_target_mm': round(max_skirt_stretched, 2),
        'circumferential_deficit_mm': round(circumferential_deficit_mm, 2),
        'min_v_split_length_conservative_60deg_mm': round(circumferential_deficit_mm, 1),
        'min_v_split_length_90deg_open_mm': round(circumferential_deficit_mm / math.sqrt(2.0), 1),
        'glove_wrist_stretch_at_same_girth_pct': round((eff_3pct / wrist_flat - 1.0) * 100.0, 1),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description='Donning139 geometry-only wrist pass-over girth audit.')
    ap.add_argument('--balanced', required=True, type=Path, help='final-seam137/out/slim/balanced dir')
    ap.add_argument('--sew114', required=True, type=Path, help='seam_pattern output dir')
    ap.add_argument('--seam136', required=True, type=Path, help='hand20 source root')
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()

    sys.path.insert(0, str(args.seam136))
    from slim import profile as P  # noqa: E402

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    sew_data_p = args.sew114 / 'out' / 'hand20_seam_full_p58_data.json'
    sew_data = json.loads(sew_data_p.read_text(encoding='utf-8'))
    wrist_flat = float(sew_data['wrist']['flat_girth_mm']['0'])
    wrist_y8 = float(sew_data['wrist']['flat_girth_mm']['8'])
    skirt_flat = float(sew_data['skirt']['strip_mm'][0])
    cord_loop = float(sew_data['skirt']['cord_loop_mm'])

    by_link, rigid_count, manifest_sha = _load_rigid_point_clouds_by_link(args.balanced)
    f0 = P.frames({})
    f0_inv = {k: np.linalg.inv(v) for k, v in f0.items()}

    # Identify link groups
    thumb_links = {'thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip'}
    distal_finger_links = {
        f'{f}_{s}' for f in ('index', 'middle', 'ring', 'little') for s in ('mcp', 'pip', 'dip')
    }
    # Palm + thumb + knuckles (excludes splayed distal fingers that enter their stalls first!)
    # Also compute full hand (all 423 parts) for transparent comparison against empty-convex-hull traps.

    postures = {
        'neutral_rigid': {},
        'thumb_tucked_mild': {'thumb_opposition': 45.0, 'thumb_cmc': 25.0, 'thumb_mcp': 25.0, 'thumb_ip': 20.0},
        'thumb_folded_deep': {'thumb_opposition': 65.0, 'thumb_cmc': 40.0, 'thumb_mcp': 45.0, 'thumb_ip': 35.0},
    }

    results = {}
    for pname, q in postures.items():
        fp = P.frames(q)
        pts_all = _pose_point_cloud(by_link, f0_inv, fp)
        pts_body_thumb = _pose_point_cloud(by_link, f0_inv, fp, exclude_links=distal_finger_links)
        # Keep palm+knuckle+thumb bottleneck (Y <= 95 mm on rigid hand; fingers enter stalls beyond MCP)
        pts_bottleneck = pts_body_thumb[pts_body_thumb[:, 1] <= 98.0]

        y_prof_all = _slab_hull_profile(pts_all, np.array([0.0, 1.0, 0.0]), s_min=-4.0, s_max=110.0, step_mm=2.0)
        y_prof_bt = _slab_hull_profile(pts_bottleneck, np.array([0.0, 1.0, 0.0]), s_min=-4.0, s_max=96.0, step_mm=2.0)
        oblique = _minimax_oblique_pass_over(pts_bottleneck, s_window=(-4.0, 96.0))

        results[pname] = {
            'joint_angles_deg': q,
            'y_normal_full_hand_peak_mm': y_prof_all['peak_girth_mm'],
            'y_normal_full_hand_peak_y_mm': y_prof_all['peak_station_mm'],
            'y_normal_palm_plus_thumb_peak_mm': y_prof_bt['peak_girth_mm'],
            'y_normal_palm_plus_thumb_peak_y_mm': y_prof_bt['peak_station_mm'],
            'oblique_minimax_pass_over': oblique,
            'stretch_at_y_normal_palm_thumb': _stretch_table(
                y_prof_bt['peak_girth_mm'], wrist_flat=wrist_flat, wrist_y8=wrist_y8, skirt_flat=skirt_flat, cord_loop=cord_loop
            ),
            'stretch_at_oblique_minimax': _stretch_table(
                oblique['minimax_girth_mm'], wrist_flat=wrist_flat, wrist_y8=wrist_y8, skirt_flat=skirt_flat, cord_loop=cord_loop
            ),
            'split_opening_for_40pct_skirt_at_oblique': _split_opening_recommendation(
                oblique['minimax_girth_mm'], skirt_flat=skirt_flat, wrist_flat=wrist_flat, target_skirt_stretch_pct=40.0
            ),
        }

    # Also measure palm + 4 fingers WITHOUT thumb (verifying the ~217.5 mm staged-palm-only girth)
    pts_no_thumb = _pose_point_cloud(by_link, f0_inv, f0, exclude_links=thumb_links | distal_finger_links)
    y_no_thumb = _slab_hull_profile(pts_no_thumb, np.array([0.0, 1.0, 0.0]), s_min=-4.0, s_max=96.0, step_mm=2.0)
    oblique_no_thumb = _minimax_oblique_pass_over(pts_no_thumb, s_window=(-4.0, 96.0))
    palm_no_thumb_res = {
        'y_normal_peak_mm': y_no_thumb['peak_girth_mm'],
        'y_normal_peak_y_mm': y_no_thumb['peak_station_mm'],
        'oblique_minimax_pass_over': oblique_no_thumb,
        'stretch_at_y_normal': _stretch_table(
            y_no_thumb['peak_girth_mm'], wrist_flat=wrist_flat, wrist_y8=wrist_y8, skirt_flat=skirt_flat, cord_loop=cord_loop
        ),
        'stretch_at_oblique_minimax': _stretch_table(
            oblique_no_thumb['minimax_girth_mm'], wrist_flat=wrist_flat, wrist_y8=wrist_y8, skirt_flat=skirt_flat, cord_loop=cord_loop
        ),
    }

    # Measure individual thumb-only max girth (for staged thumb-stall entry)
    pts_thumb_only = np.vstack([by_link[lk] for lk in thumb_links if lk in by_link])
    # Thumb axis approx from thumb_opposition to thumb_ip
    t_ax = f0['thumb_ip'][:3, 3] - f0['thumb_opposition'][:3, 3]
    t_ax /= np.linalg.norm(t_ax)
    s_t = pts_thumb_only @ t_ax
    thumb_prof = _slab_hull_profile(pts_thumb_only, t_ax, s_min=float(s_t.min()) + 2.0, s_max=float(s_t.max()) - 2.0, step_mm=2.0)

    report = {
        'schema': 'hand20.donning139_wrist_passover.v1',
        'scope': 'Geometry-only conservative pass-over circumference bounds on the real 423-part de-energized powered Slim assembly (final-seam137/out/slim/balanced, excl. glove & dots) vs sew114 wrist/skirt/cord. No unsupported fabric/strength/physical guarantees; zero host paths.',
        'inputs_sha256': {
            'final_seam137_manifest_json': manifest_sha,
            'sew114_data_json': _sha256_file(sew_data_p),
        },
        'rigid_assembly_parts_included': rigid_count,
        'sew114_unstretched_mm': {
            'glove_wrist_y0': wrist_flat,
            'glove_y8_bond_line': wrist_y8,
            'inner_collar_skirt': skirt_flat,
            'cord_loop_closed': cord_loop,
            'sew114_claimed_must_pass': float(sew_data['wrist']['must_pass_mm']),
        },
        'postures': results,
        'palm_excluding_thumb_staged': palm_no_thumb_res,
        'thumb_only_max_girth_mm': thumb_prof['peak_girth_mm'],
        'limitations_and_failure_gates': [
            'Geometry-only convex-hull slice upper bounds; does not model fabric biaxial modulus, seam-thread breaking elongation, friction drag over PETG/nail/plate edges, or snagging.',
            'Closed 141.1 mm elastic cord must NOT be left threaded during donning (54-85% stretch); open-cord (unthread before donning, re-thread after wrist is seated) is mandatory.',
            'Staged donning (entering fingertips into finger stalls first, then oblique pass over folded/adducted thumb + palm) avoids the empty convex-hull trap of splayed fingertips.',
            'Failure gate: physical stretch-coupon test of chosen 4-way knit + sewn seam + bonded skirt strip MUST demonstrate undamaged recovery past the effective pass-over stretch (+3% allowance) before any glove donning on hardware.',
        ],
    }

    rep_p = out_dir / 'donning139_report.json'
    rep_p.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(f'Wrote {rep_p} (rigid parts={rigid_count})')
    print(f'sew114 flat: wrist_y0={wrist_flat} mm, y8={wrist_y8} mm, skirt={skirt_flat} mm, cord={cord_loop} mm')
    print(f"palm_excluding_thumb: Y-norm={palm_no_thumb_res['y_normal_peak_mm']} mm (@Y={palm_no_thumb_res['y_normal_peak_y_mm']}), "
          f"oblique={palm_no_thumb_res['oblique_minimax_pass_over']['minimax_girth_mm']} mm "
          f"(skirt@+3%: {palm_no_thumb_res['stretch_at_oblique_minimax']['allow_3pct']['collar_skirt_stretch_pct']}%)")
    for pname, r in results.items():
        ob = r['oblique_minimax_pass_over']
        s0 = r['stretch_at_oblique_minimax']['allow_0pct']
        s3 = r['stretch_at_oblique_minimax']['allow_3pct']
        sp = r['split_opening_for_40pct_skirt_at_oblique']
        print(f"  {pname:18s}: Y_full={r['y_normal_full_hand_peak_mm']:6.2f} | Y_palm+th={r['y_normal_palm_plus_thumb_peak_mm']:6.2f} | "
              f"oblique={ob['minimax_girth_mm']:6.2f} (a={ob['alpha_xy_deg']:+.0f}d,b={ob['beta_yz_deg']:+.0f}d) | "
              f"glove(0/+3%)={s0['glove_wrist_y0_stretch_pct']}/{s3['glove_wrist_y0_stretch_pct']}% | "
              f"skirt(0/+3%)={s0['collar_skirt_stretch_pct']}/{s3['collar_skirt_stretch_pct']}% | "
              f"split_for_40%_skirt={sp['min_v_split_length_conservative_60deg_mm']}mm (90d:{sp['min_v_split_length_90deg_open_mm']}mm)")


if __name__ == '__main__':
    main()
