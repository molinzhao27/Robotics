"""Standalone corrected bare-412 unpowered donning proof (`donning180`, v3).

Evaluates the bare-412 unpowered Slim mechanism (`precore177/out/slim/mechanism` + `base179` kinematics)
with strict separation of:
  (a) Skirt hem / beside-the-cuts zone: `C(y) + 2 * 2 * (y_stop - guard - y) * sin(V/2)`
      at each height `y` in `[y_hem, y_stop - guard]` — NEVER adding circumferences from different heights.
  (b) Upper intact closed tube above the cuts (`y = y_stop`): `C_intact(y_stop)` — opening V wider
      NEVER reduces `stretch_above_intact_pct`.
  (c) Mid-palm / four-finger upper tube constriction (independent of wrist cuts).

Explicitly documents:
  - Exact wire / loom / tap STL SHA-256 digests (`slim.electronics.build`) and delta vs prior `donning177`.
  - Different air / loop / stretch assumptions (exact triangle-plane slice vs ±1.8 mm vertex-slab hull,
    +3% clearance margin, 300 mm relaxed string-test trial, 350 mm straight-thumb check, Seam `×0.945`
    flat knit vs Pearl cast skin `results.json` and `revised_wrist.json`).
  - Zero moving gears / zero forcing assumed, unpowered backdrive torque uncertainty, and alternative
    unpowered staged assembly paths.

Geometry-only necessary (not sufficient) bounds; no hardcoded approvals; zero host paths in outputs.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np
import trimesh
from scipy.spatial import ConvexHull

LOOPS_MM = {
    'relaxed_bare_412_cad': 284.49,
    'relaxed_plus_3pct': 293.02,
    'target_string_test': 300.0,
    'straight_bare_412_cad': 337.49,
    'straight_plus_3pct': 347.61,
    'secondary_check': 350.0,
}


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 16), b''):
            h.update(chunk)
    return h.hexdigest()


def _hull_perim_2d(pts2d: np.ndarray) -> float:
    if len(pts2d) < 3:
        return 0.0
    try:
        h = ConvexHull(pts2d)
    except Exception:
        return 0.0
    v = pts2d[h.vertices]
    return float(np.linalg.norm(np.diff(np.vstack([v, v[0]]), axis=0), axis=1).sum())


def _orthonormal_basis(n: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    n = n / np.linalg.norm(n)
    ref = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 0.0, 1.0])
    u = np.cross(n, ref)
    u /= np.linalg.norm(u)
    return u, np.cross(n, u)


def _untruncated_sweep(pts3d: np.ndarray, normal: np.ndarray, *, step_mm: float = 3.0, half_slab_mm: float = 2.0) -> dict[str, Any]:
    n = normal / np.linalg.norm(normal)
    u, v = _orthonormal_basis(n)
    s_vals = pts3d @ n
    u_vals = pts3d @ u
    v_vals = pts3d @ v

    s_lo = float(s_vals.min()) + 1.0
    s_hi = float(s_vals.max()) - 1.0
    peak_p, peak_s = 0.0, 0.0
    for s in np.arange(s_lo, s_hi + 0.5 * step_mm, step_mm):
        m = np.abs(s_vals - s) <= half_slab_mm
        if int(m.sum()) < 8:
            continue
        p = _hull_perim_2d(np.column_stack([u_vals[m], v_vals[m]]))
        if p > peak_p:
            peak_p, peak_s = p, float(s)
    return {'peak_girth_mm': round(peak_p, 2), 'peak_s_mm': round(peak_s, 2), 's_range_mm': [round(s_lo, 2), round(s_hi, 2)]}


def _exact_y_plane_sweep(
    meshes_by_link: dict[str, list[tuple[np.ndarray, np.ndarray]]],
    f0_inv: dict[str, np.ndarray],
    fp: dict[str, np.ndarray],
    *,
    step_mm: float = 2.0,
    exclude: set[str] | None = None,
) -> dict[str, Any]:
    """Exact triangle-plane intersection hull along Y-normal (no finite slab thickness)."""
    excl = exclude or set()
    # Transform all triangles once for this pose and cache Y-bounds per mesh
    posed_tris: list[tuple[float, float, np.ndarray]] = []
    y_min_all, y_max_all = 1e9, -1e9
    for lk, mlist in meshes_by_link.items():
        if lk in excl:
            continue
        T = (fp[lk] @ f0_inv[lk]) if (lk in fp and lk in f0_inv) else np.eye(4)
        is_id = np.allclose(T, np.eye(4), atol=1e-7)
        R, t = T[:3, :3].T, T[:3, 3]
        for verts, faces in mlist:
            v = verts if is_id else (verts @ R + t)
            ylo, yhi = float(v[:, 1].min()), float(v[:, 1].max())
            y_min_all = min(y_min_all, ylo)
            y_max_all = max(y_max_all, yhi)
            posed_tris.append((ylo, yhi, v[faces]))

    peak_p, peak_y = 0.0, 0.0
    s_lo, s_hi = y_min_all + 1.0, y_max_all - 1.0
    for y in np.arange(s_lo, s_hi + 0.5 * step_mm, step_mm):
        pts_xz = []
        for ylo, yhi, tris in posed_tris:
            if y < ylo or y > yhi:
                continue
            d = tris[:, :, 1] - y
            # Triangles straddling plane y
            mask = (d.min(axis=1) <= 0.0) & (d.max(axis=1) >= 0.0)
            if not np.any(mask):
                continue
            st = tris[mask]
            sd = d[mask]
            # Edge intersections for 3 edges: (0,1), (1,2), (2,0)
            for i, j in ((0, 1), (1, 2), (2, 0)):
                di, dj = sd[:, i], sd[:, j]
                cross = (di * dj) <= 0.0
                if not np.any(cross):
                    continue
                di_c, dj_c = di[cross], dj[cross]
                denom = di_c - dj_c
                good = np.abs(denom) > 1e-12
                if not np.any(good):
                    continue
                tt = (di_c[good] / denom[good])[:, None]
                pi = st[cross][good, i, :][:, [0, 2]]
                pj = st[cross][good, j, :][:, [0, 2]]
                pts_xz.append(pi + tt * (pj - pi))
        if not pts_xz:
            continue
        all_pts = np.vstack(pts_xz)
        if len(all_pts) >= 3:
            p = _hull_perim_2d(all_pts)
            if p > peak_p:
                peak_p, peak_y = p, float(y)
    return {'peak_girth_mm': round(peak_p, 2), 'peak_y_mm': round(peak_y, 2), 'y_range_mm': [round(s_lo, 2), round(s_hi, 2)]}


def _untruncated_oblique_minimax(pts3d: np.ndarray) -> dict[str, Any]:
    best = {'minimax_girth_mm': 999.0, 'alpha_xy_deg': 0.0, 'beta_yz_deg': 0.0, 'peak_s_mm': 0.0, 's_range_mm': [0.0, 0.0]}
    for alpha in range(-50, 51, 5):
        ar = math.radians(alpha)
        for beta in range(-25, 26, 10):
            br = math.radians(beta)
            n = np.array([math.sin(ar) * math.cos(br), math.cos(ar) * math.cos(br), math.sin(br)], dtype=np.float64)
            res = _untruncated_sweep(pts3d, n, step_mm=6.0, half_slab_mm=2.5)
            if res['peak_girth_mm'] < best['minimax_girth_mm']:
                best = {'minimax_girth_mm': res['peak_girth_mm'], 'alpha_xy_deg': float(alpha), 'beta_yz_deg': float(beta), 'peak_s_mm': res['peak_s_mm'], 's_range_mm': res['s_range_mm']}
    a0, b0 = int(best['alpha_xy_deg']), int(best['beta_yz_deg'])
    for alpha in range(a0 - 4, a0 + 5, 2):
        ar = math.radians(alpha)
        for beta in range(b0 - 6, b0 + 7, 3):
            br = math.radians(beta)
            n = np.array([math.sin(ar) * math.cos(br), math.cos(ar) * math.cos(br), math.sin(br)], dtype=np.float64)
            res = _untruncated_sweep(pts3d, n, step_mm=2.0, half_slab_mm=1.8)
            if res['peak_girth_mm'] < best['minimax_girth_mm']:
                best = {'minimax_girth_mm': res['peak_girth_mm'], 'alpha_xy_deg': float(alpha), 'beta_yz_deg': float(beta), 'peak_s_mm': res['peak_s_mm'], 's_range_mm': res['s_range_mm']}
    return best


def v_gap(cut_len_mm: float, v_angle_deg: float) -> float:
    """Gap opened by one cut of length `cut_len_mm` at full V-angle `v_angle_deg`."""
    return float(2.0 * cut_len_mm * math.sin(math.radians(v_angle_deg) / 2.0))


def evaluate_separated_two_cuts(
    y_profile_mm: dict[int, float],
    *,
    y_hem: int,
    y_stop: int,
    guard_mm: float,
    loops_mm: dict[str, float],
    angles_deg: tuple[float, ...] = (60.0, 70.0, 90.0, 120.0, 180.0),
) -> dict[str, Any]:
    """Strictly separate skirt-hem/beside-cuts loop from upper intact closed girth above cuts (NEVER mixes heights).

    At each height `y` in `[y_hem, y_stop - guard_mm]`, the available unstretched loop is:
        C(y) + 2 * v_gap(y_stop - guard_mm - y, V)
    Above the cuts (`y = y_stop`), the intact closed circumference is `C(y_stop)` alone; opening V wider
    NEVER reduces `stretch_above_intact_pct`.
    """
    if y_hem not in y_profile_mm or y_stop not in y_profile_mm:
        raise ValueError(f'Missing profile heights y_hem={y_hem} or y_stop={y_stop}')
    c_hem = float(y_profile_mm[y_hem])
    c_intact_above = float(y_profile_mm[y_stop])
    top_eff = y_stop - guard_mm
    if top_eff <= y_hem:
        raise ValueError(f'Invalid cut top_eff={top_eff} <= y_hem={y_hem}')

    ys = [y for y in sorted(y_profile_mm.keys()) if y_hem <= y <= top_eff]
    if not ys:
        raise ValueError('No profile heights between y_hem and top_eff')

    hem_cut_len = top_eff - y_hem
    hem_loop_by_v = {f'{int(v)}': round(c_hem + 2.0 * v_gap(hem_cut_len, v), 2) for v in angles_deg}

    loop_rows = {}
    for lname, L in loops_mm.items():
        stretch_above = max(0.0, L / c_intact_above - 1.0)
        by_v = {}
        for v in angles_deg:
            worst_beside = -1e9
            worst_y = y_hem
            for y in ys:
                c_y = float(y_profile_mm[y])
                l_rem = max(0.0, top_eff - y)
                avail_gap = 2.0 * v_gap(l_rem, v)
                st_y = (L - avail_gap) / c_y - 1.0
                if st_y > worst_beside:
                    worst_beside = st_y
                    worst_y = y
            gov = max(0.0, stretch_above, worst_beside)
            where = 'above_cuts_intact' if stretch_above >= worst_beside else f'beside_cuts_Y{worst_y}'
            by_v[f'{int(v)}'] = {'stretch_pct': round(100.0 * gov, 1), 'governing': where}
        loop_rows[lname] = {
            'loop_mm': L,
            'stretch_above_intact_pct': round(100.0 * stretch_above, 1),
            'by_v_deg': by_v,
        }

    return {
        'y_hem_mm': y_hem,
        'y_stop_mm': y_stop,
        'guard_per_side_mm': guard_mm,
        'effective_cut_length_per_side_mm': round(hem_cut_len, 1),
        'hem_circumference_mm': round(c_hem, 2),
        'intact_above_cuts_circumference_mm': round(c_intact_above, 2),
        'hem_unstretched_loop_by_v_mm': hem_loop_by_v,
        'loops': loop_rows,
    }


def _load_bare_412(
    mech_dir: Path,
    seam_skin_stl: Path | None = None,
) -> tuple[dict[str, np.ndarray], dict[str, list[tuple[np.ndarray, np.ndarray]]], np.ndarray | None, dict[str, Any], dict[str, Any]]:
    m_path = mech_dir / 'manifest.json'
    manifest = json.loads(m_path.read_text(encoding='utf-8'))
    parts = manifest['parts']
    names = [p['name'] for p in parts]
    assert len(names) == len(set(names)), 'Duplicate part names in manifest!'

    by_link_pts: dict[str, list[np.ndarray]] = {}
    by_link_meshes: dict[str, list[tuple[np.ndarray, np.ndarray]]] = {}
    bare_parts = []
    excluded_seam = []
    glove_verts = None
    wire_digests: dict[str, str] = {}
    tap_digests: dict[str, str] = {}

    for part in parts:
        nm = part['name']
        bdr = part.get('builder', '')
        stl_path = mech_dir / part['stl']
        mesh = trimesh.load_mesh(stl_path, process=False)
        verts = np.asarray(mesh.vertices, dtype=np.float64)
        faces = np.asarray(mesh.faces, dtype=np.int64)
        T_w = np.asarray(part['world_from_stl'], dtype=np.float64)
        if not np.allclose(T_w, np.eye(4), atol=1e-7):
            verts = verts @ T_w[:3, :3].T + T_w[:3, 3]

        if bdr == 'slim.balanced.build':
            excluded_seam.append(nm)
            if nm == 'balanced_glove':
                glove_verts = verts
            continue

        if bdr == 'slim.electronics.build':
            sha = part.get('stl_sha256') or _sha256_file(stl_path)
            if any(k in nm.lower() for k in ('loom', 'wire', 'cable', 'harness')):
                wire_digests[nm] = sha
            elif nm.lower().startswith('tap_'):
                tap_digests[nm] = sha

        link = part.get('link') or part.get('body') or 'palm'
        by_link_meshes.setdefault(link, []).append((verts, faces))
        pts_ds = verts[::max(1, len(verts) // 600)] if len(verts) > 600 else verts
        by_link_pts.setdefault(link, []).append(pts_ds)
        bare_parts.append(part)

    seam_skin_sha = None
    if glove_verts is None and seam_skin_stl is not None and seam_skin_stl.is_file():
        sm = trimesh.load_mesh(seam_skin_stl, process=False)
        glove_verts = np.asarray(sm.vertices, dtype=np.float64)
        seam_skin_sha = _sha256_file(seam_skin_stl)

    # Compute canonical digest over sorted wire/loom + tap entries
    wire_bundle_hash = hashlib.sha256(
        json.dumps({'looms': dict(sorted(wire_digests.items())), 'taps': dict(sorted(tap_digests.items()))}, sort_keys=True).encode('utf-8')
    ).hexdigest()

    prov = {
        'manifest_sha256': _sha256_file(m_path),
        'skeleton_sha256': manifest.get('skeleton_sha256'),
        'variant': manifest.get('variant'),
        'profile': manifest.get('profile'),
        'manifest_total_entries': len(parts),
        'unique_names': len(set(names)),
        'duplicate_names': 0,
        'bare_mechanism_entries': len(bare_parts),
        'bare_by_builder': dict(sorted(Counter(p.get('builder') for p in bare_parts).items())),
        'excluded_seam_balanced_entries': len(excluded_seam),
        'seam_skin_stl_sha256': seam_skin_sha,
    }
    wire_info = {
        'loom_part_count': len(wire_digests),
        'tap_part_count': len(tap_digests),
        'wire_and_tap_bundle_sha256': wire_bundle_hash,
        'loom_stl_sha256': dict(sorted(wire_digests.items())),
        'tap_stl_sha256': dict(sorted(tap_digests.items())),
    }
    return {lk: np.vstack(vs) for lk, vs in by_link_pts.items()}, by_link_meshes, glove_verts, prov, wire_info


def _pose_cloud(by_link: dict[str, np.ndarray], f0_inv: dict[str, np.ndarray], fp: dict[str, np.ndarray], exclude: set[str] | None = None) -> np.ndarray:
    excl = exclude or set()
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


def _extract_pearl_table(pr: dict[str, Any], rel_path: str, sha: str) -> dict[str, Any]:
    rows = {}
    for row in pr['measure']['two_cuts']:
        key = f"Y{int(row['top_y'][0])}_Y{int(row['top_y'][1])}"
        rows[key] = {
            'top_y_mm': row['top_y'],
            'cut_mm': row['cut_mm'],
            'uncut_above_mm': row['uncut_above_mm'],
            'stretch_for_284_49_above_pct': row['loops']['relaxed hand, as measured in CAD']['stretch_above_pct'],
            'stretch_for_300_above_pct': row['loops']['TARGET, string test']['stretch_above_pct'],
            'stretch_for_300_by_v_pct': {k: v['pct'] for k, v in row['loops']['TARGET, string test']['by_v'].items()},
            'stretch_for_350_above_pct': row['loops']['secondary check']['stretch_above_pct'],
            'stretch_for_350_by_v_pct': {k: v['pct'] for k, v in row['loops']['secondary check']['by_v'].items()},
        }
    out: dict[str, Any] = {
        'source_rel': rel_path,
        'source_sha256': sha,
        'two_cuts': rows,
    }
    if 'room' in pr and 'mechanism_parts' in pr['room']:
        out['pearl_bare_mechanism_parts'] = pr['room']['mechanism_parts']
    if 'closed_palm' in pr.get('measure', {}):
        out['pearl_bare_rest_exact_slice_mm'] = pr['measure']['closed_palm'].get('whole_hand_rest_mm')
    if 'skin' in pr:
        out['skin_sha256'] = pr['skin'].get('sha256')
    return out


def run_study(
    mech_dir: Path,
    hand20_dir: Path,
    seam_skin_stl: Path | None = None,
    sew_data_path: Path | None = None,
    prior_report_path: Path | None = None,
) -> dict[str, Any]:
    sys.path.insert(0, str(hand20_dir))
    from slim import profile as P  # noqa: E402

    ease_c = 0.945
    sew_sha = None
    if sew_data_path is not None and sew_data_path.is_file():
        sd = json.loads(sew_data_path.read_text(encoding='utf-8'))
        ease_c = float(sd.get('ease_circumferential', 0.945))
        sew_sha = _sha256_file(sew_data_path)

    elec_py = hand20_dir / 'slim' / 'electronics.py'
    elec_py_sha = _sha256_file(elec_py) if elec_py.is_file() else None

    by_link_pts, by_link_meshes, glove_verts, prov, wire_info = _load_bare_412(mech_dir, seam_skin_stl)
    f0 = P.frames({})
    f0_inv = {k: np.linalg.inv(v) for k, v in f0.items()}
    distal_fingers = {f'{f}_{s}' for f in ('index', 'middle', 'ring', 'little') for s in ('mcp', 'pip', 'dip')}
    non_four_fingers = set(by_link_pts.keys()) - distal_fingers

    sweep_results = {}
    for pname, q in (('neutral', {}), ('rest', dict(P.pose('rest')))):
        fp = P.frames(q)
        pts_whole = _pose_cloud(by_link_pts, f0_inv, fp)
        pts_cond = _pose_cloud(by_link_pts, f0_inv, fp, exclude=distal_fingers)
        pts_4f = _pose_cloud(by_link_pts, f0_inv, fp, exclude=non_four_fingers)
        y_whole_slab = _untruncated_sweep(pts_whole, np.array([0.0, 1.0, 0.0]), step_mm=2.0, half_slab_mm=1.8)
        y_whole_exact = _exact_y_plane_sweep(by_link_meshes, f0_inv, fp, step_mm=2.0)
        ob_whole = _untruncated_oblique_minimax(pts_whole)
        y_cond = _untruncated_sweep(pts_cond, np.array([0.0, 1.0, 0.0]), step_mm=2.0, half_slab_mm=1.8)
        ob_cond = _untruncated_oblique_minimax(pts_cond)
        y_4f = _untruncated_sweep(pts_4f, np.array([0.0, 1.0, 0.0]), step_mm=2.0, half_slab_mm=1.8)
        ob_4f = _untruncated_oblique_minimax(pts_4f)
        sweep_results[pname] = {
            'pose_name': pname,
            'whole_bare_412_y_normal_slab': y_whole_slab,
            'whole_bare_412_y_normal_exact_plane': y_whole_exact,
            'slab_minus_exact_mm': round(y_whole_slab['peak_girth_mm'] - y_whole_exact['peak_girth_mm'], 2),
            'whole_bare_412_oblique_minimax': ob_whole,
            'conditional_fingers_in_stalls_y_normal': y_cond,
            'conditional_fingers_in_stalls_oblique_minimax': ob_cond,
            'four_fingers_only_y_normal': y_4f,
            'four_fingers_only_oblique_minimax': ob_4f,
            'whole_y_normal_slab_plus3pct_mm': round(y_whole_slab['peak_girth_mm'] * 1.03, 2),
            'whole_y_normal_exact_plus3pct_mm': round(y_whole_exact['peak_girth_mm'] * 1.03, 2),
        }

    # Measure FULL intact Seam skin profile (`balanced_glove.stl` WITHOUT clipping thumb gusset!) x ease_c
    seam_flat_profile: dict[int, float] = {}
    if glove_verts is not None:
        for y in range(-20, 56, 1):
            pts = glove_verts[np.abs(glove_verts[:, 1] - y) <= 1.2][:, [0, 2]]
            if len(pts) >= 8:
                seam_flat_profile[y] = round(_hull_perim_2d(pts) * ease_c, 2)

    seam_two_cuts = (
        {
            f'Y{y_stop}': evaluate_separated_two_cuts(
                seam_flat_profile, y_hem=-20, y_stop=y_stop, guard_mm=2.5, loops_mm=LOOPS_MM
            )
            for y_stop in (28, 40, 45)
        }
        if seam_flat_profile
        else None
    )

    # Cross-check against Pearl (`results.json` and `revised_wrist.json`) in base179
    pearl_checks: dict[str, Any] = {}
    for key, fname in (('p58_results', 'results.json'), ('revised_wrist_82afe60d', 'revised_wrist.json')):
        pp = hand20_dir / 'engineering' / 'pearl_opening' / 'data' / fname
        if pp.is_file():
            pearl_checks[key] = _extract_pearl_table(
                json.loads(pp.read_text(encoding='utf-8')),
                f'engineering/pearl_opening/data/{fname}',
                _sha256_file(pp),
            )

    # Optional cross-check vs prior donning177 report (zero host paths stored)
    prior_delta = None
    if prior_report_path is not None and prior_report_path.is_file():
        pr = json.loads(prior_report_path.read_text(encoding='utf-8'))
        prior_rest = pr['bare_412_untruncated_sweeps']['rest']['whole_bare_412_y_normal']['peak_girth_mm']
        prior_neut = pr['bare_412_untruncated_sweeps']['neutral']['whole_bare_412_y_normal']['peak_girth_mm']
        prior_delta = {
            'prior_schema': pr.get('schema'),
            'prior_report_sha256': _sha256_file(prior_report_path),
            'prior_manifest_sha256': pr.get('inputs', {}).get('manifest_sha256'),
            'rest_y_slab_delta_mm': round(sweep_results['rest']['whole_bare_412_y_normal_slab']['peak_girth_mm'] - prior_rest, 2),
            'neutral_y_slab_delta_mm': round(sweep_results['neutral']['whole_bare_412_y_normal_slab']['peak_girth_mm'] - prior_neut, 2),
        }

    return {
        'schema': 'hand20.bare_donning.v3',
        'scope': (
            'Standalone corrected bare-412 unpowered donning proof on precore177/out/slim/mechanism + base179. '
            'Keeps skirt hem / beside-cuts opening strictly distinct from upper intact girth above cuts; '
            'documents air/loop/stretch assumptions, 300 mm relaxed trial, 350 mm straight check, '
            'exact wire digests, no-forcing/backdrive uncertainty, and alternative unpowered staged assembly. '
            'Geometry-only necessary (not sufficient) bounds; no approvals; zero host paths.'
        ),
        'inputs': {
            'mechanism_manifest_sha256': prov['manifest_sha256'],
            'skeleton_sha256': prov['skeleton_sha256'],
            'slim_electronics_py_sha256': elec_py_sha,
            'seam_skin_stl_sha256': prov['seam_skin_stl_sha256'],
            'sew_data_sha256': sew_sha,
            'ease_circumferential': ease_c,
        },
        'provenance': prov,
        'wire_digests': wire_info,
        'prior_donning177_crosscheck': prior_delta,
        'bare_412_untruncated_sweeps': sweep_results,
        'assumptions_matrix': {
            'air_and_slice_methods': {
                'exact_triangle_plane_slice': 'Zero-thickness Y-normal plane cut through all 412 STL triangles; matches engineering/pearl_opening methodology (~280.1 mm rest).',
                'vertex_slab_hull_pm1p8mm': '±1.8 mm finite Y-slab convex hull (~284.5 mm rest); conservative upper bound (+4.4 mm vs exact slice) capturing local non-planar tilt.',
                'plus_3pct_air_clearance': 'Adds 3% geometric clearance margin (293.0 mm relaxed / 347.6 mm straight) for non-zero liner/seam thickness and air gap.',
                'string_test_300mm_relaxed': 'Primary unpowered relaxed-hand opening target (300.0 mm loop); leaves ~15.5-19.9 mm margin above bare CAD rest.',
                'straight_thumb_350mm_check': 'Secondary unpowered worst-case check (350.0 mm loop) if thumb is straight out (neutral ~337.5 mm) and cannot be moved in.',
            },
            'loop_geometry_assumptions': {
                'convex_hull_taut_loop': 'Taut string / sleeve follows convex hull perimeter; concave palm/web pockets do not shorten required circumference.',
                'whole_hand_vs_fingers_in_stalls': 'Whole-hand sweep assumes fingers & thumb pass together; conditional fingers-in-stalls (~254 mm) assumes four fingers are already seated in stalls before wrist passes thumb.',
                'second_upper_constriction_midpalm': 'Between thumb web and finger webs (~Y60), skin is an uncut closed tube (Pearl 222.6 mm); no wrist cut opens it. Four fingers must enter nearly straight.',
            },
            'stretch_model_assumptions': {
                'uniaxial_perimeter_ratio': 'stretch = max(0, L_target / C_avail - 1) evaluated independently at every height y beside cuts and at intact y_stop above cuts; NEVER mixes circumferences from different heights.',
                'seam_flat_knit': 'balanced_glove.stl full intact cross-section x 0.945 circumferential ease, 2.5 mm/side bar-tack guard; ignores biaxial Poisson contraction, stitch lock-up, and fabric friction. Seam rev 3 internal screen is 15%.',
                'pearl_cast_skin': 'Cast elastomer with 5 mm stress-relief hole and 0.35 mm glued flap; ignores tear-fatigue life, adhesive peel, and casting shrinkage scatter.',
            },
        },
        'seam_separated_two_cuts': seam_two_cuts,
        'pearl_opening_cross_check': pearl_checks,
        'unpowered_backdrive_and_staged_assembly': {
            'no_moving_gears_or_forcing': (
                'Zero gear motion or joint forcing is assumed. Per base179 STATUS.md, Mosrac J1506 real backdrive '
                'torque, friction, and bearing tilt capacity are UNMEASURED (hardware hold).'
            ),
            'backdrive_uncertainty_risk': (
                'If unpowered actuator/gear backdrive torque prevents gently placing the thumb into the relaxed rest '
                'pose (~284.5 mm), the hand stays near straight-thumb neutral (~337.5 mm / 350 mm trial), where BOTH '
                'Seam (30.0-34.1% above cuts; 45.2-53.4% at 90d V) and Pearl (26.3% above cuts; 36.2% at 90d V at Y40) '
                'fail the unpowered donning stretch screen.'
            ),
            'alternative_unpowered_staged_assembly': [
                'Gate 1 (String Trial First): Tie a 300 mm string loop and pass it over the unpowered hand without forcing any joint. If the thumb cannot reach rest by itself/gently without gear forcing, STOP.',
                'Option A (Pre-Coupling Staged Donning): Seat the glove over the finger/palm/thumb skeleton BEFORE locking high-friction drive couplers or while thumb CMC/MCP are mechanically uncoupled in rest pose.',
                'Option B (Modular Sub-Assembly Order): Defer final collar (`balanced_cuff`), cord threading, and wrist cover closure until after the sleeve is seated; never pull a closed collar ring over the palm.',
                'Option C (Full-Length Split / Two-Piece Cover): If unpowered backdrive proves non-backdrivable on bench motor intake, a closed intact tube above Y40/Y45 cannot clear a straight thumb; use a split/wrap cover or Plate-style removable shells instead of forcing a sleeve.',
            ],
        },
        'reconciliation_notes': {
            'donning159_formula_bug_fixed': 'donning159 added hem V-gap to girth at top of cut (mixing two heights), overstating Y40 60d as 339.6 mm unstretched. v2/v3 strictly separate beside-cuts C(y) + 2*gap(y_stop-g-y, V) from intact C(y_stop) above cuts.',
            'base179_caveats': 'base179 notes electronics not renewed and motion inventory not repinned; 30 loom/tap STLs changed between final-seam137 and precore177.',
            'necessary_not_sufficient': 'Planar cross-section / loop perimeter is a necessary geometric condition, NOT sufficient to guarantee physical donning (ignores friction, snagging on screws/wires, dead-hand motor backdrive torque, and biaxial material tear). No approvals granted.',
        },
    }


def main() -> None:
    ap = argparse.ArgumentParser(description='Standalone bare-412 unpowered donning proof (donning180, v3).')
    ap.add_argument('--mechanism', required=True, type=Path, help='Bare-412 mechanism export dir (e.g. precore177/out/slim/mechanism)')
    ap.add_argument('--hand20', required=True, type=Path, help='hand20 source dir (e.g. snapshots/base179/hand20)')
    ap.add_argument('--seam-skin', type=Path, default=None, help='Optional balanced_glove.stl for Seam separated two-cuts')
    ap.add_argument('--sew-data', type=Path, default=None, help='Optional sew_data.json for circumferential ease')
    ap.add_argument('--prior-report', type=Path, default=None, help='Optional prior donning177_report.json for delta cross-check')
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    rep = run_study(args.mechanism, args.hand20, args.seam_skin, args.sew_data, args.prior_report)
    out_p = out_dir / 'donning180_report.json'
    out_p.write_text(json.dumps(rep, indent=2) + '\n', encoding='utf-8')
    print(f"Wrote {out_p} (bare={rep['provenance']['bare_mechanism_entries']}, looms={rep['wire_digests']['loom_part_count']}, taps={rep['wire_digests']['tap_part_count']})")
    for pn in ('neutral', 'rest'):
        r = rep['bare_412_untruncated_sweeps'][pn]
        print(
            f"  bare-412 {pn:8s}: slab_Y={r['whole_bare_412_y_normal_slab']['peak_girth_mm']:6.2f} | "
            f"exact_Y={r['whole_bare_412_y_normal_exact_plane']['peak_girth_mm']:6.2f} (diff={r['slab_minus_exact_mm']:+.2f}) | "
            f"ob={r['whole_bare_412_oblique_minimax']['minimax_girth_mm']:6.2f} | "
            f"cond_ff(ob={r['conditional_fingers_in_stalls_oblique_minimax']['minimax_girth_mm']:6.2f}) | "
            f"4f(Y={r['four_fingers_only_y_normal']['peak_girth_mm']:6.2f}, ob={r['four_fingers_only_oblique_minimax']['minimax_girth_mm']:6.2f})"
        )
    if rep['prior_donning177_crosscheck']:
        d = rep['prior_donning177_crosscheck']
        print(f"  vs donning177 delta: rest={d['rest_y_slab_delta_mm']:+.2f} mm, neutral={d['neutral_y_slab_delta_mm']:+.2f} mm")
    if rep['seam_separated_two_cuts']:
        print('\n=== SEAM SEPARATED TWO-CUTS (FULL INTACT SKIN x 0.945, NEVER MIXING HEIGHTS) ===')
        for k, row in rep['seam_separated_two_cuts'].items():
            l284 = row['loops']['relaxed_bare_412_cad']
            l300 = row['loops']['target_string_test']
            l350 = row['loops']['secondary_check']
            print(
                f"  Seam {k}: hem={row['hem_circumference_mm']}mm, intact_above={row['intact_above_cuts_circumference_mm']}mm, "
                f"hem_60d={row['hem_unstretched_loop_by_v_mm']['60']}mm, hem_90d={row['hem_unstretched_loop_by_v_mm']['90']}mm | "
                f"300mm(above/60d/90d)={l300['stretch_above_intact_pct']}/{l300['by_v_deg']['60']['stretch_pct']}/{l300['by_v_deg']['90']['stretch_pct']}% | "
                f"284.5(90d)={l284['by_v_deg']['90']['stretch_pct']}% | 350(above/90d)={l350['stretch_above_intact_pct']}/{l350['by_v_deg']['90']['stretch_pct']}%"
            )
    for pkey, pdata in rep['pearl_opening_cross_check'].items():
        print(f"\n=== PEARL CROSS-CHECK ({pkey}) ===")
        for k, row in pdata['two_cuts'].items():
            print(
                f"  Pearl {k:7s}: uncut_above={row['uncut_above_mm']}mm | "
                f"300mm(above/60d/90d)={row['stretch_for_300_above_pct']}/{row['stretch_for_300_by_v_pct']['60']}/{row['stretch_for_300_by_v_pct']['90']}% | "
                f"350(above/90d)={row['stretch_for_350_above_pct']}/{row['stretch_for_350_by_v_pct']['90']}%"
            )


if __name__ == '__main__':
    main()
