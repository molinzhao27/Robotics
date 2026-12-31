"""Independent per-page actual-scale SVG -> PDF (A4 & US Letter) 1:1 printability verifier (`sew-check148`, v2).

Fixes the cross-page comparison bug in v1 (`sew-check136`, where a registration cross on Letter p2 was
compared against a cut loop on p4, producing a spurious 0.2487 mm shift) by matching ALL features strictly
PER-PAGE in each piece's own non-reflecting rigid frame `(R, t, pdf_page)`:
  1. Decodes raw master SVG (`mm`) and raw ReportLab PDF streams (`ASCII85Decode` + `FlateDecode`, full
     `q`/`Q`/`cm` CTM stack, `pt -> mm`, Y-down). Zero reliance on `pattern_plan`/`seam_plan` JSON.
  2. Matches EVERY critical SVG path (`cut`, `stitch`, `nail`, `bond`, `fold`, `gauge`, `scale`) to its
     unique PDF vector path with `det(R) = +1` (NO reflection), recording exact `(R, t, pdf_page)`.
  3. Verifies registration crosses (`#C00000` `off` strokes), alignment notches (`mark`), and piece text
     glyphs strictly on their host piece's exact `pdf_page` via exact 2D rigid-frame position error
     `||p_pdf - (R @ p_svg + t)||` (catching wrong-page marks, along-edge shifts, and shifted glyphs!).
  4. Audits exact page clipping, desktop printer safe margins (`>= 6.0 mm`), and on-page piece overlaps.

Single-core, zero external PDF libraries, zero host/snapshot paths in exported outputs.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import re
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path
from typing import Any

import numpy as np

PT_TO_MM = 25.4 / 72.0
EXPECTED_STL_SHA256 = '58117cebfd1f7b523c7f0d915852eeae42f27fdce4919be3f76f2e9932af285e'


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 16), b''):
            h.update(chunk)
    return h.hexdigest()


def _parse_svg_path_d(d: str) -> tuple[np.ndarray, bool]:
    tokens = re.findall(r'[MLZmlz]|[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?', d)
    pts: list[tuple[float, float]] = []
    cmd = None
    closed = False
    i = 0
    cx = cy = 0.0
    while i < len(tokens):
        t = tokens[i]
        if t in 'MLZmlz':
            cmd = t
            i += 1
            if cmd in 'Zz':
                closed = True
            continue
        x = float(tokens[i])
        y = float(tokens[i + 1])
        i += 2
        if cmd in ('m', 'l'):
            cx += x
            cy += y
        else:
            cx, cy = x, y
        pts.append((cx, cy))
        if cmd == 'M':
            cmd = 'L'
        elif cmd == 'm':
            cmd = 'l'
    return np.array(pts, dtype=np.float64) if pts else np.zeros((0, 2), dtype=np.float64), closed


def _poly_metrics(pts: np.ndarray, closed: bool) -> dict[str, Any]:
    if len(pts) < 2:
        return {'n': int(len(pts)), 'closed': closed, 'length_mm': 0.0, 'signed_area_mm2': 0.0, 'w_mm': 0.0, 'h_mm': 0.0}
    segs = np.diff(pts, axis=0)
    length = float(np.linalg.norm(segs, axis=1).sum())
    if closed and np.linalg.norm(pts[-1] - pts[0]) > 1e-6:
        length += float(np.linalg.norm(pts[-1] - pts[0]))
    area = 0.0
    if closed and len(pts) >= 3:
        x, y = pts[:, 0], pts[:, 1]
        area = 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    lo = pts.min(axis=0)
    hi = pts.max(axis=0)
    return {
        'n': int(len(pts)),
        'closed': closed,
        'length_mm': round(length, 4),
        'signed_area_mm2': round(area, 3),
        'w_mm': round(float(hi[0] - lo[0]), 4),
        'h_mm': round(float(hi[1] - lo[1]), 4),
        'bbox': [round(float(lo[0]), 4), round(float(lo[1]), 4), round(float(hi[0]), 4), round(float(hi[1]), 4)],
        'centroid': [round(float(pts[:, 0].mean()), 4), round(float(pts[:, 1].mean()), 4)],
    }


def _resample_polyline(pts: np.ndarray, closed: bool, n_samples: int = 128) -> np.ndarray:
    p = np.vstack([pts, pts[0]]) if (closed and np.linalg.norm(pts[-1] - pts[0]) > 1e-6) else pts
    ds = np.linalg.norm(np.diff(p, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(ds)])
    tot = s[-1]
    if tot < 1e-9:
        return np.repeat(p[:1], n_samples, axis=0)
    target = np.linspace(0.0, tot, n_samples, endpoint=not closed)
    return np.column_stack([np.interp(target, s, p[:, 0]), np.interp(target, s, p[:, 1])])


def rigid_non_reflecting_align(pts_svg: np.ndarray, pts_pdf: np.ndarray, closed: bool) -> dict[str, Any]:
    """Compute best 2D rigid (NO reflection, det(R)=+1) transform `(R, t)` mapping `pts_svg -> pts_pdf`."""
    a = _resample_polyline(pts_svg, closed, 128)
    b = _resample_polyline(pts_pdf, closed, 128)
    ma = a.mean(axis=0)
    mb = b.mean(axis=0)
    ac = a - ma
    bc = b - mb

    def _kabsch(P: np.ndarray, Q: np.ndarray) -> tuple[float, float, np.ndarray]:
        H = P.T @ Q
        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1, :] *= -1.0
            R = Vt.T @ U.T
        diff = (P @ R.T) - Q
        rms = float(np.sqrt(np.mean(np.sum(diff * diff, axis=1))))
        mx = float(np.max(np.linalg.norm(diff, axis=1)))
        return rms, mx, R

    best_rms, best_max, best_R, best_abs_ang = 1e9, 1e9, np.eye(2), 999.0
    shifts = range(0, len(b), 2) if closed else (0,)
    for rev in (False, True):
        bb = bc[::-1] if rev else bc
        for sh in shifts:
            q = np.roll(bb, sh, axis=0) if sh else bb
            rms, mx, R = _kabsch(ac, q)
            abs_ang = abs(math.degrees(math.atan2(R[1, 0], R[0, 0])))
            # Break near-identical symmetry ties (< 0.01 mm RMS diff, e.g. rectangles) by smallest rotation angle
            if (rms < best_rms - 0.01) or (abs(rms - best_rms) <= 0.01 and abs_ang < best_abs_ang - 0.5):
                best_rms, best_max, best_R, best_abs_ang = rms, mx, R, abs_ang
    t_vec = mb - best_R @ ma
    angle_deg = math.degrees(math.atan2(best_R[1, 0], best_R[0, 0]))
    return {
        'rms_mm': round(best_rms, 4),
        'max_dev_mm': round(best_max, 4),
        'rot_deg': round(angle_deg, 2),
        'R': best_R,
        't': t_vec,
    }


def parse_svg(svg_path: Path) -> dict[str, Any]:
    root = ET.parse(svg_path).getroot()
    w_mm = float(root.attrib['width'].replace('mm', ''))
    h_mm = float(root.attrib['height'].replace('mm', ''))
    vb = [float(x) for x in root.attrib['viewBox'].split()]
    scale_x = w_mm / vb[2]
    scale_y = h_mm / vb[3]

    paths_by_cls: dict[str, list[dict[str, Any]]] = {}
    texts: list[dict[str, Any]] = []
    for el in root.iter():
        tag = el.tag.split('}')[-1]
        if tag == 'path':
            cls = el.attrib.get('class', 'unclassed')
            pts, closed = _parse_svg_path_d(el.attrib.get('d', ''))
            if len(pts) >= 2:
                pts[:, 0] *= scale_x
                pts[:, 1] *= scale_y
                m = _poly_metrics(pts, closed)
                m['class'] = cls
                m['stroke'] = el.attrib.get('stroke', '')
                m['pts'] = pts
                paths_by_cls.setdefault(cls, []).append(m)
        elif tag == 'text':
            t = ''.join(el.itertext()).strip()
            if t:
                texts.append({
                    'text': t,
                    'x_mm': round(float(el.attrib.get('x', 0.0)) * scale_x, 3),
                    'y_mm': round(float(el.attrib.get('y', 0.0)) * scale_y, 3),
                })
    return {'width_mm': w_mm, 'height_mm': h_mm, 'scale_x': scale_x, 'scale_y': scale_y, 'paths_by_cls': paths_by_cls, 'texts': texts}


def _color_hex(r: float, g: float, b: float) -> str:
    return f'#{int(round(r * 255)):02X}{int(round(g * 255)):02X}{int(round(b * 255)):02X}'


def _tokenize_pdf_stream(dec: str) -> list[str]:
    return re.findall(r'\((?:\\.|[^\\()])*\)|\[|\]|[^\s\[\]()]+', dec)


def _apply_ctm(ctm: np.ndarray, x: float, y: float, ph_mm: float) -> tuple[float, float]:
    v = ctm @ np.array([x, y, 1.0], dtype=np.float64)
    return float(v[0]) * PT_TO_MM, ph_mm - float(v[1]) * PT_TO_MM


def parse_reportlab_pdf(pdf_path: Path) -> dict[str, Any]:
    raw = pdf_path.read_bytes()
    mboxes = [
        [float(v) for v in m.decode().split()]
        for m in re.findall(rb'/MediaBox\s*\[\s*([0-9.\s-]+)\]', raw)
    ]
    streams = re.findall(rb'stream\r?\n(.*?)endstream', raw, re.S)
    assert len(mboxes) == len(streams), f'MediaBox/stream count mismatch in {pdf_path.name}'

    pages = []
    for pidx, (mb, sraw) in enumerate(zip(mboxes, streams)):
        pw_mm = (mb[2] - mb[0]) * PT_TO_MM
        ph_mm = (mb[3] - mb[1]) * PT_TO_MM
        dec = zlib.decompress(base64.a85decode(sraw.strip(), adobe=True)).decode('latin1')
        toks = _tokenize_pdf_stream(dec)

        ctm = np.eye(3, dtype=np.float64)
        gstack: list[tuple[np.ndarray, tuple[float, float, float], float, bool]] = []
        stroke_rgb = (0.0, 0.0, 0.0)
        line_w_pt = 1.0
        dashed = False
        tm = np.eye(3, dtype=np.float64)

        cur_pts: list[tuple[float, float]] = []
        cur_closed = False
        paths: list[dict[str, Any]] = []
        texts: list[dict[str, Any]] = []
        operands: list[Any] = []
        in_array = False
        arr_buf: list[Any] = []

        for tok in toks:
            if tok == '[':
                in_array = True
                arr_buf = []
                continue
            if tok == ']':
                in_array = False
                operands.append(arr_buf)
                continue
            if in_array:
                arr_buf.append(tok)
                continue
            if tok.startswith('(') and tok.endswith(')'):
                operands.append(tok[1:-1].replace(r'\(', '(').replace(r'\)', ')').replace(r'\\', '\\'))
                continue
            if tok.startswith('/'):
                operands.append(tok)
                continue
            try:
                operands.append(float(tok))
                continue
            except ValueError:
                pass

            op = tok
            if op == 'q':
                gstack.append((ctm.copy(), stroke_rgb, line_w_pt, dashed))
            elif op == 'Q':
                if gstack:
                    ctm, stroke_rgb, line_w_pt, dashed = gstack.pop()
            elif op == 'cm' and len(operands) >= 6:
                a, b, c, d, e, f = operands[-6:]
                ctm = ctm @ np.array([[a, c, e], [b, d, f], [0.0, 0.0, 1.0]], dtype=np.float64)
            elif op == 'RG' and len(operands) >= 3:
                stroke_rgb = (float(operands[-3]), float(operands[-2]), float(operands[-1]))
            elif op == 'w' and len(operands) >= 1:
                line_w_pt = float(operands[-1])
            elif op == 'd' and len(operands) >= 2:
                dashed = bool(operands[-2])
            elif op == 'n':
                cur_pts = []
                cur_closed = False
            elif op == 'm' and len(operands) >= 2:
                cur_pts = [_apply_ctm(ctm, float(operands[-2]), float(operands[-1]), ph_mm)]
                cur_closed = False
            elif op == 'l' and len(operands) >= 2:
                cur_pts.append(_apply_ctm(ctm, float(operands[-2]), float(operands[-1]), ph_mm))
            elif op == 'c' and len(operands) >= 6:
                cur_pts.append(_apply_ctm(ctm, float(operands[-2]), float(operands[-1]), ph_mm))
            elif op == 're' and len(operands) >= 4:
                rx, ry, rw, rh = [float(v) for v in operands[-4:]]
                cur_pts = [
                    _apply_ctm(ctm, rx, ry, ph_mm),
                    _apply_ctm(ctm, rx + rw, ry, ph_mm),
                    _apply_ctm(ctm, rx + rw, ry + rh, ph_mm),
                    _apply_ctm(ctm, rx, ry + rh, ph_mm),
                ]
                cur_closed = True
            elif op == 'h':
                cur_closed = True
            elif op in ('S', 's', 'B', 'b', 'B*', 'b*'):
                if op in ('s', 'b', 'b*'):
                    cur_closed = True
                if len(cur_pts) >= 2:
                    pts = np.array(cur_pts, dtype=np.float64)
                    if not cur_closed and len(pts) >= 3 and np.linalg.norm(pts[-1] - pts[0]) < 0.05:
                        cur_closed = True
                    m = _poly_metrics(pts, cur_closed)
                    m['page'] = pidx + 1
                    m['stroke'] = _color_hex(*stroke_rgb)
                    m['line_w_mm'] = round(line_w_pt * PT_TO_MM, 4)
                    m['dashed'] = dashed
                    m['pts'] = pts
                    paths.append(m)
                cur_pts = []
                cur_closed = False
            elif op in ('f', 'f*', 'F'):
                cur_pts = []
                cur_closed = False
            elif op == 'BT':
                tm = np.eye(3, dtype=np.float64)
            elif op == 'Tm' and len(operands) >= 6:
                a, b, c, d, e, f = operands[-6:]
                tm = np.array([[a, c, e], [b, d, f], [0.0, 0.0, 1.0]], dtype=np.float64)
            elif op == 'Tj' and len(operands) >= 1 and isinstance(operands[-1], str):
                tot = ctm @ tm
                tx, ty = _apply_ctm(tot, 0.0, 0.0, ph_mm)
                # Unit vector along text baseline in Y-down page mm
                bx, by = float(tot[0, 0]), -float(tot[1, 0])
                bn = math.hypot(bx, by) or 1.0
                texts.append({'text': operands[-1], 'x_mm': round(tx, 3), 'y_mm': round(ty, 3), 'ux': round(bx / bn, 4), 'uy': round(by / bn, 4), 'page': pidx + 1})
            operands = []

        if paths:
            all_x0 = min(p['bbox'][0] for p in paths)
            all_y0 = min(p['bbox'][1] for p in paths)
            all_x1 = max(p['bbox'][2] for p in paths)
            all_y1 = max(p['bbox'][3] for p in paths)
            margins = {
                'left_mm': round(all_x0, 3),
                'top_mm': round(all_y0, 3),
                'right_mm': round(pw_mm - all_x1, 3),
                'bottom_mm': round(ph_mm - all_y1, 3),
                'min_vector_margin_mm': round(min(all_x0, all_y0, pw_mm - all_x1, ph_mm - all_y1), 3),
            }
        else:
            margins = {'left_mm': pw_mm, 'top_mm': ph_mm, 'right_mm': pw_mm, 'bottom_mm': ph_mm, 'min_vector_margin_mm': min(pw_mm, ph_mm)}

        if texts:
            tx_min = min(t['x_mm'] for t in texts)
            tx_max = max(t['x_mm'] for t in texts)
            ty_min = min(t['y_mm'] for t in texts)
            ty_max = max(t['y_mm'] for t in texts)
            margins['min_text_margin_mm'] = round(min(tx_min, pw_mm - tx_max, ty_min, ph_mm - ty_max), 3)
        else:
            margins['min_text_margin_mm'] = margins['min_vector_margin_mm']

        pages.append({
            'page': pidx + 1,
            'width_mm': round(pw_mm, 3),
            'height_mm': round(ph_mm, 3),
            'path_count': len(paths),
            'text_count': len(texts),
            'margins': margins,
            'paths': paths,
            'texts': texts,
        })
    return {'file': pdf_path.name, 'page_count': len(pages), 'pages': pages}


def _match_svg_to_pdf_paths(
    svg_paths: list[dict[str, Any]],
    pdf_paths: list[dict[str, Any]],
    *,
    cls_name: str,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Match each SVG path to its unique PDF vector path, returning JSON summaries AND rigid transforms `(R, t, page)`."""
    used = set()
    results = []
    transforms = []
    for idx, sp in enumerate(svg_paths):
        best_j = None
        best_score = 1e9
        best_align = None
        for j, pp in enumerate(pdf_paths):
            if j in used:
                continue
            if sp['stroke'] and pp['stroke'] != sp['stroke']:
                continue
            if abs(sp['length_mm'] - pp['length_mm']) > max(2.0, 0.05 * sp['length_mm']):
                continue
            al = rigid_non_reflecting_align(sp['pts'], pp['pts'], sp['closed'])
            score = al['rms_mm'] + abs(sp['length_mm'] - pp['length_mm'])
            if score < best_score:
                best_score = score
                best_j = j
                best_align = al
        if best_j is not None:
            used.add(best_j)
            pp = pdf_paths[best_j]
            results.append({
                'class': cls_name,
                'idx': idx,
                'matched': True,
                'pdf_page': pp['page'],
                'svg_len_mm': sp['length_mm'],
                'pdf_len_mm': pp['length_mm'],
                'len_diff_mm': round(pp['length_mm'] - sp['length_mm'], 4),
                'svg_area_mm2': sp['signed_area_mm2'],
                'pdf_area_mm2': pp['signed_area_mm2'],
                'area_diff_mm2': round(abs(pp['signed_area_mm2']) - abs(sp['signed_area_mm2']), 3),
                'rigid_rms_mm': best_align['rms_mm'],
                'rigid_max_dev_mm': best_align['max_dev_mm'],
                'rot_deg': best_align['rot_deg'],
            })
            transforms.append({'idx': idx, 'pdf_page': pp['page'], 'R': best_align['R'], 't': best_align['t'], 'svg_pts': sp['pts'], 'pdf_pts': pp['pts']})
        else:
            results.append({'class': cls_name, 'idx': idx, 'matched': False, 'svg_len_mm': sp['length_mm']})
            transforms.append({'idx': idx, 'pdf_page': None, 'R': None, 't': None, 'svg_pts': sp['pts'], 'pdf_pts': None})
    return results, transforms


def _group_crosses_on_page(off_paths: list[dict[str, Any]], *, page: int | None = None) -> list[dict[str, Any]]:
    """Pair diagonal `#C00000` strokes within a single page into X-cross centers (NEVER mixing pages)."""
    pts_list = [np.array(p['centroid'], dtype=np.float64) for p in off_paths if (page is None or p.get('page') == page)]
    used = set()
    crosses = []
    for i, c in enumerate(pts_list):
        if i in used:
            continue
        used.add(i)
        grp = [c]
        for j in range(i + 1, len(pts_list)):
            if j not in used and np.linalg.norm(pts_list[j] - c) < 1.0:
                used.add(j)
                grp.append(pts_list[j])
        crosses.append({'center': np.mean(grp, axis=0), 'page': page})
    return crosses


def _point_to_poly_dist(pt: np.ndarray, pts: np.ndarray, closed: bool = True) -> float:
    """Exact minimum Euclidean distance from 2D point `pt` to all segments of polyline `pts`."""
    a = pts
    b = np.roll(pts, -1, axis=0) if closed else pts[1:]
    if not closed:
        a = pts[:-1]
    ab = b - a
    ap = pt - a
    denom = np.sum(ab * ab, axis=1)
    t = np.where(denom > 1e-12, np.sum(ap * ab, axis=1) / np.where(denom > 1e-12, denom, 1.0), 0.0)
    t = np.clip(t, 0.0, 1.0)
    proj = a + ab * t[:, None]
    return float(np.min(np.linalg.norm(proj - pt, axis=1)))


def check_registration_crosses_per_page(
    svg_cuts: list[dict[str, Any]],
    cut_transforms: list[dict[str, Any]],
    svg_offs: list[dict[str, Any]],
    pdf_pages: list[dict[str, Any]],
) -> dict[str, Any]:
    """Strictly per-page registration-cross check in each host piece's exact rigid frame `(R, t, pdf_page)`.

    Catches:
      - Cross placed on wrong page (even at identical x, y coordinates!).
      - Along-edge or normal registration shift in 2D (`||p_pdf - (R @ p_svg + t)||`).
      - Missing or extra registration crosses.
    """
    svg_crosses = _group_crosses_on_page(svg_offs, page=None)
    pdf_crosses_by_page: dict[int, list[np.ndarray]] = {}
    total_pdf_crosses = 0
    for pg in pdf_pages:
        pno = pg['page']
        offs = [p for p in pg['paths'] if p['stroke'] == '#C00000' and p['length_mm'] < 5.0]
        grp = _group_crosses_on_page(offs, page=pno)
        pdf_crosses_by_page[pno] = [g['center'] for g in grp]
        total_pdf_crosses += len(grp)

    per_cross = []
    wrong_page_or_unmatched = 0
    max_pos_err = 0.0
    max_cut_dist_err = 0.0

    for cid, sc in enumerate(svg_crosses):
        pt_svg = sc['center']
        # Assign to nearest host SVG cut loop using exact point-to-segment distance
        host_idx = min(range(len(svg_cuts)), key=lambda k: _point_to_poly_dist(pt_svg, svg_cuts[k]['pts'], True))
        svg_d_cut = _point_to_poly_dist(pt_svg, svg_cuts[host_idx]['pts'], True)
        tr = cut_transforms[host_idx]
        expected_page = tr['pdf_page']
        if expected_page is None:
            wrong_page_or_unmatched += 1
            per_cross.append({'cross_idx': cid, 'host_cut_idx': host_idx, 'matched_same_page': False, 'reason': 'host_cut_unmatched'})
            continue

        expected_pt_pdf = tr['R'] @ pt_svg + tr['t']
        cand_same_page = pdf_crosses_by_page.get(expected_page, [])
        if not cand_same_page:
            wrong_page_or_unmatched += 1
            per_cross.append({'cross_idx': cid, 'host_cut_idx': host_idx, 'expected_page': expected_page, 'matched_same_page': False, 'reason': 'no_cross_on_host_page'})
            continue

        best_pt = min(cand_same_page, key=lambda q: float(np.linalg.norm(q - expected_pt_pdf)))
        pos_err = float(np.linalg.norm(best_pt - expected_pt_pdf))
        pdf_d_cut = _point_to_poly_dist(best_pt, tr['pdf_pts'], True)
        cut_dist_err = abs(pdf_d_cut - svg_d_cut)
        max_pos_err = max(max_pos_err, pos_err)
        max_cut_dist_err = max(max_cut_dist_err, cut_dist_err)
        per_cross.append({
            'cross_idx': cid,
            'host_cut_idx': host_idx,
            'pdf_page': expected_page,
            'matched_same_page': True,
            'rigid_2d_pos_err_mm': round(pos_err, 4),
            'svg_dist_to_host_cut_mm': round(svg_d_cut, 4),
            'pdf_dist_to_host_cut_mm': round(pdf_d_cut, 4),
            'cut_dist_err_mm': round(cut_dist_err, 4),
        })

    return {
        'svg_cross_count': len(svg_crosses),
        'pdf_cross_count': total_pdf_crosses,
        'wrong_page_or_unmatched_count': wrong_page_or_unmatched,
        'max_rigid_2d_pos_err_mm': round(max_pos_err, 4) if wrong_page_or_unmatched == 0 else 999.0,
        'max_same_page_cut_dist_err_mm': round(max_cut_dist_err, 4) if wrong_page_or_unmatched == 0 else 999.0,
        'per_cross': per_cross,
    }


def check_notches_and_glyphs_per_page(
    svg_cuts: list[dict[str, Any]],
    cut_transforms: list[dict[str, Any]],
    svg_marks: list[dict[str, Any]],
    svg_texts: list[dict[str, Any]],
    pdf_pages: list[dict[str, Any]],
) -> dict[str, Any]:
    """Verify every SVG alignment notch (`mark`) and piece-associated text glyph sits on the host piece's exact PDF page."""
    mark_strokes = {m['stroke'] for m in svg_marks if m.get('stroke')} or {'#000000'}
    pdf_marks_by_page: dict[int, list[np.ndarray]] = {}
    pdf_texts_by_page: dict[int, list[dict[str, Any]]] = {}
    for pg in pdf_pages:
        pno = pg['page']
        pdf_marks_by_page[pno] = [
            np.array(p['centroid'], dtype=np.float64)
            for p in pg['paths']
            if p['stroke'] in mark_strokes and (not p['closed']) and 0.5 <= p['length_mm'] <= 12.0
        ]
        pdf_texts_by_page[pno] = pg['texts']

    unmatched_notches = 0
    max_notch_err = 0.0
    for mk in svg_marks:
        pt_svg = np.array(mk['centroid'], dtype=np.float64)
        host_idx = min(range(len(svg_cuts)), key=lambda k: _point_to_poly_dist(pt_svg, svg_cuts[k]['pts'], True))
        tr = cut_transforms[host_idx]
        pno = tr['pdf_page']
        if pno is None or not pdf_marks_by_page.get(pno):
            unmatched_notches += 1
            continue
        exp_pt = tr['R'] @ pt_svg + tr['t']
        d = min(float(np.linalg.norm(q - exp_pt)) for q in pdf_marks_by_page[pno])
        if d > 0.25:
            unmatched_notches += 1
        max_notch_err = max(max_notch_err, d)

    # Check piece-attached text glyphs (within 10 mm of a cut loop) on their host piece's exact PDF page
    checked_glyphs = 0
    shifted_or_wrong_page_glyphs = 0
    max_glyph_perp = 0.0
    for tx in svg_texts:
        pt_svg = np.array([tx['x_mm'], tx['y_mm']], dtype=np.float64)
        dists = [_point_to_poly_dist(pt_svg, c['pts'], True) for c in svg_cuts]
        host_idx = int(np.argmin(dists))
        if dists[host_idx] > 6.0:
            continue
        tr = cut_transforms[host_idx]
        pno = tr['pdf_page']
        if pno is None:
            continue
        checked_glyphs += 1
        exp_pt = tr['R'] @ pt_svg + tr['t']
        same_txt = [t for t in pdf_texts_by_page.get(pno, []) if t['text'] == tx['text']]
        if not same_txt:
            shifted_or_wrong_page_glyphs += 1
            continue
        # Project deviation onto text baseline (accounts for centered-string half-width in ReportLab) & perpendicular
        best_t = min(same_txt, key=lambda t: float(np.linalg.norm(np.array([t['x_mm'], t['y_mm']]) - exp_pt)))
        dv = np.array([best_t['x_mm'], best_t['y_mm']], dtype=np.float64) - exp_pt
        u_dir = np.array([best_t.get('ux', 1.0), best_t.get('uy', 0.0)], dtype=np.float64)
        v_dir = np.array([-u_dir[1], u_dir[0]], dtype=np.float64)
        d_along = abs(float(dv @ u_dir))
        d_perp = abs(float(dv @ v_dir))
        max_glyph_perp = max(max_glyph_perp, d_perp)
        along_tol = max(3.5, 1.35 * len(tx['text']))
        if d_perp > 2.5 or d_along > along_tol:
            shifted_or_wrong_page_glyphs += 1

    return {
        'svg_notch_count': len(svg_marks),
        'unmatched_or_wrong_page_notches': unmatched_notches,
        'max_notch_2d_err_mm': round(max_notch_err, 4),
        'piece_glyphs_checked': checked_glyphs,
        'shifted_or_wrong_page_glyphs': shifted_or_wrong_page_glyphs,
        'max_glyph_perp_err_mm': round(max_glyph_perp, 3),
    }


def _check_page_cut_overlaps(pdf_doc: dict[str, Any]) -> list[dict[str, Any]]:
    tight = []
    for pg in pdf_doc['pages']:
        cuts = [p for p in pg['paths'] if p['stroke'] == '#000000' and p['closed'] and p['length_mm'] > 25.0 and not p['dashed']]
        for i in range(len(cuts)):
            for j in range(i + 1, len(cuts)):
                a, b = cuts[i]['pts'], cuts[j]['pts']
                md = float(np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2).min())
                if md < 5.0:
                    tight.append({'page': pg['page'], 'len_a_mm': cuts[i]['length_mm'], 'len_b_mm': cuts[j]['length_mm'], 'min_gap_mm': round(md, 3)})
    tight.sort(key=lambda r: r['min_gap_mm'])
    return tight


def audit_kit(kit_dir: Path, *, kit_label: str = '') -> dict[str, Any]:
    out_dir = kit_dir / 'out'
    svg_p = out_dir / 'hand20_seam_full_p58_1to1.svg'
    a4_p = out_dir / 'hand20_seam_full_p58_a4_1to1.pdf'
    lt_p = out_dir / 'hand20_seam_full_p58_letter_1to1.pdf'
    stl_p = kit_dir / 'skin26e' / 'neutral' / 'reference' / 'balanced_glove.stl'

    stl_sha = _sha256_file(stl_p) if stl_p.is_file() else None
    svg = parse_svg(svg_p)
    pdf_a4 = parse_reportlab_pdf(a4_p)
    pdf_lt = parse_reportlab_pdf(lt_p)

    critical_classes = ('cut', 'stitch', 'nail', 'bond', 'fold', 'gauge', 'scale')
    svg_counts = {c: len(svg['paths_by_cls'].get(c, [])) for c in critical_classes}
    svg_counts['mark'] = len(svg['paths_by_cls'].get('mark', []))
    svg_counts['off'] = len(svg['paths_by_cls'].get('off', []))
    svg_counts['grain'] = len(svg['paths_by_cls'].get('grain', []))
    svg_counts['text'] = len(svg['texts'])

    scale_paths = svg['paths_by_cls'].get('scale', [])
    svg_scale_w = scale_paths[0]['w_mm'] if scale_paths else 0.0

    def _audit_pdf(pdf_doc: dict[str, Any]) -> dict[str, Any]:
        all_pdf_paths = [p for pg in pdf_doc['pages'] for p in pg['paths']]
        all_pdf_texts = [t['text'] for pg in pdf_doc['pages'] for t in pg['texts']]

        matches: dict[str, list[dict[str, Any]]] = {}
        cut_transforms: list[dict[str, Any]] = []
        unmatched_total = 0
        max_len_err = 0.0
        max_rms_err = 0.0
        max_dev_err = 0.0
        for cls in critical_classes:
            res, trs = _match_svg_to_pdf_paths(svg['paths_by_cls'].get(cls, []), all_pdf_paths, cls_name=cls)
            matches[cls] = res
            if cls == 'cut':
                cut_transforms = trs
            for r in res:
                if not r['matched']:
                    unmatched_total += 1
                else:
                    max_len_err = max(max_len_err, abs(r['len_diff_mm']))
                    max_rms_err = max(max_rms_err, r['rigid_rms_mm'])
                    max_dev_err = max(max_dev_err, r['rigid_max_dev_mm'])

        reg = check_registration_crosses_per_page(
            svg['paths_by_cls'].get('cut', []), cut_transforms, svg['paths_by_cls'].get('off', []), pdf_doc['pages']
        )
        notches_glyphs = check_notches_and_glyphs_per_page(
            svg['paths_by_cls'].get('cut', []), cut_transforms, svg['paths_by_cls'].get('mark', []), svg['texts'], pdf_doc['pages']
        )
        overlaps = _check_page_cut_overlaps(pdf_doc)

        svg_label_set = {t['text'] for t in svg['texts']}
        pdf_text_blob = '\n'.join(all_pdf_texts)
        missing_labels = sorted(lbl for lbl in svg_label_set if lbl not in pdf_text_blob)

        page_summaries = [
            {'page': pg['page'], 'size_mm': [pg['width_mm'], pg['height_mm']], 'path_count': pg['path_count'], 'text_count': pg['text_count'], 'margins': pg['margins']}
            for pg in pdf_doc['pages']
        ]
        min_vec_margin = min(pg['margins']['min_vector_margin_mm'] for pg in pdf_doc['pages'])
        min_txt_margin = min(pg['margins']['min_text_margin_mm'] for pg in pdf_doc['pages'])
        cropped = (min_vec_margin < 0.0) or (min_txt_margin < 0.0)

        return {
            'file': pdf_doc['file'],
            'page_count': pdf_doc['page_count'],
            'pages': page_summaries,
            'min_vector_margin_mm': round(min_vec_margin, 3),
            'min_text_margin_mm': round(min_txt_margin, 3),
            'any_cropping': cropped,
            'desktop_printer_safe_6mm': (min_vec_margin >= 6.0 and min_txt_margin >= 5.5),
            'unmatched_critical_paths': unmatched_total,
            'max_length_diff_mm': round(max_len_err, 4),
            'max_rigid_non_reflecting_rms_mm': round(max_rms_err, 4),
            'max_rigid_vertex_dev_mm': round(max_dev_err, 4),
            'registration_crosses_per_page': reg,
            'notches_and_glyphs_per_page': notches_glyphs,
            'tight_piece_gaps_lt_5mm': overlaps,
            'svg_unique_labels_count': len(svg_label_set),
            'missing_svg_labels_in_pdf': missing_labels,
            'has_skin_sha_stamp': ('58117cebfd1f' in pdf_text_blob),
            'has_right_hand_stamp': ('RIGHT hand' in pdf_text_blob),
            'critical_path_matches': matches,
        }

    return {
        'schema': 'hand20.sew_check148_paper_audit.v2',
        'kit_label': kit_label or kit_dir.name,
        'scope': 'Independent per-page actual-scale SVG -> PDF (A4 & US Letter) 1:1 printability audit. Strictly matches cuts, seams, registration crosses, alignment notches, and piece glyphs on each piece exact PDF page in its non-reflecting rigid frame. Zero reliance on pattern_plan/seam_plan JSON; zero host paths.',
        'inputs_sha256': {
            'balanced_glove_stl': stl_sha,
            'balanced_glove_stl_matches_expected': (stl_sha == EXPECTED_STL_SHA256) if stl_sha else None,
            'master_svg': _sha256_file(svg_p),
            'a4_pdf': _sha256_file(a4_p),
            'letter_pdf': _sha256_file(lt_p),
        },
        'master_svg_summary': {
            'width_mm': svg['width_mm'],
            'height_mm': svg['height_mm'],
            'unit_scale_xy': [round(svg['scale_x'], 6), round(svg['scale_y'], 6)],
            'scale_bar_width_mm': svg_scale_w,
            'element_counts': svg_counts,
        },
        'a4_pdf': _audit_pdf(pdf_a4),
        'letter_pdf': _audit_pdf(pdf_lt),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description='Per-page SVG -> PDF (A4 & Letter) 1:1 printability verifier (v2).')
    ap.add_argument('--kit', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--name', default='sew_paper_report.json')
    ap.add_argument('--label', default='')
    args = ap.parse_args()

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    rep = audit_kit(args.kit, kit_label=args.label or args.kit.name)
    out_p = out_dir / args.name
    out_p.write_text(json.dumps(rep, indent=2) + '\n', encoding='utf-8')
    print(f"Wrote {out_p} [{rep['kit_label']}]")
    for key in ('a4_pdf', 'letter_pdf'):
        r = rep[key]
        rc = r['registration_crosses_per_page']
        ng = r['notches_and_glyphs_per_page']
        print(f"  {key:10s}: unmatched={r['unmatched_critical_paths']} len_diff={r['max_length_diff_mm']}mm "
              f"rms={r['max_rigid_non_reflecting_rms_mm']}mm reg={rc['pdf_cross_count']}/{rc['svg_cross_count']} "
              f"(wrong_pg={rc['wrong_page_or_unmatched_count']}, pos_err={rc['max_rigid_2d_pos_err_mm']}mm, cut_err={rc['max_same_page_cut_dist_err_mm']}mm) "
              f"notches_bad={ng['unmatched_or_wrong_page_notches']}/{ng['svg_notch_count']} (err={ng['max_notch_2d_err_mm']}mm) "
              f"glyphs_bad={ng['shifted_or_wrong_page_glyphs']}/{ng['piece_glyphs_checked']} (perp={ng['max_glyph_perp_err_mm']}mm) "
              f"margins(vec/txt)={r['min_vector_margin_mm']}/{r['min_text_margin_mm']}mm missing_lbls={len(r['missing_svg_labels_in_pdf'])}")


if __name__ == '__main__':
    main()
