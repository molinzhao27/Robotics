"""Independent 1:1 SVG + PDF measurement of `knit90` (both `passive_true_cuff80` middle adaptation
vs actual passive hardware AND smooth `form74` middle adaptation vs `form74` STL), with swapped-form
rejection and retained `knit81` & `knit76` negative controls (`knit-fit92`).

No forced equal seam lengths; distinguishes physically plausible from unproved and separates
FDM actual-vs-proxy claims. Zero host/snapshot/cache paths in exported outputs.
"""
from __future__ import annotations
import argparse, base64, hashlib, importlib.util, json, math, re, sys, xml.etree.ElementTree as ET, zlib
from pathlib import Path
import numpy as np
import trimesh
from shapely.geometry import LineString, MultiPoint
from shapely.ops import polygonize, unary_union

PT_TO_MM = 25.4 / 72.0


def _poly_perim(pts: np.ndarray, closed: bool = False) -> float:
    if len(pts) < 2:
        return 0.0
    tot = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
    if closed:
        tot += float(np.linalg.norm(pts[0] - pts[-1]))
    return tot


def _horiz_span_at_y(poly_pts: np.ndarray, y_val: float) -> tuple[float, float] | None:
    xs = []
    n = len(poly_pts)
    for i in range(n):
        x0, y0 = poly_pts[i]
        x1, y1 = poly_pts[(i + 1) % n]
        if (y0 <= y_val <= y1) or (y1 <= y_val <= y0):
            if abs(y1 - y0) < 1e-9:
                xs.extend([x0, x1])
            else:
                t = (y_val - y0) / (y1 - y0)
                if -1e-6 <= t <= 1.0 + 1e-6:
                    xs.append(x0 + t * (x1 - x0))
    if not xs:
        return None
    return float(min(xs)), float(max(xs))


def _horiz_width_at_y(poly_pts: np.ndarray, y_val: float) -> float | None:
    xs = []
    n = len(poly_pts)
    for i in range(n):
        x0, y0 = poly_pts[i]
        x1, y1 = poly_pts[(i + 1) % n]
        if (y0 <= y_val < y1) or (y1 <= y_val < y0):
            t = (y_val - y0) / (y1 - y0)
            xs.append(float(x0 + t * (x1 - x0)))
    if len(xs) < 2:
        sp = _horiz_span_at_y(poly_pts, y_val)
        return (sp[1] - sp[0]) if sp else None
    xs.sort()
    return float(sum(xs[k + 1] - xs[k] for k in range(0, len(xs) - 1, 2)))


def _interp_x_on_polyline(pts: np.ndarray, y_val: float) -> float | None:
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        if (y0 <= y_val <= y1) or (y1 <= y_val <= y0):
            if abs(y1 - y0) < 1e-9:
                return float(0.5 * (x0 + x1))
            t = (y_val - y0) / (y1 - y0)
            return float(x0 + t * (x1 - x0))
    return None


def _angle_deg(v1: np.ndarray, v2: np.ndarray) -> float:
    n1, n2 = float(np.linalg.norm(v1)), float(np.linalg.norm(v2))
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    return round(math.degrees(math.acos(float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0)))), 2)


def parse_svg_pattern(svg_path: Path) -> dict:
    """Independently measure SVG stitch/cut polygons, apex seam balance, clocking, grain, notches, and laps."""
    root = ET.fromstring(svg_path.read_text())
    ns = {'svg': 'http://www.w3.org/2000/svg'}
    width_mm = float(root.attrib['width'].replace('mm', ''))
    height_mm = float(root.attrib['height'].replace('mm', ''))

    header_texts = [el.text for el in root.findall('svg:text', ns) if el.text]
    scale_rects = []
    for r in root.findall('.//svg:rect', ns):
        w = float(r.attrib.get('width', 0))
        h = float(r.attrib.get('height', 0))
        if abs(w - 100.0) < 1.0:
            scale_rects.append({'width_mm': round(w, 3), 'height_mm': round(h, 3)})

    stitch_pts = cut_pts = nail_pts = fold_pts = None
    ref_polylines = []
    grain_lines = []
    notches = {}
    piece_id = None
    for g in root.findall('.//svg:g', ns):
        if g.find('svg:polygon[@class="stitch"]', ns) is None:
            continue
        piece_id = g.attrib.get('id', 'UNKNOWN')
        for poly in g.findall('svg:polygon', ns):
            cls = poly.attrib.get('class', '')
            pts = np.array([[float(c) for c in pair.split(',')] for pair in poly.attrib['points'].split()], dtype=float)
            if cls == 'stitch':
                stitch_pts = pts
            elif cls == 'cut':
                cut_pts = pts
            elif cls == 'ref':
                nail_pts = pts
        for pl in g.findall('svg:polyline', ns):
            cls = pl.attrib.get('class', '')
            pts = np.array([[float(c) for c in pair.split(',')] for pair in pl.attrib['points'].split()], dtype=float)
            if cls == 'fold':
                fold_pts = pts
            elif cls == 'ref':
                ref_polylines.append(pts)
        children = list(g)
        for i, el in enumerate(children):
            if el.tag.endswith('line') and el.attrib.get('class') == 'notch':
                lbl = children[i + 1].text if (i + 1 < len(children) and children[i + 1].tag.endswith('text')) else f'notch_{i}'
                notches.setdefault(lbl, []).append([round(float(el.attrib['x1']), 3), round(float(el.attrib['y1']), 3)])
            elif el.tag.endswith('line') and el.attrib.get('class') == 'grain':
                grain_lines.append([
                    float(el.attrib['x1']), float(el.attrib['y1']),
                    float(el.attrib['x2']), float(el.attrib['y2']),
                ])
        break

    ref_polylines.sort(key=lambda a: float(a[:, 0].mean()))
    dors_cl_pts = ref_polylines[0] if len(ref_polylines) >= 2 else None
    palm_cl_pts = ref_polylines[-1] if len(ref_polylines) >= 2 else None

    root_y = float(stitch_pts[:, 1].max())
    tip_y = float(stitch_pts[:, 1].min())
    knit_len_mm = root_y - tip_y
    fold_x = float(fold_pts[0, 0]) if fold_pts is not None else float(stitch_pts[:, 0].mean())
    crotch_y = float(fold_pts[:, 1].min()) if fold_pts is not None else (tip_y + 7.0)

    top_idx = [i for i, p in enumerate(stitch_pts) if p[1] <= crotch_y + 0.05]
    i_start, i_end = min(top_idx), max(top_idx)
    mid_idx = min(top_idx, key=lambda i: abs(stitch_pts[i, 0] - fold_x) + abs(stitch_pts[i, 1] - crotch_y))

    side_L_pts = stitch_pts[:i_start + 1]
    tip_D_pts = stitch_pts[i_start:mid_idx + 1]
    tip_P_pts = stitch_pts[mid_idx:i_end + 1]
    side_R_pts = stitch_pts[i_end:]

    side_L_mm = _poly_perim(side_L_pts)
    tip_D_mm = _poly_perim(tip_D_pts)
    tip_P_mm = _poly_perim(tip_P_pts)
    side_R_mm = _poly_perim(side_R_pts)

    # Apex seam balance (NO forced equal seam lengths: report actual palmar eased tuck %!)
    tuck_pct = round(100.0 * (tip_P_mm / max(tip_D_mm, 1e-6) - 1.0), 2)
    dors_apex_y = round(root_y - float(tip_D_pts[:, 1].min()), 3)
    palm_apex_y = round(root_y - float(tip_P_pts[:, 1].min()), 3)

    crotch_angle_deg = _angle_deg(tip_D_pts[-2] - tip_D_pts[-1], tip_P_pts[1] - tip_P_pts[0])
    seam_to_cap_angle_deg = _angle_deg(side_L_pts[-2] - side_L_pts[-1], tip_D_pts[1] - tip_D_pts[0])

    # Max interior turning angle along BOTH tip_D and tip_P lobes (comparative smoothness!)
    def _max_kink(pts):
        mk, my = 0.0, None
        for k in range(1, len(pts) - 1):
            t = _angle_deg(pts[k] - pts[k - 1], pts[k + 1] - pts[k])
            if t > mk:
                mk, my = t, round(root_y - float(pts[k, 1]), 2)
        return mk, my

    kink_D, kink_D_y = _max_kink(tip_D_pts)
    kink_P, kink_P_y = _max_kink(tip_P_pts)

    # Grain alignment check: verify vertical warp line is parallel to fold_x (dx=0) and course line is orthogonal (dy=0)
    grain_audit = {'lines_found': len(grain_lines), 'warp_axis_err_deg': None, 'course_axis_err_deg': None, 'centered_on_fold_err_mm': None}
    for x1, y1, x2, y2 in grain_lines:
        dx, dy = abs(x2 - x1), abs(y2 - y1)
        if dy > dx:
            grain_audit['warp_axis_err_deg'] = round(math.degrees(math.atan2(dx, dy)), 3)
            grain_audit['centered_on_fold_err_mm'] = round(abs(0.5 * (x1 + x2) - fold_x), 3)
        else:
            grain_audit['course_axis_err_deg'] = round(math.degrees(math.atan2(dy, dx)), 3)

    # Lateral lap widths along shaft
    lap_L, lap_R = [], []
    for y_s in np.linspace(crotch_y + 2.0, root_y - 0.5, 12):
        sp_s = _horiz_span_at_y(stitch_pts, float(y_s))
        sp_c = _horiz_span_at_y(cut_pts, float(y_s))
        if sp_s and sp_c:
            lap_L.append(round(sp_s[0] - sp_c[0], 3))
            lap_R.append(round(sp_c[1] - sp_s[1], 3))

    # Clocking at root, PIP, DIP, cap base
    clocking_stations = {}
    for cname, y_q in (('root', root_y - 0.02), ('pip_zone', root_y - 34.39), ('dip_zone', root_y - 60.92), ('cap_base', crotch_y)):
        sp = _horiz_span_at_y(stitch_pts, y_q)
        if sp and dors_cl_pts is not None and palm_cl_pts is not None:
            xd = _interp_x_on_polyline(dors_cl_pts, y_q)
            xp = _interp_x_on_polyline(palm_cl_pts, y_q)
            if xd is not None and xp is not None:
                w = sp[1] - sp[0]
                qs = [xd - sp[0], fold_x - xd, xp - fold_x, sp[1] - xp]
                iq = w / 4.0
                ms = max(abs(q - iq) for q in qs)
                clocking_stations[cname] = {
                    'quarters_mm': [round(q, 3) for q in qs],
                    'ideal_quarter_mm': round(iq, 3),
                    'max_quarter_shift_mm': round(ms, 3),
                    'max_clocking_angle_deg': round(360.0 * ms / max(w, 1e-6), 2),
                }

    nail_audit = {}
    if nail_pts is not None and dors_cl_pts is not None:
        ny_mid = float(0.5 * (nail_pts[:, 1].min() + nail_pts[:, 1].max()))
        nx_mid = float(0.5 * (nail_pts[:, 0].min() + nail_pts[:, 0].max()))
        xd_nail = _interp_x_on_polyline(dors_cl_pts, ny_mid)
        nail_audit = {
            'nail_width_mm': round(float(nail_pts[:, 0].max() - nail_pts[:, 0].min()), 2),
            'nail_length_mm': round(float(nail_pts[:, 1].max() - nail_pts[:, 1].min()), 2),
            'nail_offset_from_12h_mm': round(nx_mid - xd_nail, 3) if xd_nail is not None else None,
        }

    hdr_joined = ' '.join(header_texts)
    m_hdr = re.search(r'Ease:\s*([-\d.]+)%\s*circ\s*/\s*([-\d.]+)%\s*axial', hdr_joined)
    header_ease_claimed = {'circ_pct': float(m_hdr.group(1)), 'axial_pct': float(m_hdr.group(2))} if m_hdr else None

    notch_info = {
        lbl: {'y_from_root_mm': round(root_y - float(np.mean([p[1] for p in coords])), 3)}
        for lbl, coords in notches.items()
    }

    return {
        'piece_id': piece_id,
        'svg_canvas_mm': [width_mm, height_mm],
        'header_ease_claimed': header_ease_claimed,
        'scale_box_rects': scale_rects,
        'root_stitch_width_mm': round(float(_horiz_width_at_y(stitch_pts, root_y - 0.02) or 0.0), 3),
        'knit_length_mm': round(knit_len_mm, 3),
        'stitch_bbox_mm': [round(float(stitch_pts[:, 0].max() - stitch_pts[:, 0].min()), 3), round(knit_len_mm, 3)],
        'cut_bbox_mm': [round(float(cut_pts[:, 0].max() - cut_pts[:, 0].min()), 3), round(float(cut_pts[:, 1].max() - cut_pts[:, 1].min()), 3)],
        'side_L_mm': round(side_L_mm, 3),
        'side_R_mm': round(side_R_mm, 3),
        'side_delta_mm': round(abs(side_L_mm - side_R_mm), 4),
        'apex_seam_balance': {
            'tip_D_mm': round(tip_D_mm, 3),
            'tip_P_mm': round(tip_P_mm, 3),
            'tip_P_minus_D_mm': round(tip_P_mm - tip_D_mm, 3),
            'palmar_eased_tuck_pct': tuck_pct,
            'dorsal_apex_y_mm': dors_apex_y,
            'palmar_apex_y_mm': palm_apex_y,
            'crotch_3h_included_angle_deg': crotch_angle_deg,
            'seam_9h_to_cap_angle_deg': seam_to_cap_angle_deg,
            'max_kink_D_deg': kink_D,
            'max_kink_P_deg': kink_P,
            'max_cap_kink_deg': max(kink_D, kink_P),
            'max_cap_kink_y_mm': kink_D_y if kink_D >= kink_P else kink_P_y,
            'cap_top_cut_margin_mm': round(float(stitch_pts[:, 1].min() - cut_pts[:, 1].min()), 3),
        },
        'grain_alignment': grain_audit,
        'lateral_lap_left_mm': {'min': min(lap_L), 'max': max(lap_L)},
        'lateral_lap_right_mm': {'min': min(lap_R), 'max': max(lap_R)},
        'bottom_hem_allowance_mm': round(float(cut_pts[:, 1].max() - stitch_pts[:, 1].max()), 3),
        'clocking_by_station': clocking_stations,
        'nail_marking_audit': nail_audit,
        'notches': notch_info,
        '_stitch_pts': stitch_pts,
        '_root_y': root_y,
    }


def parse_reportlab_pdf_contours(pdf_path: Path) -> dict:
    raw = pdf_path.read_bytes()
    mb = re.search(rb'MediaBox\s*\[\s*([^\]]+)\]', raw)
    media_pt = [float(x) for x in mb.group(1).split()] if mb else []
    media_mm = [round((media_pt[2] - media_pt[0]) * PT_TO_MM, 2), round((media_pt[3] - media_pt[1]) * PT_TO_MM, 2)] if len(media_pt) == 4 else []

    decoded = ''
    for m in re.finditer(rb'stream\r?\n(.*?)endstream', raw, re.S):
        chunk = m.group(1).strip()
        try:
            decoded += zlib.decompress(base64.a85decode(chunk, adobe=True)).decode('latin1', errors='ignore')
        except Exception:
            try:
                decoded += zlib.decompress(chunk).decode('latin1', errors='ignore')
            except Exception:
                pass

    scale_boxes_mm = []
    for m in re.finditer(r'([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+re', decoded):
        w_mm = abs(float(m.group(3))) * PT_TO_MM
        h_mm = abs(float(m.group(4))) * PT_TO_MM
        if abs(w_mm - 100.0) < 0.5:
            scale_boxes_mm.append({'width_mm': round(w_mm, 3), 'height_mm': round(h_mm, 3)})

    tokens = decoded.split()
    paths, cur, i = [], [], 0
    while i < len(tokens):
        t = tokens[i]
        if t in ('m', 'l') and i >= 2:
            try:
                x_mm, y_mm = float(tokens[i - 2]) * PT_TO_MM, float(tokens[i - 1]) * PT_TO_MM
                if t == 'm':
                    if len(cur) >= 15:
                        paths.append(np.array(cur, dtype=float))
                    cur = [(x_mm, y_mm)]
                else:
                    cur.append((x_mm, y_mm))
            except ValueError:
                pass
        elif t in ('S', 's', 'f', 'f*', 'B', 'b', 'h'):
            if len(cur) >= 15:
                paths.append(np.array(cur, dtype=float))
            cur = []
        i += 1
    if len(cur) >= 15:
        paths.append(np.array(cur, dtype=float))

    contours = []
    for p in paths:
        w = float(p[:, 0].max() - p[:, 0].min())
        h = float(p[:, 1].max() - p[:, 1].min())
        if w > 50.0 and h > 70.0:
            contours.append({'n_verts': int(len(p)), 'width_mm': round(w, 3), 'height_mm': round(h, 3), 'perim_mm': round(_poly_perim(p, closed=True), 3)})
    return {'file': pdf_path.name, 'media_box_mm': media_mm, 'scale_boxes_mm': scale_boxes_mm, 'contours_mm': contours}


def _slice_meshes_convex_girth(meshes: list[trimesh.Trimesh], y_mcp: float) -> float | None:
    all_pts = []
    for m in meshes:
        if m.bounds[0][1] > y_mcp or m.bounds[1][1] < y_mcp:
            continue
        segs = trimesh.intersections.mesh_plane(m, [0.0, 1.0, 0.0], [0.0, float(y_mcp), 0.0])
        if segs is not None and len(segs):
            all_pts.append(np.round(segs[:, :, [0, 2]], 4).reshape(-1, 2))
    if not all_pts:
        return None
    hull = MultiPoint(np.vstack(all_pts)).convex_hull
    return float(hull.length)


def evaluate_pattern_on_target(
    pattern_dir: Path,
    prefix: str,
    manifest_name: str,
    target_meshes: list[trimesh.Trimesh],
    target_label: str,
    drape_mod,
    label: str,
) -> dict:
    data = json.loads((pattern_dir / f'{prefix}_data.json').read_text())
    manifest = json.loads((pattern_dir / manifest_name).read_text())
    svg = parse_svg_pattern(pattern_dir / f'{prefix}_1to1.svg')
    stitch_pts = svg.pop('_stitch_pts')
    root_y = svg.pop('_root_y')

    pdf_a4 = parse_reportlab_pdf_contours(pattern_dir / f'{prefix}_A4.pdf')
    pdf_letter = parse_reportlab_pdf_contours(pattern_dir / f'{prefix}_LETTER.pdf')
    sw, sh = svg['stitch_bbox_mm']
    cw, ch = svg['cut_bbox_mm']
    pdf_vs_svg = {}
    for name, pdf in (('A4', pdf_a4), ('LETTER', pdf_letter)):
        s_err = min((max(abs(c['width_mm'] - sw), abs(c['height_mm'] - sh)) for c in pdf['contours_mm']), default=None)
        c_err = min((max(abs(c['width_mm'] - cw), abs(c['height_mm'] - ch)) for c in pdf['contours_mm']), default=None)
        pdf_vs_svg[name] = {
            'scale_box_mm': pdf['scale_boxes_mm'],
            'contours_found': len(pdf['contours_mm']),
            'max_stitch_bbox_err_vs_svg_mm': round(s_err, 3) if s_err is not None else None,
            'max_cut_bbox_err_vs_svg_mm': round(c_err, 3) if c_err is not None else None,
        }

    stations = data['digit']['stations']
    bone_lens = data['digit'].get('bone_lengths_mm', [49.96, 27.34, 26.19])
    bone_off = [0.0, bone_lens[0], bone_lens[0] + bone_lens[1]]
    ease_ax = float(data.get('ease_axial', 0.97))
    circ_unc_mm = round(math.sqrt(0.50**2 + 0.30**2 + 0.40**2), 3)
    y_max_target = max(float(m.bounds[1][1]) for m in target_meshes)

    rows = []
    for st in stations:
        y_mcp = float(st['y_mcp_mm']) if 'y_mcp_mm' in st else float(bone_off[st['bone']] + st['station_mm'])
        y_knit = float(st['along_mm']) * ease_ax
        y_probe = min(y_mcp, y_max_target - 0.05)
        g_raw = _slice_meshes_convex_girth(target_meshes, y_probe)
        g_lo = _slice_meshes_convex_girth(target_meshes, max(12.5, y_probe - 1.0))
        g_hi = _slice_meshes_convex_girth(target_meshes, min(y_max_target - 0.05, y_probe + 1.0))
        if g_raw and g_lo and g_hi and g_raw < min(g_lo, g_hi) - 0.5:
            g_smooth = 0.5 * (g_lo + g_hi)
        else:
            g_smooth = g_raw

        w_svg = _horiz_width_at_y(stitch_pts, root_y - y_knit)
        svg_w = round(w_svg, 3) if w_svg is not None else None
        meas_w = svg_w if svg_w is not None else float(st['knit_circ_mm'])

        rows.append({
            'ring': int(st['ring']),
            'y_mcp_mm': round(y_mcp, 3),
            'y_knit_mm': round(y_knit, 3),
            'svg_width_mm': svg_w,
            'json_knit_circ_mm': round(float(st['knit_circ_mm']), 3),
            'svg_minus_json_mm': round(svg_w - float(st['knit_circ_mm']), 3) if svg_w is not None else None,
            'target_girth_smooth_mm': round(g_smooth, 3) if g_smooth else None,
            'weft_ease_pct': round(100.0 * (meas_w / g_smooth - 1.0), 2) if g_smooth else None,
            'weft_strain_pct': round(100.0 * (g_smooth / meas_w - 1.0), 2) if (g_smooth and meas_w > 0) else None,
            'weft_unc_pm_pct': round(100.0 * circ_unc_mm / meas_w, 2) if meas_w > 0 else None,
        })

    shaft_rows = [r for r in rows if 14.5 <= r['y_mcp_mm'] <= 77.3 and r['weft_ease_pct'] is not None]
    tip_rows = [r for r in rows if 89.6 <= r['y_mcp_mm'] <= 102.65 and r['weft_ease_pct'] is not None]
    mean_shaft_ease = round(float(np.mean([r['weft_ease_pct'] for r in shaft_rows])), 2)

    # Donning allowance: peak weft strain when minimum shaft section passes over maximum target shaft girth
    max_target_shaft = max(r['target_girth_smooth_mm'] for r in shaft_rows)
    min_knit_shaft = min(r['svg_width_mm'] or r['json_knit_circ_mm'] for r in shaft_rows)
    donning_peak_strain = round(100.0 * (max_target_shaft / min_knit_shaft - 1.0), 2)
    j1506_roll_strain = round(100.0 * (72.77 / min_knit_shaft - 1.0), 2)

    hdr_c = svg['header_ease_claimed']['circ_pct'] if svg['header_ease_claimed'] else None
    hdr_ok = (hdr_c is not None and abs(hdr_c - mean_shaft_ease) <= 0.40)

    # Drape buckling check on shaft..ring16 (exclude extreme apex singularity y>102.7)
    d_rows = [r for r in rows if r['y_mcp_mm'] <= 102.65 and r['target_girth_smooth_mm']]
    s_arr = np.array([r['y_mcp_mm'] for r in d_rows], dtype=float)
    r_arr = np.array([r['target_girth_smooth_mm'] / (2.0 * math.pi) for r in d_rows], dtype=float)
    c_arr = np.array([r['svg_width_mm'] or r['json_knit_circ_mm'] for r in d_rows], dtype=float)
    drape_n = drape_mod.simulate_sleeve_drape(s_arr, r_arr, c_arr, axial_scale=1.0)

    return {
        'label': label,
        'target': target_label,
        'station_count': len(rows),
        'svg_audit': svg,
        'pdf_vs_svg_1to1': pdf_vs_svg,
        'header_label_audit': {'claimed_circ_pct': hdr_c, 'measured_mean_shaft_ease_pct': mean_shaft_ease, 'consistent': hdr_ok},
        'shaft_summary': {
            'weft_ease_min_max_pct': [min(r['weft_ease_pct'] for r in shaft_rows), max(r['weft_ease_pct'] for r in shaft_rows)],
            'mean_ease_pct': mean_shaft_ease,
            'positive_slack_rings': [r['ring'] for r in shaft_rows if r['weft_ease_pct'] > 0.0],
        },
        'tip_summary_y89p6_to_102p6': {
            'weft_ease_min_max_pct': [min(r['weft_ease_pct'] for r in tip_rows), max(r['weft_ease_pct'] for r in tip_rows)],
            'weft_strain_min_max_pct': [min(r['weft_strain_pct'] for r in tip_rows), max(r['weft_strain_pct'] for r in tip_rows)],
            'max_abs_svg_minus_json_mm': round(max(abs(r['svg_minus_json_mm']) for r in tip_rows if r['svg_minus_json_mm'] is not None), 3),
            'positive_slack_tip_rings': [r['ring'] for r in tip_rows if r['weft_ease_pct'] > 0.0],
        },
        'donning_allowances': {
            'max_target_shaft_girth_mm': round(max_target_shaft, 3),
            'min_knit_shaft_circ_mm': round(min_knit_shaft, 3),
            'peak_donning_weft_strain_pct': donning_peak_strain,
            'j1506_barrel_roll_strain_pct': j1506_roll_strain,
        },
        'drape_neutral': drape_n,
        'stations': rows,
    }


def main():
    ap = argparse.ArgumentParser(description='Independent knit90 (form74 + passive_true_cuff80) audit with swapped-form rejection & knit81/76 negative controls.')
    ap.add_argument('--knit90', required=True, type=Path)
    ap.add_argument('--knit81', required=True, type=Path)
    ap.add_argument('--knit76', required=True, type=Path)
    ap.add_argument('--form74', required=True, type=Path)
    ap.add_argument('--true-cuff', required=True, type=Path)
    ap.add_argument('--base91', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    ds_spec = importlib.util.spec_from_file_location('drape_sim', str(Path(__file__).resolve().parent / 'drape_sim.py'))
    drape_mod = importlib.util.module_from_spec(ds_spec); ds_spec.loader.exec_module(drape_mod)

    # Load form74 in middle_mcp local frame
    fm = json.loads((args.form74 / 'manifest.json').read_text())
    form_mesh = trimesh.load(str(args.form74 / 'dressing_form_middle.stl'), force='mesh')
    form_mesh.apply_transform(np.array(fm['stl_to_middle'], dtype=float))

    # Load actual passive true-cuff80 middle hardware in middle_mcp local frame
    sys.path.insert(0, str(args.base91))
    import slim.profile as P_SLIM
    T_w2m = np.linalg.inv(P_SLIM.frames()['middle_mcp'])
    sc = trimesh.load(str(args.true_cuff / 'assembled_neutral.glb'))
    S_mm = np.diag([1000.0, 1000.0, 1000.0, 1.0])
    pas_mid_meshes = []
    for node in sorted(sc.graph.nodes_geometry):
        if not (node.startswith('middle_') or node == 'passive_middle_tip'):
            continue
        T, gname = sc.graph[node]
        m = sc.geometry[gname].copy()
        m.apply_transform(T)
        m.apply_transform(S_mm)
        m.apply_transform(T_w2m)
        pas_mid_meshes.append(m)

    # 1. Matched pairs (expected PASS)
    m_form = evaluate_pattern_on_target(args.knit90, 'middle_trial_p58', 'kit_manifest.json', [form_mesh], 'form74_stl', drape_mod, 'knit90_form74_on_form74')
    m_pas = evaluate_pattern_on_target(args.knit90 / 'passive_true_cuff80', 'passive_middle_p58', 'passive_manifest.json', pas_mid_meshes, 'passive_true_cuff80_hw', drape_mod, 'knit90_passive_on_passive')

    # 2. Swapped-form negative controls (MUST REJECT!)
    sw_f_on_p = evaluate_pattern_on_target(args.knit90, 'middle_trial_p58', 'kit_manifest.json', pas_mid_meshes, 'passive_true_cuff80_hw', drape_mod, 'swapped_form74_pattern_on_passive_hw')
    sw_p_on_f = evaluate_pattern_on_target(args.knit90 / 'passive_true_cuff80', 'passive_middle_p58', 'passive_manifest.json', [form_mesh], 'form74_stl', drape_mod, 'swapped_passive_pattern_on_form74_stl')

    # 3. Retained legacy negative controls (MUST STILL FAIL!)
    nc_81 = evaluate_pattern_on_target(args.knit81, 'middle_trial_p58', 'kit_manifest.json', [form_mesh], 'form74_stl', drape_mod, 'negctrl_knit81_on_form74')
    nc_76 = evaluate_pattern_on_target(args.knit76, 'middle_trial_p58', 'kit_manifest.json', [form_mesh], 'form74_stl', drape_mod, 'negctrl_knit76_on_form74')

    report = {
        'schema': 'hand20.knit_fit92_audit.v4',
        'scope': 'Independent 1:1 SVG+PDF audit of knit90 (form74 + passive_true_cuff80), swapped-form rejection, and knit81/knit76 negative controls. Cold sleeve only; no forced equal seam lengths; no production/heat or yarn force/fatigue claims; zero host/snapshot paths.',
        'fdm_actual_vs_proxy_claims': {
            'actual_cad_geometry_measured': [
                'form74 dressing_form_middle.stl (cold PETG jig geometry)',
                'true-cuff80 assembled_neutral.glb middle finger links, passive_middle_tip, and flush M3 joint fasteners',
                'knit90 emitted 1:1 SVG, A4 PDF, and Letter PDF vector contours',
            ],
            'unproved_or_proxy_excluded': [
                'Physical PETG print shrinkage, surface roughness, and knit-on-PETG donning friction (not printed/tested)',
                'Real yarn tensile modulus, seam peel strength, and cyclic fatigue (not measured)',
                'slim_cuff_tongue_dryfit (proxy stand-in for glove cuff) and stand (stationary mount)',
            ],
        },
        'inputs_sha256': {
            'knit90_form74_svg': hashlib.sha256((args.knit90 / 'middle_trial_p58_1to1.svg').read_bytes()).hexdigest(),
            'knit90_form74_a4_pdf': hashlib.sha256((args.knit90 / 'middle_trial_p58_A4.pdf').read_bytes()).hexdigest(),
            'knit90_form74_letter_pdf': hashlib.sha256((args.knit90 / 'middle_trial_p58_LETTER.pdf').read_bytes()).hexdigest(),
            'knit90_passive_svg': hashlib.sha256((args.knit90 / 'passive_true_cuff80' / 'passive_middle_p58_1to1.svg').read_bytes()).hexdigest(),
            'knit90_passive_a4_pdf': hashlib.sha256((args.knit90 / 'passive_true_cuff80' / 'passive_middle_p58_A4.pdf').read_bytes()).hexdigest(),
            'knit90_passive_letter_pdf': hashlib.sha256((args.knit90 / 'passive_true_cuff80' / 'passive_middle_p58_LETTER.pdf').read_bytes()).hexdigest(),
            'form74_stl': hashlib.sha256((args.form74 / 'dressing_form_middle.stl').read_bytes()).hexdigest(),
            'true_cuff80_neutral_glb': hashlib.sha256((args.true_cuff / 'assembled_neutral.glb').read_bytes()).hexdigest(),
        },
        'matched_knit90_form74': m_form,
        'matched_knit90_passive': m_pas,
        'swapped_form74_on_passive': sw_f_on_p,
        'swapped_passive_on_form74': sw_p_on_f,
        'negctrl_knit81': nc_81,
        'negctrl_knit76': nc_76,
    }
    rep_p = out_dir / 'knit_fit92_report.json'
    rep_p.write_text(json.dumps(report, indent=2))
    print(f'Wrote {rep_p}')
    for nm, r in (
        ('MATCH_form74', m_form), ('MATCH_passive', m_pas),
        ('SWAP_f_on_p', sw_f_on_p), ('SWAP_p_on_f', sw_p_on_f),
        ('NEG_knit81', nc_81), ('NEG_knit76', nc_76),
    ):
        ab = r['svg_audit']['apex_seam_balance']
        clk = r['svg_audit']['clocking_by_station'].get('root', {}).get('max_clocking_angle_deg')
        print(f"[{nm:13s}] shaft={r['shaft_summary']['weft_ease_min_max_pct']} tip={r['tip_summary_y89p6_to_102p6']['weft_ease_min_max_pct']} "
              f"tuck={ab['palmar_eased_tuck_pct']:+.2f}% kink={ab['max_cap_kink_deg']}deg clk={clk}deg "
              f"don={r['donning_allowances']['peak_donning_weft_strain_pct']}% lift={r['drape_neutral']['root_max_lift_mm']}mm")


if __name__ == '__main__':
    main()
