"""Quick CPU software visual proofs for the 5-tip swept passive companion kit."""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'
for p in (str(MOCKUP), str(HAND20)):
    if p not in sys.path:
        sys.path.insert(0, p)

from qualification.passive_tips import cad as PC, export as PE
import export as ME
import fist as MF
import guide as MG
import render as MR
from slim import profile as P


def _font(size: int):
    for f in ('/System/Library/Fonts/Helvetica.ttc', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def render_tips(out_dir: Path):
    """Side and dorsal views of all 5 swept companion tips."""
    k = PE.kit()
    top_row, bot_row = [], []
    for d in PC.DIGITS:
        r = k[d]
        col = '#7FB2C9' if d == 'thumb' else '#ECE7DC'
        for row_list, direction, up, tag in (
            (top_row, (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), f'{d} side'),
            (bot_row, (0.0, -0.25, 1.0), (0.0, 1.0, 0.0), f'{d} dorsal'),
        ):
            s = MG.Shot(MR.view(direction, up), (240, 220), 4.6)
            s.add(r['v'], r['f'], col)
            row_list.append(s.finish(tag))
    w, h = sum(im.width for im in top_row), top_row[0].height * 2
    canvas = Image.new('RGB', (w, h), 'white')
    for r_i, row_list in enumerate((top_row, bot_row)):
        x = 0
        for im in row_list:
            canvas.paste(im, (x, r_i * top_row[0].height))
            x += im.width
    p = out_dir / 'proof_tips.png'
    canvas.save(p, optimize=True)
    print(p.name, canvas.size)


def render_poses(out_dir: Path):
    """Exact passive fit hand mounted with the 5 swept companion tips across key poses."""
    mk, tk = ME.kit(), PE.kit()
    tip_by_link = {r['link']: r for r in tk.values()}
    views = [
        ('neutral', (0.0, 0.0, 1.0), 'Neutral (back)'),
        ('hero', (-0.75, 0.15, 0.65), 'Hero'),
        ('pinch_index', (-0.8, 0.25, -0.55), 'Pinch index (p58)'),
        ('pinch_little', (-0.65, 0.2, -0.72), 'Pinch little (p58)'),
        (MF.STEPS[-1][1], (-0.62, 0.12, -0.78), 'Manual near-fist'),
    ]
    ims = []
    for pose, direction, title in views:
        s, F = MG.Shot(MR.view(direction, (0.0, 1.0, 0.0)), (320, 440), 1.9), P.frames(pose)
        for n, r in mk.items():
            if n.endswith('short') or n in ('stand', 'gauge') or n.endswith('_4_tip'):
                continue
            s.part(n, F[r['link']])
        for link, r in tip_by_link.items():
            m = PE.as_mesh(r, F[link])
            s.add(m.vertices, m.faces, '#4E8CA8' if link == 'thumb_ip' else '#D96B27')
        ims.append(s.finish(title))
    MG.row(ims, out_dir / 'proof_poses.png')


def render_plate(out_dir: Path):
    """Kobra X one-plate layout (upright, 18 mm part spacing, 6 mm brim room)."""
    k = PE.kit()
    pos = PE.pack_row(k)
    s = MG.Shot(MR.view((-0.15, -0.65, 0.75), (0.0, 1.0, 0.0)), (720, 460), None, (20, 40))
    for d, (x, y) in pos.items():
        m = PE.print_mesh(k[d])
        col = '#7FB2C9' if d == 'thumb' else '#F0A34A'
        s.add(m.vertices + (x - 130.0, y - 130.0, 0.0), m.faces, col)
    bed = trimesh.creation.box((220.0, 110.0, 0.4)).apply_translation((0.0, 0.0, -0.25))
    s.add(bed.vertices, bed.faces, '#C9CED2')
    im = s.finish('plate_passive_tips.3mf (upright, 18 mm gap, use 6 mm brim, no supports)')
    p = out_dir / 'proof_plate.png'
    im.save(p, optimize=True)
    print(p.name, im.size)


def render_curve(out_dir: Path):
    """2D medial (x=0) black-curve comparison: middle.csv vs swept tip vs old mockup tip."""
    ref_path = HAND20 / 'verification' / 'fingertips' / 'data' / 'middle.csv'
    rows = list(csv.DictReader(ref_path.open()))
    ys = np.array([float(r['y_mm']) for r in rows])
    zd = np.array([float(r['z_dorsal_mm']) for r in rows])
    zp = np.array([float(r['z_palmar_mm']) for r in rows])

    W, H = 760, 420
    im = Image.new('RGB', (W, H), 'white')
    dr = ImageDraw.Draw(im)
    y_min, y_max, z_min, z_max = 8.0, 27.5, -10.5, 10.5
    px = lambda y: 65 + (y - y_min) / (y_max - y_min) * (W - 95)
    pz = lambda z: H - 55 - (z - z_min) / (z_max - z_min) * (H - 95)

    # Grid
    for y in range(10, 27, 2):
        dr.line([(px(y), pz(z_min)), (px(y), pz(z_max))], fill='#ECECEC', width=1)
        dr.text((px(y) - 8, H - 45), str(y), fill='#555', font=_font(13))
    for z in range(-10, 11, 2):
        dr.line([(px(y_min), pz(z)), (px(y_max), pz(z))], fill='#ECECEC', width=1)
        dr.text((25, pz(z) - 7), f'{z:+d}', fill='#555', font=_font(13))
    dr.rectangle([px(y_min), pz(z_max), px(y_max), pz(z_min)], outline='#888', width=1)

    def draw_mesh_slice(m: trimesh.Trimesh, color: str, width: int):
        sec = m.section(plane_origin=[0.0, 0.0, 0.0], plane_normal=[1.0, 0.0, 0.0])
        for e in sec.entities:
            pts = e.discrete(sec.vertices)
            seg = [(px(p[1]), pz(p[2])) for p in pts if p[1] >= 10.0]
            if len(seg) > 1:
                dr.line(seg, fill=color, width=width)

    draw_mesh_slice(ME.as_mesh(ME.kit()['middle_4_tip']), '#B0B7BE', 3)
    draw_mesh_slice(PE.as_mesh(PE.kit()['middle']), '#D96B27', 4)
    ref_d = [(px(y), pz(z)) for y, z in zip(ys, zd) if y >= 12.0]
    ref_p = [(px(y), pz(z)) for y, z in zip(ys, zp) if y >= 12.0]
    dr.line(ref_d, fill='#111111', width=2)
    dr.line(ref_p, fill='#111111', width=2)

    dr.text((65, 10), 'Middle fingertip medial profile (x=0): Panel A black curve vs swept passive tip vs old mockup', fill='#222', font=_font(16))
    for i, (col, lbl) in enumerate((('#111111', 'Approved Panel A black curve (middle.csv)'),
                                    ('#D96B27', 'New swept passive tip (passive_middle_tip, +0.14 mm nail)'),
                                    ('#B0B7BE', 'Old passive mockup capsule (middle_4_tip)'))):
        y0 = 335 + i * 22
        dr.line([(80, y0 + 7), (112, y0 + 7)], fill=col, width=4)
        dr.text((120, y0), lbl, fill='#222', font=_font(13))
    p = out_dir / 'proof_curve.png'
    im.save(p, optimize=True)
    print(p.name, im.size)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    out = ap.parse_args().out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    render_tips(out)
    render_poses(out)
    render_plate(out)
    render_curve(out)
