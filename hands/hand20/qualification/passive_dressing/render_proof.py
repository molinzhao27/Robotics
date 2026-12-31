"""Quick CPU software proofs and exploded home-assembly figure for passive_dressing."""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'
for p in (str(MOCKUP), str(HAND20)):
    if p not in sys.path:
        sys.path.insert(0, p)

import cad as MC
import export as ME
import fist as MF
import guide as MG
import render as MR
from qualification.passive_dressing import build as DB, cuff as DC
from qualification.passive_tips import export as PE
from slim import profile as P


def render_exploded(out_dir: Path):
    """Exploded home-assembly instruction figure: palm, digits + swept tips, wrist, cuff shoe, screws."""
    mk, tk = ME.kit(), PE.kit()
    cuff_m = PE.mesh(DC.build_cuff_shoe())
    F = P.frames('neutral')
    s = MG.Shot(MR.view((-0.68, -0.38, 0.62), (0.0, 1.0, 0.0)), (1200, 760), None, (35, 55))

    # Palm at origin
    s.part('palm', F['palm'])
    # Wrist dropped -24 mm in Y, cuff shoe dropped -58 mm in Y
    s.part('wrist', F['palm'], (0.0, -24.0, 0.0))
    s.add(cuff_m.vertices + np.array([0.0, -58.0, 0.0]), cuff_m.faces, '#607280')

    # Digits slid out along their base axes + distal swept tips exploded +18 mm distally
    for d in ('index', 'middle', 'ring', 'little', 'thumb'):
        j0 = 'thumb_opposition' if d == 'thumb' else f'{d}_spread'
        base_off = F[j0][:3, 1] * 18.0
        for n, r in mk.items():
            if not n.startswith(d) or n.endswith('short') or n.endswith('_4_tip'):
                continue
            s.part(n, F[r['link']], base_off)
        tr = tk[d]
        tip_off = base_off + F[tr['link']][:3, 1] * 18.0
        tm = PE.as_mesh(tr, F[tr['link']])
        s.add(tm.vertices + tip_off, tm.faces, '#4E8CA8' if d == 'thumb' else '#E07A3E')

    # Cuff M3x16 screws shown below cuff shoe
    for sc in DC.cuff_screws(with_stand=False):
        bolt, nut = DB._cuff_screw_solids(sc)
        bm, nm = ME.mesh(bolt), ME.mesh(nut)
        s.add(bm.vertices + np.array([0.0, -82.0, 0.0]), bm.faces, '#5A6068')
        s.add(nm.vertices + np.array([0.0, -24.0, 0.0]), nm.faces, '#C9A227')

    s.note((-28.0, 175.0, 10.0), '1. Bench-build fingers & thumb with 5 swept tips (M3x16)', -25, -45)
    s.note((42.0, 62.0, 10.0), '2. Slide digits onto palm shelves (5x M3x12 from back)', 20, -20)
    s.note((34.0, -32.0, 0.0), '3. Bolt wrist to palm (2x M3x16)', 30, 10)
    s.note((34.0, -90.0, 0.0), '4. Bolt removable cuff shoe (4x M3x16, no glue/heat)', 30, 25)
    im = s.finish('Integrated 22-piece passive dressing mockup — home assembly order')
    p = out_dir / 'exploded_assembly.png'
    im.save(p, optimize=True)
    print(p.name, im.size)


def render_integrated_poses(out_dir: Path):
    """Complete 23-part integrated assembly (with 5 swept tips + cuff shoe) in neutral, hero, near-fist."""
    mk, tk = ME.kit(), PE.kit()
    cuff_m = PE.mesh(DC.build_cuff_shoe())
    views = [
        ('neutral', (0.0, 0.0, 1.0), '1. Neutral (back)'),
        ('hero', (-0.75, 0.15, 0.65), '2. Graceful hero'),
        (MF.STEPS[-1][1], (-0.62, 0.12, -0.78), '3. Staged near-fist'),
    ]
    ims = []
    for pose, direction, title in views:
        s, F = MG.Shot(MR.view(direction, (0.0, 1.0, 0.0)), (380, 480), 1.75), P.frames(pose)
        for n, r in mk.items():
            if n.endswith('short') or n in ('stand', 'gauge') or n.endswith('_4_tip'):
                continue
            s.part(n, F[r['link']])
        for d, r in tk.items():
            m = PE.as_mesh(r, F[r['link']])
            s.add(m.vertices, m.faces, '#4E8CA8' if d == 'thumb' else '#E07A3E')
        s.add(cuff_m.vertices, cuff_m.faces, '#607280')
        ims.append(s.finish(title))
    MG.row(ims, out_dir / 'integrated_poses.png')


def render_cuff_detail(out_dir: Path):
    """Close-up of passive_cuff_shoe bolted to wrist + Slim cuff_tongue() dry-fit + bed plate."""
    cuff_m = PE.mesh(DC.build_cuff_shoe())
    tongue_m = PE.mesh(DC.shifted_cuff_tongue())
    wrist_m = ME.as_mesh(ME.kit()['wrist'])

    a = MG.Shot(MR.view((-0.7, -0.35, 0.6), (0.0, 1.0, 0.0)), (440, 360), 4.5)
    a.add(wrist_m.vertices, wrist_m.faces, '#ECE7DC')
    a.add(cuff_m.vertices, cuff_m.faces, '#607280')
    a.add(tongue_m.vertices, tongue_m.faces, '#E07A3E')
    im_a = a.finish('Wrist + cuff shoe + Seam cuff_tongue dry-fit')

    pm = cuff_m.copy().apply_transform(DC.FLAT_DOWN)
    pm.apply_translation(-np.r_[pm.bounds.mean(0)[:2], pm.bounds[0, 2]])
    b = MG.Shot(MR.view((-0.25, -0.65, 0.72), (0.0, 1.0, 0.0)), (440, 360), 4.5)
    b.add(pm.vertices, pm.faces, '#607280')
    bed = trimesh.creation.box((90.0, 60.0, 0.4)).apply_translation((0.0, 0.0, -0.25))
    b.add(bed.vertices, bed.faces, '#C9CED2')
    im_b = b.finish('plate_passive_cuff.3mf (flat, no supports)')

    MG.row([im_a, im_b], out_dir / 'cuff_detail.png')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    out = ap.parse_args().out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    render_exploded(out)
    render_integrated_poses(out)
    render_cuff_detail(out)
