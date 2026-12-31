"""Export the revised distal joint. Each job is separate, so fingers and poses can run side by side.

    python -m contour.fork_revision.build parts little --out OUT          # STEP, BREP and mesh, DIP frame
    python -m contour.fork_revision.build glb neutral --base GLB_DIR --out OUT
    python -m contour.fork_revision.build step neutral --base STEP_DIR --out OUT
    python -m contour.fork_revision.build coupon little --out OUT        # plastic fit test

`--base` is an existing 399-part build and is only read. Twelve parts change: distal_fork, distal_tip and tip_screw
on each finger. Names, count and every other part stay the same. The parts list is written by `contour.fork_revision.bom`.
"""
from __future__ import annotations
import argparse, json
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh
from .form import F, FINGERS
from . import parts as P
from .bom import SWAP
from .walls import measure, mesh, screen_finger, seat, stack

POSES = ('neutral', 'rest', 'graceful', 'fist', 'pinch_index')
TO_GLTF = np.array([[.001, 0, 0, 0], [0, 0, .001, 0], [0, -.001, 0, 0], [0, 0, 0, 1.]])


def placement(d, pose): return F.frames(pose)[f'{d}_dip'] @ F.embed(d)


def do_parts(d, out):
    (out / 'step').mkdir(parents=True, exist_ok=True); (out / 'brep').mkdir(exist_ok=True); (out / 'mesh').mkdir(exist_ok=True); info = {}
    for n, make in P.PARTS.items():
        s = make(d).val(); name = f'metal_{d}_{n}'; s = s.Solids()[0]
        assert s.isValid() and len(make(d).val().Solids()) == 1, name
        cq.exporters.export(cq.Workplane(obj=s), str(out / 'step' / f'{name}.step')); s.exportBrep(str(out / 'brep' / f'{name}.brep'))
        m = mesh(s, .02, .12); assert m.is_watertight and m.volume > 0, name
        m.export(out / 'mesh' / f'{name}.stl'); b = m.bounds.T.ravel()
        info[name] = dict(volume_mm3=round(s.Volume(), 2), bbox=b.round(3).tolist())
    (out / f'parts_{d}.json').write_text(json.dumps(dict(parts=info, walls=measure(d), screw_stack=stack(), seat=seat(*(cq.Shape.importBrep(str(out / 'brep' / f'metal_{d}_{n}.brep')) for n in ('distal_tip', 'tip_screw', 'distal_fork'))), load_screen_10N=screen_finger(d, info[f'metal_{d}_distal_tip']['bbox'][3])), indent=1)); print(d, info)


def do_glb(pose, base, out):
    src = trimesh.load(base / f'contour_fitted_{pose}.glb', force='scene'); new = trimesh.Scene(); T = {}
    assert len(src.graph.nodes_geometry) == 399 and set(SWAP) <= set(src.graph.nodes_geometry)
    for node in sorted(src.graph.nodes_geometry):
        W, g = src.graph[node]; m = src.geometry[g].copy()
        if node in SWAP:
            d, _ = SWAP[node]; T[node] = placement(d, pose); material = getattr(m.visual, 'material', None)
            m = trimesh.load(out / 'mesh' / f'{node}.stl'); m.apply_transform(TO_GLTF @ T[node]); W = np.eye(4)
            if m.volume < 0: m.invert()
            if material is not None: m.visual = trimesh.visual.TextureVisuals(material=material)
        new.add_geometry(m, node_name=node, geom_name=node, transform=W)
    (out / 'glb').mkdir(exist_ok=True); new.export(out / 'glb' / f'contour_fork_revision_{pose}.glb')
    (out / f'transforms_{pose}.json').write_text(json.dumps({k: np.round(v, 9).tolist() for k, v in T.items()}, indent=1)); print(pose, len(new.geometry))


def do_step(pose, base, out):
    from contour.tip_fit.assemble_step import _rigid_trsf, read_xcaf_named_colored_shapes as read
    items = read(base / f'contour_fitted_{pose}_complete399.step'); assert len(items) == 399; a = cq.Assembly(name=f'contour_fork_revision_{pose}'); hit = 0
    for name, s, col in items:
        if name in SWAP:
            d, _ = SWAP[name]; s = cq.Shape.importBrep(str(out / 'brep' / f'{name}.brep')); hit += 1
            if F.CONFIG['digits'][d]['side'] < 0: s = s.mirror('YZ')
            s = cq.Shape(s.wrapped.Moved(_rigid_trsf(F.frames(pose)[f'{d}_dip'])))
        a.add(s, name=name, color=col)
    assert hit == 12; (out / 'step').mkdir(exist_ok=True); a.export(str(out / 'step' / f'contour_fork_revision_{pose}_complete399.step')); print(pose, 'written')


def do_coupon(d, out):
    """Two plastic pieces to try the joint by hand: wider fits for a 0.4 mm nozzle and a 1.35 mm pilot. Not a load part."""
    q = out / 'fit_test'; q.mkdir(parents=True, exist_ok=True); box, cyl = P.box, P.cyl
    b = P.fork(d).intersect(box(-20, 20, 9.4, 40, -20, 20)).cut(P._tongue(P.SLOT_X + .10, P.SLOT_Y - .10, 20, P.SLOT_R + .1))
    b = b.intersect(box(-20, 20, 0, P.SPLIT, -20, 20).union(box(-P.NOSE_X + .1, P.NOSE_X - .1, 9, P.NOSE_END - .1, P.NOSE_LOW + .1, P.FLOOR)))
    b = b.union(cyl('Z', 1.2, .05, P.FLOOR, (0, P.SCREW_Y, 0))).cut(cyl('Z', .675, .05, 9, (0, P.SCREW_Y, 0)))
    b = cq.Workplane(obj=max(b.val().Solids(), key=lambda s: s.Volume()))
    for n, s in ((f'fit_test_{d}_block', b), (f'fit_test_{d}_cap', P.cap(d))):
        assert s.val().isValid(); cq.exporters.export(s, str(q / f'{n}.step')); m = mesh(s.val(), .02, .12); assert m.is_watertight, n; m.export(q / f'{n}.stl')
    print(d, 'fit test overlap', round(b.val().intersect(P.cap(d).val()).Volume(), 4))


def main():
    a = argparse.ArgumentParser(); a.add_argument('job', choices=('parts', 'glb', 'step', 'coupon')); a.add_argument('which', nargs='?'); a.add_argument('--base', type=Path); a.add_argument('--out', type=Path, required=True); o = a.parse_args()
    o.out.mkdir(parents=True, exist_ok=True)
    if o.job in ('parts', 'coupon'): dict(parts=do_parts, coupon=do_coupon)[o.job](o.which, o.out)
    else: dict(glb=do_glb, step=do_step)[o.job](o.which, o.base, o.out)


if __name__ == '__main__': main()
