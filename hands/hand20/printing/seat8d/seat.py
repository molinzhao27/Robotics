"""Build and check an optional dry-fit replacement cap. Never modify the release."""
from dataclasses import asdict
import re

import cadquery as cq
import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from handcad.core import place
from handcad.export_step import write_step

from audit8d import CAP, NAIL, PAIR, box, check, closest, gap, material, one, sha
from exchange import load
from relief8d import Relief, relieved


def volume(s):
    """Use span integration for heavily trimmed lofts. The production integrator is less stable."""
    props = GProp_GProps()
    err = BRepGProp.VolumePropertiesGK_s(s.wrapped, props, 1e-9, True, True, False, False)
    check(0 <= err < 1e-6, ('integration failed', err))
    return dict(mm3=props.Mass(), reported_error=err)


def shared_faces(a, b):
    skin = cq.Compound.makeCompound(a.Faces()).intersect(cq.Compound.makeCompound(b.Faces()))
    check(skin.isValid(), 'skin common')
    return dict(area_mm2=skin.Area(), regions=[dict(mm2=f.Area(), extent_mm=box(f))
                                               for f in skin.Faces()])


def record(s):
    check(s.isValid() and len(s.Solids()) == 1, 'invalid body')
    return dict(box_mm=box(s), faces=len(s.Faces()), edges=len(s.Edges()), solids=1,
                volume=volume(s), release_quadrature_mm3=s.Volume(1e-6))


def assembly(j, items, name):
    scene = cq.Assembly(name='Plate8d_dry_fit')
    rows = []
    for key, shape in items.items():
        color = j.parts[key]['color']
        label = 'cap_8d_relief' if key == CAP else 'nail_8d_unchanged'
        scene.add(shape, name=label, color=cq.Color(color))
        rows.append(dict(name=label, solids=1, color=color, volume_mm3=shape.Volume(1e-6),
                         center_mm=shape.Center().toTuple()))
    return write_step(j.geo/name, scene, rows)


def standalone_step(shape, path):
    shape.exportStep(str(path))
    data = path.read_bytes()
    data, n = re.subn(rb"(FILE_NAME\('[^']*',')([0-9T:-]{19})'", rb"\g<1>1970-01-01T00:00:00'", data)
    check(n==1, 'STEP timestamp')
    path.write_bytes(data)
    return one(cq.importers.importStep(str(path)).val(), 'STEP readback')


def run(j):
    nail, stock = [j.native(k) for k in PAIR]
    p = Relief()
    cap, first, tip, step = relieved(stock, p)
    old_skin, test_skin, new_skin = (shared_faces(nail, s) for s in (stock, first, cap))
    print('Coincident face area, mm2', *(r['area_mm2'] for r in (old_skin, test_skin, new_skin)))
    check(abs(old_skin['area_mm2'] - 1.983319) < .0001 and
          abs(test_skin['area_mm2']-old_skin['area_mm2']) < 1e-6 and new_skin['area_mm2']==0,
          'coincident faces')
    control = dict(common=material(first.intersect(nail)), distance=closest(nail, first),
                   skin=test_skin)
    check(control['common']['solids'] == 0 and control['distance']['mm'] < 1e-6, 'tip-only control')
    clear = gap(nail, cap)
    print('Exact minimum air gap', clear['closest']['mm'])
    check(clear['closest']['mm'] > .012, 'seat contact')
    subset = material(cap.cut(stock))
    check(subset['solids'] == 0 and np.allclose(box(cap), box(stock), atol=1e-5, rtol=0),
          'assembled outer envelope changed')
    removed = stock.cut(cap)
    check(removed.isValid() and len(removed.Solids()) == 3, 'unexpected relief geometry')
    pieces = sorted(removed.Solids(), key=lambda s: tuple(box(s)[0, [1, 0]].round(3)))
    for i, s in enumerate(pieces):
        lo, hi = box(s)
        check(lo[1] > (24.3299 if i==0 else 27.10) and hi[1] < (24.3901 if i==0 else 27.5001)
              and lo[2] > (4.1499 if i==0 else 4.0899), 'unexpected cut extent')
    check(box(pieces[1])[1,0]<1. and box(pieces[2])[0,0]>1., 'centre land')
    delta = [record(s) for s in pieces]
    stock_info, cap_info, nail_info = map(record, [stock, cap, nail])
    v = sum(s['volume']['mm3'] for s in delta)
    closure = stock_info['volume']['mm3']-cap_info['volume']['mm3']-v
    check(0 < v < .4 and abs(closure) < .0001, 'volume reconciliation')
    print('Removed mm3', v, 'closure', closure)
    cap.exportBrep(str(j.geo/'cap_local.brep'))
    cq.Compound.makeCompound([tip, step]).exportBrep(str(j.geo/'tools_local.brep'))
    restored = one(cq.Shape.importBrep(str(j.geo/'cap_local.brep')), 'native readback')
    cutter = cq.Shape.importBrep(str(j.geo/'tools_local.brep'))
    check(cutter.isValid() and len(cutter.Solids()) == 2, 'cutters')
    replay = one(stock.cut(*cutter.Solids()), 'cutters replay')
    check(abs(volume(replay)['mm3'] - cap_info['volume']['mm3']) < 1e-4, 'tool replay volume')
    replay_match = [material(a.cut(b)) for a,b in ((replay,restored),(restored,replay))]
    check(not any(r['solids'] for r in replay_match), 'tool replay shape')
    step_cap = standalone_step(restored, j.geo/'cap_local.step')
    step_nail = load(j, NAIL)
    readback = dict(production_nail=gap(step_nail, step_cap), native_nail=gap(nail, step_cap),
                    replay_delta=replay_match, step_volume=volume(step_cap))
    check(abs(readback['step_volume']['mm3']-cap_info['volume']['mm3']) < .0002, 'STEP shape')
    models = {NAIL:nail, CAP:restored}
    exchanges = {}
    for filename, models_placed in [('pair_local.step', models),
                                     ('pair_neutral.step', {k:place(s,j.F) for k,s in models.items()})]:
        exchanges[filename] = assembly(j, models_placed, filename)
        a = cq.Assembly.importStep(str(j.geo/filename), unit='MM')
        shapes = {node.rsplit('/',1)[-1]: s.moved(loc) for s,node,loc,_ in a}
        exchanges[filename]['clearance'] = gap(shapes['nail_8d_unchanged'], shapes['cap_8d_relief'])
    files = {n:sha(j.geo/n) for n in ['cap_local.brep','tools_local.brep','cap_local.step',*exchanges]}
    j.save('seat', dict(frame='thumb_ip', world_from_local=j.F, parameters=asdict(p),
                        nail=nail_info, original_cap=stock_info, former_coincident_skin=old_skin,
                        distal_only_failed_control=control, new_cap=cap_info, new_skin=new_skin,
                        exact=clear, outside_original=subset, removed_regions=delta,
                        removed_mm3=v, closure_mm3=closure,
                        removed_pct=100*v/stock_info['volume']['mm3'],
                        readback=readback, assemblies=exchanges, files=files))
    print('Local and neutral STEP readback passed')
