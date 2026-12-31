"""Bind the two held articles to the exact neutral release and its manufacturing authority."""
from importlib.metadata import version

import numpy as np
from handcad.core import place
from handcad.export_mesh import write_stl
from slim import mechanical_digits as md
from slim.architecture import motion_sources

from audit8d import FROZEN_REVISION, stock_context, PAIR, NAIL, CAP, STAMP, PINS, SKELETON, check, material, one, read, sha


def controls(pair):
    hit = material(pair[NAIL].intersect(pair[CAP]))
    check(hit['solids'] == 2, 'two distal defects required')
    for r, x in zip(hit['regions'], (-.30250, 1.41271)):
        x0, y0, z0 = r['box_mm'][0]
        check(abs(r['mm3'] - .00695326) < 1e-6 and abs(x0 - x) < .001 and
              abs(y0 - 27.32206) < .001 and abs(z0 - 4.23) < .001, 'different nail seat')
    return hit


def run(j):
    for key in PINS:
        j.input(key)
    context = stock_context(j.manifest)
    table = motion_sources.table(j.source)
    check(table == j.manifest['sources_sha256'], 'unmatched Plate source table')
    for key, src in [('program', 'waypoints'), ('contacts', 'contacts')]:
        check(sha(j.source/'slim'/'reach'/'results'/(src+'.json')) == PINS[key], key)
    bank = read(j.path('source/slim/wiring/summary.json'))
    check(bank['stamp'] == STAMP and bank['sources']['skeleton_sha256'] == SKELETON
          and bank['sources']['profile_sha256'] == table['slim/architecture/profile.json'], 'wire bank')
    working = read(j.path('working/manifest.json'))
    check(len(working['parts']) == 416 and not {p['name'] for p in working['parts']}.intersection(PAIR)
          and working['skeleton_sha256'] == SKELETON, 'working hand inventory')
    registration = read(j.path('owner/projects.json'))
    kit = '8d-thumb-asymmetric-trial'
    book = read(j.path('print_register'))
    entry = book['kits'][kit]
    archived = {k['path']: k['sha256'] for k in read(j.path('library/MANIFEST.json'))['files']}
    check(entry['action']=='hold' and len(entry['files']) == 2 and
          registration['library_manifest_sha256'] == book['inputs']['library_manifest'] ==
          PINS['library/MANIFEST.json'], '8d registry')
    for key, val in book['inputs']['geometry'].items():
        check(table[key] == val, key)
    ref = read(j.path('owner/local.json'))
    check(ref['plate_manifest_sha256'] == registration['plate_manifest_sha256'] ==
          PINS['plate/manifest.json'], 'sources disagree')
    replay = controls({n: j.native(n) for n in PAIR})
    check(abs(replay['mm3'] - ref['exact']['nail and cap']['overlap_mm3']) < 1e-8, 'owner control')
    rebuilt, rows = {}, {}
    for part in md._thumb_ip_parts():
        name = part.name
        row = j.parts[name]
        project = registration['parts'][name]
        path = project['file']
        check(part.link == 'thumb_ip' and path in [kit+'/'+v for v in entry['files']]
              and archived[path] == registration['files_sha256'][path] == PINS['library/'+path], name)
        check(ref['parts'][name]['world_from_local'] == j.F.tolist(), 'local registration')
        local = place(part.shape, np.linalg.inv(j.F))
        rebuilt[name] = one(local, name)
        stats = write_stl(j.work/(name+'.stl'), local, part.shape.Volume(1e-6), True, j.F)
        brep = j.work/(name+'.brep')
        local.exportBrep(str(brep))
        check(stats['stl_sha256'] == row['stl_sha256'] == sha(j.stl(name)) ==
              project['local_sha256'] == ref['parts'][name]['production_sha256'], 'mesh regression '+name)
        check(sha(brep) == PINS['native/'+name+'.brep'], 'native regression '+name)
        rows[name] = dict(stl_sha256=stats['stl_sha256'], native_sha256=sha(brep),
                          triangles=stats['triangles'], archive_project=path,
                          material=row['material'], color=row['color'], world_from_local=j.F,
                          volume_mm3=part.shape.Volume(1e-6), archive_faces=project['project_faces'])
        print(name, 'identical BRep and STL', stats['triangles'])
    repeated = controls(rebuilt)
    check(abs(repeated['mm3']-replay['mm3'])<1e-8, 'reproduction')
    print('Original intersection', repeated['mm3'])
    j.save('baseline', dict(frozen_trial_revision=FROZEN_REVISION, stock=context,
                            program='R120 L8', skeleton=SKELETON, wire_bank=STAMP,
                            working_416_includes_pair=False, article='optional Plate 443 8d',
                            parts=rows, pins=PINS, plate_source_table=table,
                            kit=entry, native_common=replay, rebuilt_common=repeated,
                            software={k: version(k) for k in ('cadquery','cadquery-ocp','numpy',
                                                             'trimesh','manifold3d','python-fcl','shapely')}))
