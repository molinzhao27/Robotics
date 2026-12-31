"""Extract whole neutral STEP product records without loading the other 413 components."""
import hashlib
import mmap
import re

import cadquery as cq
import numpy as np
from handcad.core import place

from audit8d import PAIR, NAIL, CAP, PINS, box, check, material, read, sha
from baseline import controls


def subset(source, destination, expected):
    """For this pinned single-level AP214 assembly only. Preserve every referenced entity verbatim."""
    check(sha(source) == PINS['plate/assembly.step'], 'unexpected STEP layout')
    starts = b' = SHAPE_DEFINITION_REPRESENTATION('
    end = b" = PRODUCT_RELATED_PRODUCT_CATEGORY('part',"
    blocks = {}
    with source.open('rb') as stream, mmap.mmap(stream.fileno(), 0, access=mmap.ACCESS_READ) as db:
        root = db.find(b';', db.find(end))+1
        header = db[:root]+b'\n'
        chunks = [header]
        for number, name in expected:
            block_key = f" = NEXT_ASSEMBLY_USAGE_OCCURRENCE('{number}',".encode()
            ptr = db.find(block_key)
            check(ptr >= 0 and name.encode() in db[ptr:ptr+115], name+" occurrence")
            lo = db.rfind(b'\n#', 0, db.rfind(starts, 0, ptr))+1
            hi = db.find(b';', db.find(end, ptr))+1
            blk = db[lo:hi]
            check(b" = PRODUCT('"+name.encode()+b"'" in blk and blk.count(starts) == 1, name)
            blocks[name] = {'ordinal': number, 'bytes': len(blk),
                            'sha256': hashlib.sha256(blk).hexdigest()}
            chunks.append(blk+b'\n')
    # All placements and shared unit records in the original header are retained.
    # The omitted trailing color catalogue is immaterial to geometry.
    data = b''.join(chunks)+b'ENDSEC;\nEND-ISO-10303-21;\n'
    refs = set(re.findall(rb'#(\d+)', data))
    labels = re.findall(rb'^#(\d+) = ', data, re.MULTILINE)
    check(refs == set(labels) and len(refs) == len(labels), 'dangling STEP references')
    destination.write_bytes(data)
    return blocks


def run(j):
    expected = [(i, n) for i, (n, p) in enumerate(j.parts.items(), 1)
                if p['link'] in ('thumb_ip', 'thumb_mcp')]
    target = j.work/'plate_subassembly.step'
    blocks = subset(j.path('plate/assembly.step'), target, expected)
    imported = cq.Assembly.importStep(str(target), unit='MM')
    inv = np.linalg.inv(j.F)
    pair, inventory = {}, {}
    for shape, node, loc, color in imported:
        n = node.rsplit('/', 1)[-1]
        check(n in blocks and n not in inventory, n)
        placed = shape.moved(loc)
        row = j.parts[n]
        count = len(placed.Solids())
        dc = np.linalg.norm(np.asarray(placed.Center().toTuple())-row['center_mm'])
        dv = abs(placed.Volume(1e-6)-row['volume_mm3'])
        check(placed.isValid() and count == row['solids'] and dc < .01 and
              dv < max(.01, row['volume_mm3']*1e-4), n+' STEP mismatch')
        local = place(placed, inv)
        if n in PAIR:
            pair[n] = local
        path = j.work/(n+'.from_plate.brep')
        local.exportBrep(str(path))
        inventory[n] = dict(frame='thumb_ip', local_hash=sha(path),
                            center_error_mm=dc, volume_error_mm3=dv, solids=count,
                            box_mm=box(local), record=blocks[n], link=row['link'])
    check(inventory.keys() == blocks.keys(), 'STEP component selection')
    print(len(inventory), 'named parts', sum(r['solids'] for r in inventory.values()), 'valid solids')
    common = material(pair[NAIL].intersect(pair[CAP]))
    print('STEP common', common)
    check(common['solids'] == 2 and abs(common['mm3']-.01390652855)<2e-5, 'STEP control')
    for old, current in zip(read(j.proof/'baseline.json')['native_common']['regions'], common['regions']):
        check(np.allclose(old['box_mm'], current['box_mm'], atol=.001, rtol=0) and
              abs(old['mm3']-current['mm3']) < 1e-5, 'STEP interference identity')
    j.save('exchange', dict(source=PINS['plate/assembly.step'], subset_sha256=sha(target),
                            frame='thumb_ip', world_from_local=j.F, common=common, parts=inventory))


def load(j, name):
    meta = read(j.proof/'exchange.json')['parts'][name]
    path = j.work/(name+'.from_plate.brep')
    check(sha(path) == meta['local_hash'], 'exchange readback '+name)
    return cq.Shape.importBrep(str(path))
