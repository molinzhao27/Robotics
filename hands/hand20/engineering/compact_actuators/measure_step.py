"""Check a downloaded K1406 STEP against actuators.json. Needs CadQuery, takes ~10 s.

    python measure_step.py path/to/mosrac-k1406-motor-catalog.step

The vendor file is not stored here. Download link and hash are in actuators.json.
"""
import json
import sys
from pathlib import Path

import cadquery as cq

k = json.loads((Path(__file__).parent / 'actuators.json').read_text())['actuators']['K1406']
solids = cq.importers.importStep(sys.argv[1]).solids().vals()
b = cq.Compound.makeCompound(solids).BoundingBox()
got = {'length': b.xlen, 'depth': b.ylen, 'width': b.zlen}
want = {'length': k['behind'] + k['head'], 'depth': k['depth'], 'width': k['width']}
for name in want:
    print(f'{name:7} STEP {got[name]:7.3f}  drawing {want[name]:6.2f}')
sys.exit(any(abs(got[n] - want[n]) > .02 for n in want))
