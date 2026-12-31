"""Replay only the isolated local cutter delta on the original held native solids."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq


def require(test, label):
    if not test:
        raise ValueError(label)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load(path, pin):
    require(digest(path)==pin, 'wrong input '+path.name)
    s=cq.Shape.importBrep(str(path))
    require(s.isValid(), 'invalid '+path.name)
    return s


def replay(native, package):
    """Return a single cap in the original local frame. Never touch the native masters."""
    pins=json.loads(Path(__file__).with_name('pins.json').read_text())
    seat=json.loads((package/'proof'/'seat.json').read_text())
    tool=load(package/'geometry'/'tools_local.brep',seat['files']['tools_local.brep'])
    cap,nail=[load(native/n,pins['native/'+n]) for n in
              ('plate_thumb_ip_shell.brep','plate_thumb_ip_nail.brep')]
    require(len(tool.Solids())==2 and len(nail.Solids())==len(cap.Solids())==1,'inventory')
    new=cap.Solids()[0].cut(*tool.Solids())
    require(new.isValid() and len(new.Solids())==1,'cut')
    new=new.Solids()[0]
    gap=nail.distance(new)
    require(abs(gap-seat['exact']['closest']['mm'])<.0001,'unexpected gap')
    for result in (new.cut(cap),nail.intersect(new)):
        require(result.isValid() and not result.Solids(),'addition or contact')
    print('Single valid cap, no additions or nail overlap. Dry clearance in mm',gap)
    return new


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('native_pair_dir',type=Path)
    parser.add_argument('package',type=Path)
    parser.add_argument('new_file',type=Path)
    a=parser.parse_args()
    require(a.new_file.suffix=='.brep' and not a.new_file.exists(),'new output required')
    candidate=replay(a.native_pair_dir,a.package)
    # Exclusive creation also prevents accidentally overwriting a production file.
    import io
    stream=io.BytesIO()
    candidate.exportBrep(stream)
    with a.new_file.open('xb') as f:
        f.write(stream.getvalue())
