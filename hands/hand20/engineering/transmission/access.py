"""Report straight driver access in a bare neutral mechanism (mm).

From hand20: python -m engineering.transmission.access
The check covers the insertion path and blade only. It does not certify an
assembly sequence, tip fit, handle clearance, harness flex or service access.
"""
from __future__ import annotations

from argparse import ArgumentParser

import cadquery as cq

from handcad.assembly import collect
from handcad.core import place
from handcad.skeleton import JOINTS, drive_frame
from handcad.transmission import HOLES, SEAT_X


def overlaps(a, b):
    return all(getattr(a, axis+'min') < getattr(b, axis+'max') and
               getattr(b, axis+'min') < getattr(a, axis+'max') for axis in 'xyz')


def audit(parts):
    """Return exact solid obstructions grouped by screw and installation stage."""
    items = [(p, p.shape.BoundingBox()) for p in parts]
    hits = {}
    for joint in JOINTS:
        frame = drive_frame(joint)
        for i, (y, z) in enumerate(HOLES, 1):
            key = f'{joint}_rotor_screw_{i}'
            tool = place(cq.Solid.makeCylinder(1.5, 40, (SEAT_X, y, z), (1, 0, 0)), frame)
            bounds = tool.BoundingBox()
            for part, box in items:
                if part.name == key or not overlaps(bounds, box):
                    continue
                overlap = tool.intersect(part.shape).Volume()
                if overlap > 1e-6:
                    stage = 'same link' if part.link == joint else 'other link'
                    hits.setdefault(key, []).append((stage, part.name, overlap))
    return hits


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--drives-only', action='store_true',
                        help='screen only the drives and their moving couplings')
    args = parser.parse_args()
    modules = ('drives', 'transmission')
    if not args.drives_only:
        modules += ('fingers', 'thumb', 'palm')
    parts = collect(modules=modules)
    hits = audit(parts)
    for screw, obstacles in hits.items():
        for stage, name, volume in obstacles:
            print(f'{screw}  {stage}  {name}  {volume:.4f} mm^3')
    print(f'{len(hits)} of {len(HOLES) * len(JOINTS)} lanes obstructed in {modules}')
    if any(stage == 'same link' for rows in hits.values() for stage, _, _ in rows):
        raise SystemExit('Inspect same-link obstructions before releasing the arm design')


if __name__ == '__main__':
    main()
