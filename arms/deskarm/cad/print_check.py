"""Look for islands that begin in free space at the intended layer height.

For the Talon snaps, re-slice the 3MF files and verify the support interfaces.
This cannot predict adhesion, shrinkage, bridging or printed tolerances.
"""

from __future__ import annotations

from argparse import ArgumentParser

import numpy as np

from deskarm.geometry import ROOT

from .support_check import SNAPS, verify
from .verify import solid


def scan(height=0.20):
    if not 0.05 <= height <= 0.40:
        raise ValueError("Expected a layer height from 0.05 to 0.40 mm")
    total = 0
    failures = []
    supported = {}
    paths = sorted((ROOT / "print/stl").glob("*.stl"))
    for path in paths:
        model = solid(path)
        # Sample the layer midpoint. Nudge the section off coplanar facets.
        samples = np.arange(height / 2 + 0.0001, model.bounding_box()[5], height)
        previous = model.slice(float(samples[0]))
        if previous.is_empty():
            failures.append((path.name, 0, "empty first layer"))
        for z in samples[1:]:
            layer = model.slice(float(z))
            # A bridge may overhang. It must still connect to a path which
            # overlaps the preceding slice. Ignore sub-bead numerical specks.
            for region in layer.decompose():
                if region.area() > 0.10 and (region ^ previous).area() < 0.01:
                    if (
                        path.stem in SNAPS
                        and path.stem not in supported
                        and 5 < region.area() < 6
                        and height == 0.2
                    ):
                        x0, y0, x1, y1 = region.bounds()
                        supported[path.stem] = np.array([(x0 + x1) / 2, (y0 + y1) / 2, z])
                    else:
                        failures.append((path.name, round(float(z), 3), round(region.area(), 3)))
            previous = layer
        total += len(samples)
    print(
        f"{len(paths)} STLs, {total} slices at {height:.2f} mm, {len(failures)} unresolved starts above the first layer."
    )
    if failures:
        raise ValueError(failures)
    return total, supported


def audit(height=0.20):
    total, supported = scan(height)
    if height == 0.2:
        verify(supported)
    return total


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--height", type=float, default=0.2)
    audit(parser.parse_args().height)
