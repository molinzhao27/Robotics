"""Independent triangle-solid checks of assembled motion, including fastener head proxies."""

from __future__ import annotations

import json
from functools import lru_cache

import numpy as np
from manifold3d import Manifold, Mesh64

from deskarm.geometry import (
    ROOT,
    frames,
)

from .dynamics import mesh


@lru_cache(None)
def solid(source):
    m = mesh(source)
    result = Manifold(
        Mesh64(
            vert_properties=np.asarray(m.vertices, order="C", dtype=np.float64),
            tri_verts=np.asarray(m.faces, order="C", dtype=np.uint64),
        )
    )
    if result.volume() <= 0 or not m.is_volume:
        raise ValueError(f"invalid mesh {source}")
    return result


class Check:
    def __init__(self):
        self.info = json.loads((ROOT / "sim/parts.json").read_text())
        self.shapes = [solid(p["file"]).transform(np.array(p["pose"])[:3]) for p in self.info]
        self.names = [p["body"] + "/" + p["name"] for p in self.info]
        self.group = np.array([p["body"] for p in self.info])
        self.different = self.group[:, None] != self.group[None, :]

    def overlaps(self, q, static=False):
        return self.overlaps_at(frames(q), static)

    def overlaps_at(self, f, static=False):
        """Check the actual recorded body transforms."""
        moved = [s.transform(f[b][:3]) for b, s in zip(self.group, self.shapes)]
        bounds = np.array([s.bounding_box() for s in moved])
        lo, hi = bounds[:, :3], bounds[:, 3:]
        candidates = np.all(
            np.minimum(hi[:, None], hi[None, :]) - np.maximum(lo[:, None], lo[None, :]) > 0.0001,
            axis=2,
        )
        if not static:
            candidates &= self.different
        pairs = np.argwhere(np.triu(candidates, 1))
        errors = {}
        for i, j in pairs:
            cm = (moved[i] ^ moved[j]).volume()
            if cm > 0.02:
                errors[(self.names[i], self.names[j])] = round(cm, 4)
        for i in np.where((lo[:, 2] < -0.02) & (self.group != "base"))[0]:
            errors[(self.names[i], "desk")] = round(-lo[i, 2], 4)
        return errors


def poses():
    from .reach_check import STATIC, workspace

    yield from STATIC
    yield from workspace()


def main():
    check = Check()
    failures = 0
    for i, (name, q) in enumerate(poses()):
        hits = check.overlaps(q, static=i == 0)
        if hits:
            failures += 1
            print(name, hits, flush=True)
    print(f"{i + 1} poses, {failures} with intersections above tolerance")
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
