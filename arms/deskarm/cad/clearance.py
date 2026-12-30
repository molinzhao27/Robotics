"""Inspect shell access, service clearance and relative pitch using the exported meshes.

Each sweep isolates one adjacent joint. This avoids confusing a remote wrist
hitting the deck with a cover clash at full elbow flexion.
"""

import numpy as np

from deskarm.geometry import HIGH, LOW, frames

from .verify import Check

COVERS = ("06_", "07_")


def audit():
    ck = Check()
    items = [(p["body"], p["name"], s) for p, s in zip(ck.info, ck.shapes)]
    # The links already include the walls. Test assembly with cad.link_check.
    from .link_check import inspect

    inspect()
    minima = {}
    pairs = [(2, "upper", "fore")]
    for index, prev, nxt in pairs:
        closest = (6.0, None)
        low, high = np.rint(np.degrees([LOW[index], HIGH[index]])).astype(int)
        for deg in range(low, high + 1):
            q = np.zeros(6)
            q[index] = np.radians(deg)
            f = frames(q)
            rel = np.linalg.inv(f[prev]) @ f[nxt]
            fixed = [(k, s) for b, k, s in items if b == prev]
            moving = [(k, s.transform(rel[:3])) for b, k, s in items if b == nxt]
            for k, part in fixed:
                for key, other in moving:
                    # The mounting disc and driver hardware are intended mates.
                    if not k.startswith((*COVERS, "09_socket")) or not key.startswith(COVERS):
                        continue
                    if disjoint(part, other, closest[0]):
                        continue
                    gap = part.min_gap(other, closest[0] + 0.0001)
                    if gap < closest[0]:
                        closest = (gap, (deg, k, key))
                        if gap < 1.0:
                            raise ValueError(f"J{index + 1} cover gap at {closest}")
        minima[index + 1] = closest[0]
        gap, pair = closest
        print(
            f"J{index + 1} · {high - low + 1} samples, minimum panel gap {gap:.3f} mm"
            + (f" at {pair}" if pair else " or greater"),
            flush=True,
        )
    return minima


def disjoint(a, b, clearance=0.0):
    a, b = a.bounding_box(), b.bounding_box()
    return any(a[i + 3] + clearance <= b[i] or b[i + 3] + clearance <= a[i] for i in range(3))


if __name__ == "__main__":
    audit()
