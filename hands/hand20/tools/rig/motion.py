"""Motion files: named moves in degrees, eased one joint at a time. NumPy only."""
from __future__ import annotations

import json
from fnmatch import fnmatch
from pathlib import Path


def keys(motion, poses, joints):
    """{joint: [(second, degrees), ...]} with one flat key at each move start and end."""
    start = motion["start"]
    start_map = poses[start] if isinstance(start, str) else start
    value = {j: float(start_map.get(j, 0.0)) for j in joints}
    out = {j: [(0.0, value[j])] for j in joints}
    for move in sorted(motion["moves"], key=lambda m: (float(m["start"]), float(m["end"]))):
        a, b = float(move["start"]), float(move["end"])
        if not 0 <= a < b <= motion["seconds"]:
            raise ValueError(f"bad move times {a} to {b}")
        wanted = dict(move.get("deg", {}))
        if "pose" in move:
            chosen = [j for j in joints if any(fnmatch(j, p) for p in move.get("axes", ["*"]))]
            if not chosen:
                raise ValueError(f"{move.get('axes')} matches no joint")
            wanted = {**{j: poses[move["pose"]][j] for j in chosen}, **wanted}
        for j, target in wanted.items():
            if j not in out:
                raise ValueError(f"unknown joint {j}")
            if a < out[j][-1][0]:
                raise ValueError(f"{j}: moves overlap at {a} s")
            if a > out[j][-1][0]:
                out[j].append((a, value[j]))
            value[j] = float(target)
            out[j].append((b, value[j]))
    return out


def sample(track, t):
    """Angles in degrees at time t."""
    q = {}
    for j, k in track.items():
        q[j] = k[-1][1]
        for (a, x), (b, y) in zip(k, k[1:]):
            if t < b:
                u = max(0.0, (t - a) / (b - a))
                q[j] = x + (y - x) * u * u * (3 - 2 * u)
                break
    return q


def load(path):
    return json.loads(Path(path).read_text())
