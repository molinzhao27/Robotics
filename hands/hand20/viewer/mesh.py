"""STL to compact browser meshes: deduplicate, thin, shade and pack.

Positions are 16 bit within each mesh's own box, so the worst rounding on a
200 mm cover is 0.0015 mm. Display only, never a manufacturing source.
"""
from __future__ import annotations

from pathlib import Path

import fast_simplification
import numpy as np
from scipy.spatial import cKDTree

SAME_MM = 0.02  # two instances share one mesh when every corner agrees this well


def read_stl(path: Path) -> np.ndarray:
    """Binary STL to (n, 3, 3) corners in mm, in file order."""
    raw = Path(path).read_bytes()
    count = int.from_bytes(raw[80:84], "little")
    if len(raw) != 84 + 50 * count or not count:
        raise ValueError(f"{path}: not a populated binary STL")
    row = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.frombuffer(raw, row, offset=84)["v"].astype(float)


def rigid_fit(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, float]:
    """Proper rigid T with b = T a, and its worst corner error in mm."""
    p, q = a.reshape(-1, 3), b.reshape(-1, 3)
    pc, qc = p.mean(0), q.mean(0)
    u, _, vt = np.linalg.svd((p - pc).T @ (q - qc))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1, 1, d]) @ u.T
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, qc - r @ pc
    return t, float(np.linalg.norm(p @ r.T + t[:3, 3] - q, axis=1).max())


def framed_fit(a: np.ndarray, b: np.ndarray, t: np.ndarray) -> tuple[np.ndarray, float]:
    """Try a known rotation. Corner order and quad diagonals may differ."""
    p, q = (np.unique(x.reshape(-1, 3).round(3), axis=0) for x in (a, b))
    t = t.copy()
    p = p @ t[:3, :3].T
    t[:3, 3] = (q.min(0) + q.max(0) - p.min(0) - p.max(0)) / 2
    p = p + t[:3, 3]
    return t, float(max(cKDTree(q).query(p)[0].max(), cKDTree(p).query(q)[0].max()))


class Library:
    """Unique meshes. Identical parts become instances with their own transform."""

    def __init__(self):
        self.soups, self.buckets = [], {}

    def add(self, soup, body_from_stl, hint=None, alone=False) -> tuple[int, np.ndarray]:
        """Mesh index and link_from_mesh. The hint is a frame the part repeats in."""
        extent = np.linalg.norm(np.ptp(soup.reshape(-1, 3), axis=0))
        bucket = self.buckets.setdefault(len(soup), [])
        for i, frame in bucket if extent < 60 and not alone else ():
            t, error = rigid_fit(self.soups[i], soup)
            if error >= SAME_MM and hint is not None and frame is not None:
                t, error = framed_fit(self.soups[i], soup, hint @ np.linalg.inv(frame))
            if error < SAME_MM:
                return i, body_from_stl @ t
        self.soups.append(soup)
        bucket.append((len(self.soups) - 1, hint))
        return len(self.soups) - 1, body_from_stl


def weld(soup: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    key = np.round(soup.reshape(-1, 3), 4)
    _, first, inverse = np.unique(key, axis=0, return_index=True, return_inverse=True)
    faces = inverse.reshape(-1, 3)
    keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 2] != faces[:, 0])
    return soup.reshape(-1, 3)[first], faces[keep]


def thin(v, f, budget: int):
    """Quadric decimation down to a triangle budget."""
    if len(f) <= budget:
        return v, f
    v2, f2 = fast_simplification.simplify(v.astype(np.float32), f.astype(np.int32),
                                          target_count=budget, agg=3)
    return v2.astype(float), f2


def shade(v, f, crease: float):
    """Angle weighted corner normals, split where faces meet beyond the crease."""
    e = v[f]
    n = np.cross(e[:, 1] - e[:, 0], e[:, 2] - e[:, 0])
    area = np.linalg.norm(n, axis=1)
    f, e, n = f[area > 1e-10], e[area > 1e-10], n[area > 1e-10]
    n /= np.linalg.norm(n, axis=1)[:, None]
    a = np.roll(e, -1, 1) - e
    b = np.roll(e, 1, 1) - e
    cosine = (a * b).sum(2) / np.maximum(np.linalg.norm(a, axis=2) * np.linalg.norm(b, axis=2), 1e-12)
    weight = np.arccos(np.clip(cosine, -1, 1)).ravel()
    corner, face = f.ravel(), np.repeat(np.arange(len(f)), 3)
    order = np.argsort(corner, kind="stable")
    starts = np.r_[0, np.flatnonzero(np.diff(corner[order])) + 1]
    counts = np.diff(np.r_[starts, len(order)])
    # Every ordered pair of corners meeting at a vertex.
    pair_count = np.repeat(counts, counts)
    left = np.repeat(order, pair_count)
    offset = np.arange(len(left)) - np.repeat(np.cumsum(np.r_[0, pair_count[:-1]]), pair_count)
    right = order[np.repeat(np.repeat(starts, counts), pair_count) + offset]
    near = (n[face[left]] * n[face[right]]).sum(1) >= np.cos(np.radians(crease)) - 1e-9
    left, right = left[near], right[near]
    w = n[face[right]] * weight[right, None]
    out = np.stack([np.bincount(left, w[:, k], len(corner)) for k in range(3)], 1)
    out /= np.maximum(np.linalg.norm(out, axis=1), 1e-12)[:, None]
    return f, out


def octahedral(n: np.ndarray) -> np.ndarray:
    p = n / np.abs(n).sum(1)[:, None]
    fold = (1 - np.abs(p[:, 1::-1])) * np.where(p[:, :2] >= 0, 1, -1)
    return np.round(np.where(p[:, 2:] < 0, fold, p[:, :2]) * 127).astype(np.int64)


def _planes(values: np.ndarray, width: int) -> bytes:
    """Little endian bytes grouped by significance, which deflate prefers."""
    raw = values.astype(f"<u{width}").tobytes()
    return np.frombuffer(raw, np.uint8).reshape(-1, width).T.tobytes()


def _zigzag(values: np.ndarray, wrap: int) -> np.ndarray:
    d = np.diff(values, axis=0, prepend=np.zeros((1, values.shape[1]), np.int64))
    d = (d + wrap // 2) % wrap - wrap // 2
    return np.where(d >= 0, 2 * d, -2 * d - 1).T.ravel()


def pack(soup: np.ndarray, budget: int, crease: float, zone=None) -> tuple[bytes, dict]:
    """Bytes for decodeMesh() in src/mesh.js. zone(points, normals) adds one byte a vertex."""
    v, f = weld(soup)
    source = len(f)
    v, f = thin(v, f, budget)
    f, normals = shade(v, f, crease)
    lo = v.min(0)
    step = max(np.ptp(v, axis=0).max(), 1e-6) / 65535
    q = np.round((v - lo) / step).astype(np.int64)
    corner = np.c_[q[f.ravel()], octahedral(normals)]
    rows, first, inverse = np.unique(corner, axis=0, return_index=True, return_inverse=True)
    rank = np.empty(len(rows), np.int64)
    rank[np.argsort(first)] = np.arange(len(rows))
    rows, index = rows[np.argsort(first)], rank[inverse.ravel()]
    # Distance below the next unseen vertex. New vertices encode as zero.
    seen = np.maximum.accumulate(np.r_[-1, index[:-1]]) + 1
    data = (_planes(_zigzag(rows[:, :3], 65536), 2) + _planes(_zigzag(rows[:, 3:], 256), 1)
            + _planes(seen - index, 4))
    extra = {}
    if zone:
        level = np.zeros(len(rows), np.int64)
        level[index] = zone(v[f.ravel()], normals)
        data, extra = data + _planes(level, 1), dict(z=1)
    return data, dict(v=len(rows), i=len(index), lo=[round(x, 5) for x in lo.tolist()],
                      step=step, source=source, **extra)
