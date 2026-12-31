"""Bit-preserving triangle and placement codec for the single working hand.

The shared viewer permits close geometric fits across instances. Production hands can contain
several almost identical parts. Reuse only identical corner streams, with the original body
transform, and preserve every Float32 coordinate, triangle, winding and face order in the STL.
The separately generated cable surfaces use the same encoding for their fixed feeds.
"""
from __future__ import annotations

from hashlib import sha256
import numpy as np

from mesh import _planes, _zigzag, octahedral, shade


def read_rigid(part):
    """Hash and decode the same bytes without reopening an already-checked file."""
    from r120l8 import file_bytes, require
    raw = file_bytes(part["file"], part["stl_sha256"])
    count = int.from_bytes(raw[80:84], "little")
    require(count == part["triangles"] and count > 0 and len(raw) == 84 + 50*count,
            "invalid triangle record "+part["name"])
    soup = np.ndarray((count,3,3), dtype="<f4", buffer=raw, offset=96, strides=(50,12,4))
    require(np.isfinite(soup).all(), "nonfinite STL vertex")
    return soup.astype(float)


class Library:
    def __init__(self):
        self.soups, self.by_hash = [], {}

    def add(self, soup, body_from_stl, hint=None, alone=False):
        key = sha256(soup.astype("<f4").tobytes()).digest()
        if not alone and key in self.by_hash:
            index = self.by_hash[key]
            if soup.astype("<f4").tobytes() != self.soups[index].astype("<f4").tobytes():
                raise ValueError("mismatched corners in an instanced mesh")
            return index, body_from_stl
        index = len(self.soups)
        self.soups.append(soup)
        self.by_hash[key] = index
        return index, body_from_stl


def matrix(value):
    return None if np.array_equal(value, np.eye(4)) else value.T.ravel().tolist()


def pack(soup, budget, crease, zone):
    if zone or len(soup) > budget or not np.isfinite(soup).all():
        raise ValueError("expected complete working geometry")
    original = np.ascontiguousarray(soup, dtype="<f4")
    flat = original.reshape(-1,3)
    v, inv = np.unique(flat, axis=0, return_inverse=True)
    v = v.astype(float)
    f = inv.reshape(-1,3)
    face = np.cross(v[f[:,1]]-v[f[:,0]], v[f[:,2]]-v[f[:,0]])
    keep = np.linalg.norm(face, axis=1) > 1e-10
    _, shading = shade(v,f,crease)
    if len(shading) != 3*keep.sum() or not np.isfinite(shading).all():
        raise ValueError("unexpected shading topology")
    # Retain zero-area STL triangles in their original locations even though they draw no pixels.
    normals = np.tile([0.,0.,1.], (len(flat),1))
    normals[np.repeat(keep,3)] = shading
    corner = np.c_[flat.view("<u4").astype(np.int64), octahedral(normals)]
    rows, first, inv = np.unique(corner, axis=0, return_index=True, return_inverse=True)
    order = first.argsort()
    rank = np.empty(len(rows), np.int64)
    rank[order] = np.arange(len(rows))
    rows, index = rows[order], rank[inv.ravel()]
    source = original.tobytes()
    if rows[index,:3].astype("<u4").tobytes() != source:
        raise ValueError("rigid geometry changed during packing")
    next_unseen = np.maximum.accumulate(np.r_[-1, index[:-1]])+1
    data = (_planes(_zigzag(rows[:,:3], 1<<32),4) + _planes(_zigzag(rows[:,3:],256),1) +
            _planes(next_unseen-index,4))
    return data,dict(v=len(rows), i=len(index), codec="f32le-v1", source=len(original),
                     corners_sha256=sha256(source).hexdigest(), zero_area=int((~keep).sum()))
