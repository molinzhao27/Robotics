"""Fast raw and pre-creased binary mesh packing for MuJoCo models."""

from __future__ import annotations

import hashlib
import math
import os
import struct
from collections.abc import Iterable
from pathlib import Path

import mujoco as mj
import numpy as np

BUNDLE_MAGIC = 0x4D534832  # "MSH2"
DEFAULT_COS_LIMIT = math.cos(0.6)  # 0.8253356149096783
_CACHE_DIR = Path(__file__).resolve().parents[1] / ".meshcache"
_BUNDLE_CACHE: dict[str, bytes] = {}
_BATCH_MAX_D = 32


def pack_raw(m: mj.MjModel) -> list[bytes]:
    """Pack every mesh in raw `<II` nv, ni + float32 verts + uint32 faces layout."""
    out: list[bytes] = []
    for a, n, b, k in zip(m.mesh_vertadr, m.mesh_vertnum, m.mesh_faceadr, m.mesh_facenum):
        out.append(
            struct.pack("<II", int(n), int(3 * k))
            + m.mesh_vert[a : a + n].astype("<f4").tobytes()
            + m.mesh_face[b : b + k].astype("<u4").tobytes()
        )
    return out


def crease_mesh(
    verts: np.ndarray,
    faces: np.ndarray,
    cos_limit: float = DEFAULT_COS_LIMIT,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Split vertices along sharp creases and compute smooth area-weighted normals.

    Matches `web/look.js`'s `crease(pos, index, Math.cos(0.6))` using vectorized NumPy.
    Returns `(pos, norm, idx)` with dtypes `(<f4, <f4, <u4)` and shapes
    `((M, 3), (M, 3), (3 * F,))`.
    """
    verts = np.asarray(verts, dtype=np.float64)
    faces = np.asarray(faces, dtype=np.intp).reshape(-1, 3)
    n_faces = len(faces)
    if len(verts) == 0 or n_faces == 0:
        return (
            np.empty((0, 3), dtype="<f4"),
            np.empty((0, 3), dtype="<f4"),
            np.empty((0,), dtype="<u4"),
        )

    v0 = verts[faces[:, 0]]
    e1 = verts[faces[:, 1]] - v0
    e2 = verts[faces[:, 2]] - v0
    f_sum = np.cross(e1, e2)
    f_len = np.linalg.norm(f_sum, axis=1)
    valid_f = f_len > 1e-18
    f_unit = np.zeros_like(f_sum)
    f_unit[valid_f] = f_sum[valid_f] / f_len[valid_f, None]

    flat_v = faces.ravel()
    n_corners = len(flat_v)
    order = np.argsort(flat_v, kind="mergesort")
    sorted_v = flat_v[order]
    sorted_f = order // 3

    change = np.empty(n_corners, dtype=bool)
    change[0] = True
    change[1:] = sorted_v[1:] != sorted_v[:-1]
    first_idx = np.flatnonzero(change)
    uniq_v = sorted_v[first_idx]
    counts = np.diff(np.append(first_idx, n_corners))
    n_uniq = len(uniq_v)

    # A vertex is guaranteed smooth when every incident face normal lies within
    # half the crease angle of its first incident face normal (triangle inequality).
    first_u = f_unit[sorted_f[first_idx]]
    corner_v_group = np.repeat(np.arange(n_uniq, dtype=np.intp), counts)
    corner_u = f_unit[sorted_f]
    dot_to_first = np.einsum("ij,ij->i", corner_u, first_u[corner_v_group])
    half_cos = math.sqrt(0.5 * (1.0 + max(-1.0, min(1.0, float(cos_limit))))) + 1e-6
    is_smooth = np.logical_and.reduceat(dot_to_first > half_cos, first_idx)

    out_idx = np.empty(n_corners, dtype=np.uint32)
    pos_parts: list[np.ndarray] = []
    norm_parts: list[np.ndarray] = []
    next_vid = 0

    smooth_groups = np.flatnonzero(is_smooth)
    n_smooth = len(smooth_groups)
    if n_smooth:
        smooth_vid = np.full(n_uniq, -1, dtype=np.intp)
        smooth_vid[smooth_groups] = np.arange(n_smooth, dtype=np.intp)
        corner_smooth_vid = smooth_vid[corner_v_group]
        sm_mask = corner_smooth_vid >= 0
        sm_corners = order[sm_mask]
        sm_vids = corner_smooth_vid[sm_mask]
        sm_faces = sorted_f[sm_mask]

        s_norm = np.empty((n_smooth, 3), dtype=np.float64)
        for ax in range(3):
            s_norm[:, ax] = np.bincount(sm_vids, weights=f_sum[sm_faces, ax], minlength=n_smooth)
        s_len = np.linalg.norm(s_norm, axis=1)
        good = s_len > 1e-18
        s_norm[good] /= s_len[good, None]
        s_norm[~good] = (0.0, 0.0, 1.0)

        pos_parts.append(verts[uniq_v[smooth_groups]])
        norm_parts.append(s_norm)
        out_idx[sm_corners] = sm_vids.astype(np.uint32)
        next_vid = n_smooth

    crease_groups = np.flatnonzero(~is_smooth)
    if len(crease_groups):
        c_counts = counts[crease_groups]
        c_starts = first_idx[crease_groups]
        c_vids = uniq_v[crease_groups]

        for d in np.unique(c_counts):
            d = int(d)
            sel = np.flatnonzero(c_counts == d)
            if d <= _BATCH_MAX_D:
                n_d = len(sel)
                starts_d = c_starts[sel]
                slot = starts_d[:, None] + np.arange(d, dtype=np.intp)[None, :]
                corners_d = order[slot]
                faces_d = sorted_f[slot]

                U = f_unit[faces_d]
                S = f_sum[faces_d]

                mask = ((U @ U.swapaxes(1, 2)) > cos_limit).astype(np.float64)
                N_sum = mask @ S

                n_len = np.linalg.norm(N_sum, axis=2)
                good = n_len > 1e-18
                if not good.all():
                    v_sum = S.sum(axis=1, keepdims=True)
                    N_sum = np.where(good[:, :, None], N_sum, v_sum)
                    n_len = np.linalg.norm(N_sum, axis=2)
                    good = n_len > 1e-18
                N_out = np.empty_like(N_sum)
                N_out[good] = N_sum[good] / n_len[good, None]
                N_out[~good] = (0.0, 0.0, 1.0)

                ndots = N_out @ N_out.swapaxes(1, 2)
                match = np.tril(ndots >= 0.9995)
                diag = np.arange(d)
                match[:, diag, diag] = True
                rep = np.argmax(match, axis=2)
                while True:
                    rep_next = np.take_along_axis(rep, rep, axis=1)
                    if np.array_equal(rep_next, rep):
                        break
                    rep = rep_next

                is_root = rep == diag[None, :]
                n_emit = int(is_root.sum())

                root_vid = np.empty((n_d, d), dtype=np.uint32)
                root_vid[is_root] = np.arange(next_vid, next_vid + n_emit, dtype=np.uint32)
                out_idx[corners_d] = np.take_along_axis(root_vid, rep, axis=1)

                v_pos_d = verts[c_vids[sel]]
                pos_parts.append(np.broadcast_to(v_pos_d[:, None, :], (n_d, d, 3))[is_root])
                norm_parts.append(N_out[is_root])
                next_vid += n_emit
            else:
                for idx_in_c in sel:
                    s0 = int(c_starts[idx_in_c])
                    s1 = s0 + d
                    corners_v = order[s0:s1]
                    faces_v = sorted_f[s0:s1]
                    U = f_unit[faces_v]
                    S = f_sum[faces_v]
                    mask = ((U @ U.T) > cos_limit).astype(np.float64)
                    N_sum = mask @ S
                    n_len = np.linalg.norm(N_sum, axis=1)
                    good = n_len > 1e-18
                    if not good.all():
                        N_sum[~good] = S.sum(axis=0)
                        n_len = np.linalg.norm(N_sum, axis=1)
                        good = n_len > 1e-18
                    N_out = np.empty_like(N_sum)
                    N_out[good] = N_sum[good] / n_len[good, None]
                    N_out[~good] = (0.0, 0.0, 1.0)

                    emitted_n: list[np.ndarray] = []
                    v_pos = verts[c_vids[idx_in_c]]
                    for ci in range(d):
                        ni = N_out[ci]
                        found = -1
                        for ei, en in enumerate(emitted_n):
                            if float(en[0] * ni[0] + en[1] * ni[1] + en[2] * ni[2]) >= 0.9995:
                                found = ei
                                break
                        if found < 0:
                            found = len(emitted_n)
                            emitted_n.append(ni)
                        out_idx[corners_v[ci]] = next_vid + found
                    m_emit = len(emitted_n)
                    pos_parts.append(np.repeat(v_pos[None, :], m_emit, axis=0))
                    norm_parts.append(np.asarray(emitted_n, dtype=np.float64))
                    next_vid += m_emit

    pos = np.ascontiguousarray(np.concatenate(pos_parts, axis=0), dtype="<f4")
    norm = np.ascontiguousarray(np.concatenate(norm_parts, axis=0), dtype="<f4")
    idx = np.ascontiguousarray(out_idx, dtype="<u4")
    return pos, norm, idx


def _bundle_hash(m: mj.MjModel, ids: list[int], cache_key: str | None) -> str:
    h = hashlib.sha1()
    h.update(b"MSH2:v1:")
    if cache_key is not None:
        h.update(cache_key.encode("utf-8"))
        h.update(b"\0")
    h.update(struct.pack("<I", len(ids)))
    for mid in ids:
        va = int(m.mesh_vertadr[mid])
        vn = int(m.mesh_vertnum[mid])
        fa = int(m.mesh_faceadr[mid])
        fn = int(m.mesh_facenum[mid])
        h.update(struct.pack("<III", mid, vn, fn))
        if vn > 0:
            h.update(m.mesh_vert[va].astype("<f4").tobytes())
            h.update(m.mesh_vert[va + (vn >> 1)].astype("<f4").tobytes())
            h.update(m.mesh_vert[va + vn - 1].astype("<f4").tobytes())
        if fn > 0:
            h.update(m.mesh_face[fa].astype("<u4").tobytes())
            h.update(m.mesh_face[fa + fn - 1].astype("<u4").tobytes())
    return h.hexdigest()


def pack_bundle(m: mj.MjModel, mesh_ids: Iterable[int], cache_key: str | None = None) -> bytes:
    """Pack deduplicated, sorted pre-creased meshes into one MSH2 binary bundle.

    Caches the bundle both in memory and under `<repo>/.meshcache/<sha1>.msh2`.
    """
    ids = sorted({int(i) for i in mesh_ids})
    digest = _bundle_hash(m, ids, cache_key)

    cached = _BUNDLE_CACHE.get(digest)
    if cached is not None:
        return cached

    cache_path = _CACHE_DIR / f"{digest}.msh2"
    try:
        if cache_path.is_file():
            data = cache_path.read_bytes()
            if len(data) >= 8 and struct.unpack_from("<II", data, 0) == (BUNDLE_MAGIC, len(ids)):
                _BUNDLE_CACHE[digest] = data
                return data
    except OSError:
        pass

    chunks: list[bytes] = [struct.pack("<II", BUNDLE_MAGIC, len(ids))]
    for mid in ids:
        va = int(m.mesh_vertadr[mid])
        vn = int(m.mesh_vertnum[mid])
        fa = int(m.mesh_faceadr[mid])
        fn = int(m.mesh_facenum[mid])
        pos, norm, idx = crease_mesh(m.mesh_vert[va : va + vn], m.mesh_face[fa : fa + fn])
        chunks.append(struct.pack("<III", mid, len(pos), len(idx)))
        chunks.append(pos.astype("<f4", copy=False).tobytes())
        chunks.append(norm.astype("<f4", copy=False).tobytes())
        chunks.append(idx.astype("<u4", copy=False).tobytes())
    data = b"".join(chunks)

    _BUNDLE_CACHE[digest] = data
    try:
        _CACHE_DIR.mkdir(parents=True, exist_ok=True)
        tmp = _CACHE_DIR / f".{digest}.{os.getpid()}.tmp"
        tmp.write_bytes(data)
        os.replace(tmp, cache_path)
    except OSError:
        pass
    return data


__all__ = ["BUNDLE_MAGIC", "DEFAULT_COS_LIMIT", "crease_mesh", "pack_bundle", "pack_raw"]
