"""Deterministic 4-conductor deforming wire tubes from real slim.wiring centerlines.

Pure NumPy (works in Blender Python and standard Python). Uses minimum-rotation
parallel-transport (Bishop) frames so tubes never twist-flip across time.
Kinematic geometry only — never implies conductor strain certification.
"""
from __future__ import annotations

import numpy as np


# Equal angular steps on each CAD arc. A single arc gets six chords, a biarc
# gets three per half. The split can change during a move without shifting any
# downstream station or changing the topology of an absolute shape key.
ARC_STEPS = 6
MAX_SAG_MM = 0.002


def _dot(a, b):
    return np.sum(a * b, axis=-1, keepdims=True)


def _arc_samples(start, tangent, end, steps):
    """Tangent circles in mm, start inclusive and end exclusive. Match the CAD line cutoff."""
    chord = end - start
    along = _dot(chord, tangent)
    normal = chord - along * tangent
    off = np.linalg.norm(normal, axis=-1, keepdims=True)
    circle = off >= 1e-5
    radius = _dot(chord, chord) / np.where(circle, 2 * off, 1.)
    angle = 2 * np.arctan2(off, along)
    if np.any(circle & (radius * angle**2 > 8 * steps**2 * MAX_SAG_MM)):
        raise ValueError("moving wire exceeds the fixed topology chord tolerance")
    u = np.arange(steps)[:, None] / steps
    phi = angle[..., None, :] * u
    arc = (np.sin(phi) * tangent[..., None, :]
           + 2 * np.sin(phi / 2)**2 * (normal / np.where(circle, off, 1.))[..., None, :])
    return start[..., None, :] + np.where(circle[..., None, :], radius[..., None, :] * arc,
                                          chord[..., None, :] * u)


def moving_centerlines_mm(stations: np.ndarray) -> np.ndarray:
    """Fixed-topology rendering of electronics._moving_arcs, never a clearance test.

    Input is shapes._tails(crossing(...)) or the same stations in world mm.
    Keep both straight clamp ends, both strip edges and every rod midpoint.
    Interior raw stations are tangent intersections, not points on the wire.
    """
    pts = np.asarray(stations, dtype=float)
    if pts.ndim != 3 or pts.shape[1] < 5 or pts.shape[2] != 3 or not np.isfinite(pts).all():
        raise ValueError("expected finite moving wire stations with two clamp tails")
    free = pts[:, 1:-1]
    delta = np.diff(free, axis=1)
    lengths = np.linalg.norm(delta, axis=2, keepdims=True)
    if np.any(lengths <= 0):
        raise ValueError("zero-length moving wire segment")
    mid = (free[:, :-1] + free[:, 1:]) * 0.5
    directions = delta / lengths
    a, b = mid[:, :-1], mid[:, 1:]
    ta, tb = directions[:, :-1], directions[:, 1:]
    v = b - a
    la, lb = lengths[:, :-1], lengths[:, 1:]
    split = ((abs(la - lb) > 1e-4 * np.maximum(la, lb)) | (np.linalg.norm(v, axis=2, keepdims=True) > 2.6))[..., 0]
    samples = np.empty((*split.shape, ARC_STEPS, 3), float)
    samples[~split] = _arc_samples(a[~split], ta[~split], b[~split], ARC_STEPS)
    if split.any():
        # Equal tangent distances give the CAD biarc's exact common join.
        a, b, ta, tb, v = (x[split] for x in (a, b, ta, tb, v))
        h, vv, k = _dot(v, ta + tb), _dot(v, v), 2 * (1 - _dot(ta, tb))
        denom = h + np.sqrt(np.maximum(0., h*h + k*vv))
        if np.any(denom <= 0):
            raise ValueError("degenerate moving wire biarc")
        d = vv / denom
        ca, cb = a + d * ta, b - d * tb
        join, tangent = (ca + cb) * 0.5, cb - ca
        size = np.linalg.norm(tangent, axis=1, keepdims=True)
        tangent = np.divide(tangent, size, out=ta.copy(), where=size > 1e-12)
        samples[split, :ARC_STEPS // 2] = _arc_samples(a, ta, join, ARC_STEPS // 2)
        samples[split, ARC_STEPS // 2:] = _arc_samples(join, tangent, b, ARC_STEPS // 2)
    return np.concatenate((pts[:, :2], samples.reshape(len(pts), -1, 3), mid[:, -1:], pts[:, -2:]), axis=1)


def guard_error_mm(centers, stations):
    """Compare evaluated tubes to the independent guard sampler at every knot of both paths.

    Between successive knots of the merged normalized arclength grid the error
    vector is linear. Its norm is bounded by the larger endpoint error.
    """
    from slim.architecture import motion_guard as G

    def parameter(x):
        s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(x, axis=0), axis=1))]
        if not np.isfinite(s).all() or np.any(np.diff(s) <= 0):
            raise ValueError("invalid moving wire polyline")
        return s / s[-1]

    worst = 0.
    for actual, raw in zip(centers, stations, strict=True):
        reference = G._moving_curve(raw, tails=True, sag=MAX_SAG_MM)
        u, v = parameter(actual), parameter(reference)
        for x, s, y, t in ((actual, u, reference, v), (reference, v, actual, u)):
            other = np.column_stack([np.interp(s, t, col) for col in y.T])
            worst = max(worst, float(np.linalg.norm(x - other, axis=1).max()))
    return worst


def tube_topology(n_wires: int, n_nodes: int, sides: int = 10) -> np.ndarray:
    """Constant watertight manifold triangle indices (F, 3) for n_wires capped tubes."""
    faces = []
    verts_per_wire = n_nodes * sides + 2  # +2 end-cap center vertices
    for w in range(n_wires):
        base = w * verts_per_wire
        cap_start = base + n_nodes * sides
        cap_end = cap_start + 1
        for i in range(n_nodes - 1):
            r0 = base + i * sides
            r1 = base + (i + 1) * sides
            for s in range(sides):
                sn = (s + 1) % sides
                # Ring vertices advance around +T. Wind the wall outwards like the caps.
                faces.append((r0 + s, r1 + sn, r1 + s))
                faces.append((r0 + s, r0 + sn, r1 + sn))
        # Start cap (outward normal = -T[0])
        for s in range(sides):
            sn = (s + 1) % sides
            faces.append((cap_start, base + sn, base + s))
        # End cap (outward normal = +T[-1])
        r_last = base + (n_nodes - 1) * sides
        for s in range(sides):
            sn = (s + 1) % sides
            faces.append((cap_end, r_last + s, r_last + sn))
    return np.asarray(faces, dtype=np.int32)


def _bishop_frames(pts: np.ndarray, ref_normal: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Minimum-rotation parallel-transport (N, B) frames along one centerline (n_nodes, 3)."""
    T = np.empty_like(pts)
    T[0] = pts[1] - pts[0]
    T[-1] = pts[-1] - pts[-2]
    T[1:-1] = pts[2:] - pts[:-2]
    lengths = np.linalg.norm(T, axis=1, keepdims=True)
    if np.any(lengths <= 0) or not np.isfinite(lengths).all():
        raise ValueError("invalid wire tangent")
    T /= lengths
    n0 = ref_normal - np.dot(ref_normal, T[0]) * T[0]
    norm0 = np.linalg.norm(n0)
    if norm0 < 1e-8:
        alt = np.array([0.0, 0.0, 1.0]) if abs(T[0, 2]) < 0.8 else np.array([0.0, 1.0, 0.0])
        n0 = alt - np.dot(alt, T[0]) * T[0]
        norm0 = np.linalg.norm(n0)
    # Parallel transport can be batched: rotate an arbitrary transverse basis
    # to the next tangent, then accumulate its signed angle in the next basis.
    # This keeps the same minimum-rotation frames on the denser G1 rings.
    u = np.cross(T, np.eye(3)[np.argmin(np.abs(T), axis=1)])
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    u[0] = n0 / norm0
    v = np.cross(T, u)
    denom = 1 + _dot(T[:-1], T[1:])
    if np.any(denom <= 1e-12):
        raise ValueError("a wire reverses direction")
    rotated = u[:-1] - (T[:-1] + T[1:]) * (_dot(u[:-1], T[1:]) / denom)
    turn = np.arctan2(_dot(rotated, v[1:]), _dot(rotated, u[1:]))
    phase = np.r_[0., np.cumsum(turn)][:, None]
    N = u * np.cos(phase) + v * np.sin(phase)
    return N, np.cross(T, N)


def sweep_tubes(centerlines: np.ndarray, radius: float, ref_normal: np.ndarray, sides: int = 10) -> np.ndarray:
    """Sweep constant-topology capped circular tubes around centerlines (n_wires, n_nodes, 3)."""
    n_wires, n_nodes, _ = centerlines.shape
    angles = np.linspace(0.0, 2.0 * np.pi, sides, endpoint=False)
    ca, sa = np.cos(angles)[None, :, None], np.sin(angles)[None, :, None]
    out = []
    ref = np.asarray(ref_normal, dtype=float)
    for w in range(n_wires):
        pts = np.asarray(centerlines[w], dtype=float)
        N, B = _bishop_frames(pts, ref)
        ring = pts[:, None, :] + radius * (ca * N[:, None, :] + sa * B[:, None, :])
        verts = np.vstack([ring.reshape(-1, 3), pts[0], pts[-1]])
        out.append(verts)
    return np.vstack(out)


def recover_centerlines(verts: np.ndarray, n_wires: int, n_nodes: int, sides: int = 10) -> np.ndarray:
    """Recover tube ring centroids (n_wires, n_nodes, 3) from swept mesh vertices."""
    verts_per_wire = n_nodes * sides + 2
    if verts.shape != (n_wires * verts_per_wire, 3):
        raise ValueError("wire mesh does not match its declared ring topology")
    out = np.empty((n_wires, n_nodes, 3), dtype=float)
    for w in range(n_wires):
        base = w * verts_per_wire
        rings = verts[base:base + n_nodes * sides].reshape(n_nodes, sides, 3)
        out[w] = rings.mean(axis=1)
    return out


def select_crossing_frames(track: dict, joint_name: str, fps: int, seconds: float) -> list[int]:
    """Key every changed sample and both edges of each hold, including fractional knots."""
    import motion as motions

    total = round(seconds * fps)
    chosen = {1, total}
    local = {joint_name: track[joint_name]}
    last_q = motions.sample(local, 0.0)[joint_name]
    for f in range(2, total + 1):
        q = motions.sample(local, (f - 1) / fps)[joint_name]
        if q != last_q:
            chosen.update((f - 1, f))
        last_q = q
    return sorted(chosen)


def mesh_quality(verts: np.ndarray, faces: np.ndarray, n_wires: int, n_nodes: int, sides: int, radius: float) -> dict:
    """Verify manifold watertightness, non-degenerate faces, and cross-section radius."""
    if not np.isfinite(verts).all():
        return {"ok": False, "reason": "non-finite vertices"}
    v0, v1, v2 = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    areas = 0.5 * np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1)
    # Every undirected edge in a closed manifold mesh has degree 2
    e01 = np.sort(faces[:, [0, 1]], axis=1)
    e12 = np.sort(faces[:, [1, 2]], axis=1)
    e20 = np.sort(faces[:, [2, 0]], axis=1)
    edges = np.vstack([e01, e12, e20])
    _, counts = np.unique(edges, axis=0, return_counts=True)
    non_manifold = int(np.sum(counts != 2))

    # Radial consistency
    verts_per_wire = n_nodes * sides + 2
    max_r_err = 0.0
    for w in range(n_wires):
        base = w * verts_per_wire
        rings = verts[base:base + n_nodes * sides].reshape(n_nodes, sides, 3)
        centres = rings.mean(axis=1, keepdims=True)
        radii = np.linalg.norm(rings - centres, axis=2)
        max_r_err = max(max_r_err, float(np.abs(radii - radius).max()))

    ok = non_manifold == 0 and float(areas.min()) > 0.0 and max_r_err < 1e-6
    return {
        "ok": ok,
        "vertices": int(len(verts)),
        "faces": int(len(faces)),
        "non_manifold_edges": non_manifold,
        "min_area": float(areas.min()),
        "max_radius_err": max_r_err,
    }


def arc_lengths_mm(centerlines_mm: np.ndarray) -> list[float]:
    """Arc length in mm of each conductor in (n_wires, n_nodes, 3)."""
    return [round(float(v), 4) for v in np.linalg.norm(np.diff(centerlines_mm, axis=1), axis=2).sum(axis=1)]
