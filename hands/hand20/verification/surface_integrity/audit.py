"""Independent surface integrity and nonadjacent transverse self-intersection audit.

Pure NumPy/SciPy read-only metrology (no auto-repair, no CAD mutation, bounded RAM).
Separates:
- Gross nonadjacent transverse self-intersections (outer-vs-inner, self-crossed webs)
- Numerical noise / grazing / coplanar touching (below quantization/margin thresholds)
- Adjacent sharp sewing folds (dihedral angle >= 175 deg on shared manifold edges)
- Flipped/inconsistent winding, inverted-volume islands, degenerate triangles,
  non-manifold edges, open rims (with boundary loop count), and disconnected islands.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import time
from typing import Any

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .loader import LoadedMesh


@dataclass(frozen=True)
class AuditConfig:
    """Precision & classification thresholds (mm, degrees).

    Strict FAIL triggers on ANY genuine transverse crossing (no depth cut-off:
    depth > exact_eps_mm and strictly inside triangle by > inplane_eps_mm).
    `gross_depth_mm` is kept purely for depth-bucket reporting (gross vs fine).
    """

    exact_eps_mm: float = 1e-9  # Double-precision plane-side epsilon (no depth cut-off)
    inplane_eps_mm: float = 1e-7  # Strict interior margin excluding boundary/edge touching
    gross_depth_mm: float = 0.02  # Reporting bucket boundary: gross (>= 0.02 mm) vs fine (< 0.02 mm)
    near_contact_tol_mm: float = 0.002  # Near-miss / grazing / coplanar classification band
    include_shared_vertex_folds: bool = True  # Test opposite-edge piercing on 1-shared-vertex pairs
    degenerate_area_mm2: float = 1e-8
    degenerate_edge_mm: float = 1e-6
    sewing_fold_deg: float = 175.0
    max_witnesses: int = 50
    hotspot_radius_mm: float = 5.0
    max_cell_span: int = 12  # Triangles spanning > 12 cells handled in large-tri pass
    pair_batch_size: int = 80_000


@dataclass
class CrossingWitness:
    face_a: int
    face_b: int
    xyz_mm: list[float]
    depth_mm: float
    inplane_margin_mm: float
    kind: str  # "nonadjacent_transverse" | "shared_vertex_transverse"


@dataclass
class SurfaceAuditResult:
    identifier: str
    source_path: str
    sha256: str
    status: str  # "PASS" | "FAIL" | "WARN"
    duration_s: float
    summary: dict[str, Any]
    topology: dict[str, Any]
    crossings: dict[str, Any]
    islands: list[dict[str, Any]]
    uncertainty: dict[str, Any]
    failures: list[str]
    warnings: list[str]

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": "hand20.surface_integrity_audit.v1",
            "identifier": self.identifier,
            "source_path": self.source_path,
            "sha256": self.sha256,
            "status": self.status,
            "duration_s": round(self.duration_s, 3),
            "summary": self.summary,
            "topology": self.topology,
            "crossings": self.crossings,
            "islands": self.islands,
            "uncertainty": self.uncertainty,
            "failures": self.failures,
            "warnings": self.warnings,
        }


# ---- Exact Vectorized Transverse Piercing ----------------------------------


def _pierce_edges_against_tris(
    p0: np.ndarray,
    p1: np.ndarray,
    q0: np.ndarray,
    q1: np.ndarray,
    q2: np.ndarray,
    n_q: np.ndarray,
    e0_dir: np.ndarray,
    e1_dir: np.ndarray,
    e2_dir: np.ndarray,
    exact_eps: float,
    inplane_eps: float,
    near_tol: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Exact edge-vs-triangle transverse piercing test (no depth cut-off).

    Returns (is_crossing, is_near_contact, is_coplanar, depth_mm, margin_mm, hit_xyz).
    - `is_crossing`: endpoints strictly on opposite sides of triangle plane (|d0|,|d1| > exact_eps)
      AND intersection point strictly inside triangle (all 3 inward edge distances > inplane_eps).
    - `is_near_contact`: transverse plane crossing whose hit falls outside or on the triangle
      boundary within [-near_tol, inplane_eps] (NOT a crossing).
    - `is_coplanar`: both endpoints within near_tol of triangle plane with midpoint inside/near triangle.
    """
    d0 = np.einsum("ij,ij->i", p0 - q0, n_q)
    d1 = np.einsum("ij,ij->i", p1 - q0, n_q)

    both_near = (np.abs(d0) <= near_tol) & (np.abs(d1) <= near_tol)
    trans = ((d0 > exact_eps) & (d1 < -exact_eps)) | ((d0 < -exact_eps) & (d1 > exact_eps))

    n_pairs = len(p0)
    is_crossing = np.zeros(n_pairs, dtype=bool)
    is_near = np.zeros(n_pairs, dtype=bool)
    is_coplanar = np.zeros(n_pairs, dtype=bool)
    depth_out = np.zeros(n_pairs, dtype=float)
    margin_out = np.full(n_pairs, -1e9, dtype=float)
    hit_out = np.zeros((n_pairs, 3), dtype=float)

    if trans.any():
        idx = np.nonzero(trans)[0]
        d0_t, d1_t = d0[idx], d1[idx]
        t = d0_t / (d0_t - d1_t)
        hit = p0[idx] + t[:, None] * (p1[idx] - p0[idx])
        depth = np.minimum(np.abs(d0_t), np.abs(d1_t))

        # Exact in-plane signed distance (mm) to each of the 3 edges of triangle q
        m0 = np.einsum("ij,ij->i", hit - q0[idx], np.cross(n_q[idx], e0_dir[idx]))
        m1 = np.einsum("ij,ij->i", hit - q1[idx], np.cross(n_q[idx], e1_dir[idx]))
        m2 = np.einsum("ij,ij->i", hit - q2[idx], np.cross(n_q[idx], e2_dir[idx]))
        margin = np.minimum(np.minimum(m0, m1), m2)

        depth_out[idx] = depth
        margin_out[idx] = margin
        hit_out[idx] = hit

        crossing = margin > inplane_eps
        near = (~crossing) & (margin >= -near_tol)
        is_crossing[idx] = crossing
        is_near[idx] = near

    if both_near.any():
        idx = np.nonzero(both_near)[0]
        mid = 0.5 * (p0[idx] + p1[idx])
        m0 = np.einsum("ij,ij->i", mid - q0[idx], np.cross(n_q[idx], e0_dir[idx]))
        m1 = np.einsum("ij,ij->i", mid - q1[idx], np.cross(n_q[idx], e1_dir[idx]))
        m2 = np.einsum("ij,ij->i", mid - q2[idx], np.cross(n_q[idx], e2_dir[idx]))
        margin = np.minimum(np.minimum(m0, m1), m2)
        is_coplanar[idx] = margin >= -near_tol

    return is_crossing, is_near, is_coplanar, depth_out, margin_out, hit_out


def _evaluate_candidate_pairs(
    fa: np.ndarray,
    fb: np.ndarray,
    v: np.ndarray,
    f: np.ndarray,
    tri_min: np.ndarray,
    tri_max: np.ndarray,
    unit_normals: np.ndarray,
    e0_u: np.ndarray,
    e1_u: np.ndarray,
    e2_u: np.ndarray,
    valid_tri: np.ndarray,
    cfg: AuditConfig,
    crossing_map: dict[tuple[int, int], CrossingWitness],
    near_set: set[tuple[int, int]],
    coplanar_set: set[tuple[int, int]],
    near_tol: float,
) -> int:
    """Filter candidate pairs (fa, fb) by AABB + vertex-sharing and run exact transverse piercing.

    - 0 shared vertices (nonadjacent): test all 3 edges of A vs B and 3 edges of B vs A.
    - 1 shared vertex (shared-vertex fold): test ONLY the 2 opposite edges not touching the shared vertex.
    - >=2 shared vertices (shared edge / same face): excluded (legitimate manifold edge touching).
    """
    if len(fa) == 0:
        return 0

    ok = valid_tri[fa] & valid_tri[fb]
    if not ok.any():
        return 0
    fa, fb = fa[ok], fb[ok]

    pad = near_tol
    ov = (
        (tri_max[fa, 0] + pad >= tri_min[fb, 0])
        & (tri_max[fb, 0] + pad >= tri_min[fa, 0])
        & (tri_max[fa, 1] + pad >= tri_min[fb, 1])
        & (tri_max[fb, 1] + pad >= tri_min[fa, 1])
        & (tri_max[fa, 2] + pad >= tri_min[fb, 2])
        & (tri_max[fb, 2] + pad >= tri_min[fa, 2])
    )
    if not ov.any():
        return 0
    fa, fb = fa[ov], fb[ov]

    va_idx = f[fa]  # (K, 3)
    vb_idx = f[fb]  # (K, 3)
    # Count exact shared vertices per pair (0, 1, 2, or 3)
    eq = va_idx[:, :, None] == vb_idx[:, None, :]  # (K, 3, 3)
    n_shared = eq.sum(axis=(1, 2))

    total_tested = 0

    # --- Case 1: Nonadjacent pairs (0 shared vertices) ---
    m0 = n_shared == 0
    if m0.any():
        fa0, fb0 = fa[m0], fb[m0]
        n0 = len(fa0)
        total_tested += n0

        A0, A1, A2 = v[f[fa0, 0]], v[f[fa0, 1]], v[f[fa0, 2]]
        B0, B1, B2 = v[f[fb0, 0]], v[f[fb0, 1]], v[f[fb0, 2]]
        nA, nB = unit_normals[fa0], unit_normals[fb0]

        best_hit_flag = np.zeros(n0, dtype=bool)
        best_near = np.zeros(n0, dtype=bool)
        best_cop = np.zeros(n0, dtype=bool)
        best_depth = np.zeros(n0, dtype=float)
        best_margin = np.full(n0, -1e9, dtype=float)
        best_xyz = np.zeros((n0, 3), dtype=float)

        edge_tests = (
            (A0, A1, B0, B1, B2, nB, e0_u[fb0], e1_u[fb0], e2_u[fb0]),
            (A1, A2, B0, B1, B2, nB, e0_u[fb0], e1_u[fb0], e2_u[fb0]),
            (A2, A0, B0, B1, B2, nB, e0_u[fb0], e1_u[fb0], e2_u[fb0]),
            (B0, B1, A0, A1, A2, nA, e0_u[fa0], e1_u[fa0], e2_u[fa0]),
            (B1, B2, A0, A1, A2, nA, e0_u[fa0], e1_u[fa0], e2_u[fa0]),
            (B2, B0, A0, A1, A2, nA, e0_u[fa0], e1_u[fa0], e2_u[fa0]),
        )
        for p0, p1, q0, q1, q2, nq, u0, u1, u2 in edge_tests:
            cr, nr, cp, dp, mg, ht = _pierce_edges_against_tris(
                p0, p1, q0, q1, q2, nq, u0, u1, u2,
                cfg.exact_eps_mm, cfg.inplane_eps_mm, near_tol,
            )
            better = cr & ((~best_hit_flag) | (dp > best_depth))
            if better.any():
                best_hit_flag[better] = True
                best_depth[better] = dp[better]
                best_margin[better] = mg[better]
                best_xyz[better] = ht[better]
            best_near |= nr & (~best_hit_flag)
            best_cop |= cp & (~best_hit_flag)

        for idx in np.nonzero(best_hit_flag)[0]:
            a, b = int(fa0[idx]), int(fb0[idx])
            key = (a, b) if a < b else (b, a)
            dp = float(best_depth[idx])
            prev = crossing_map.get(key)
            if prev is None or dp > prev.depth_mm:
                crossing_map[key] = CrossingWitness(
                    face_a=key[0],
                    face_b=key[1],
                    xyz_mm=[round(float(c), 4) for c in best_xyz[idx]],
                    depth_mm=round(dp, 6),
                    inplane_margin_mm=round(float(best_margin[idx]), 6),
                    kind="nonadjacent_transverse",
                )
        for idx in np.nonzero(best_near & (~best_hit_flag))[0]:
            a, b = int(fa0[idx]), int(fb0[idx])
            key = (a, b) if a < b else (b, a)
            if key not in crossing_map:
                near_set.add(key)
        for idx in np.nonzero(best_cop & (~best_hit_flag))[0]:
            a, b = int(fa0[idx]), int(fb0[idx])
            key = (a, b) if a < b else (b, a)
            if key not in crossing_map:
                coplanar_set.add(key)

    # --- Case 2: Shared-vertex fold pairs (exactly 1 shared vertex) ---
    if cfg.include_shared_vertex_folds:
        m1 = n_shared == 1
        if m1.any():
            fa1, fb1 = fa[m1], fb[m1]
            eq1 = eq[m1]  # (K1, 3, 3)
            n1 = len(fa1)
            total_tested += n1
            # Local index (0, 1, or 2) of the shared vertex in A and in B
            sh_a = np.argmax(eq1.any(axis=2), axis=1)  # (K1,)
            sh_b = np.argmax(eq1.any(axis=1), axis=1)  # (K1,)
            # Opposite edge endpoints (the 2 non-shared vertices of each triangle)
            va1 = f[fa1]
            vb1 = f[fb1]
            rows = np.arange(n1)
            a_o0 = v[va1[rows, (sh_a + 1) % 3]]
            a_o1 = v[va1[rows, (sh_a + 2) % 3]]
            b_o0 = v[vb1[rows, (sh_b + 1) % 3]]
            b_o1 = v[vb1[rows, (sh_b + 2) % 3]]

            A0, A1, A2 = v[va1[:, 0]], v[va1[:, 1]], v[va1[:, 2]]
            B0, B1, B2 = v[vb1[:, 0]], v[vb1[:, 1]], v[vb1[:, 2]]
            nA, nB = unit_normals[fa1], unit_normals[fb1]

            best_hit_flag = np.zeros(n1, dtype=bool)
            best_depth = np.zeros(n1, dtype=float)
            best_margin = np.full(n1, -1e9, dtype=float)
            best_xyz = np.zeros((n1, 3), dtype=float)

            for p0, p1, q0, q1, q2, nq, u0, u1, u2 in (
                (a_o0, a_o1, B0, B1, B2, nB, e0_u[fb1], e1_u[fb1], e2_u[fb1]),
                (b_o0, b_o1, A0, A1, A2, nA, e0_u[fa1], e1_u[fa1], e2_u[fa1]),
            ):
                cr, _, _, dp, mg, ht = _pierce_edges_against_tris(
                    p0, p1, q0, q1, q2, nq, u0, u1, u2,
                    cfg.exact_eps_mm, cfg.inplane_eps_mm, near_tol,
                )
                better = cr & ((~best_hit_flag) | (dp > best_depth))
                if better.any():
                    best_hit_flag[better] = True
                    best_depth[better] = dp[better]
                    best_margin[better] = mg[better]
                    best_xyz[better] = ht[better]

            for idx in np.nonzero(best_hit_flag)[0]:
                a, b = int(fa1[idx]), int(fb1[idx])
                key = (a, b) if a < b else (b, a)
                dp = float(best_depth[idx])
                prev = crossing_map.get(key)
                if prev is None or dp > prev.depth_mm:
                    crossing_map[key] = CrossingWitness(
                        face_a=key[0],
                        face_b=key[1],
                        xyz_mm=[round(float(c), 4) for c in best_xyz[idx]],
                        depth_mm=round(dp, 6),
                        inplane_margin_mm=round(float(best_margin[idx]), 6),
                        kind="shared_vertex_transverse",
                    )

    return total_tested


def _cluster_hotspots(witnesses: list[CrossingWitness], radius_mm: float = 5.0) -> list[dict[str, Any]]:
    """Group gross crossing witnesses into spatial hotspots for actionable diagnostics."""
    if not witnesses:
        return []
    ordered = sorted(witnesses, key=lambda w: w.depth_mm, reverse=True)
    clusters: list[dict[str, Any]] = []
    for w in ordered:
        pt = np.array(w.xyz_mm, dtype=float)
        placed = False
        for cl in clusters:
            if float(np.linalg.norm(pt - cl["_anchor"])) <= radius_mm:
                cl["count"] += 1
                cl["_pts"].append(pt)
                if w.depth_mm > cl["max_depth_mm"]:
                    cl["max_depth_mm"] = w.depth_mm
                    cl["worst_pair"] = [w.face_a, w.face_b]
                    cl["worst_xyz_mm"] = w.xyz_mm
                placed = True
                break
        if not placed:
            clusters.append(
                {
                    "_anchor": pt,
                    "_pts": [pt],
                    "count": 1,
                    "max_depth_mm": w.depth_mm,
                    "worst_pair": [w.face_a, w.face_b],
                    "worst_xyz_mm": w.xyz_mm,
                }
            )
    out = []
    for cl in sorted(clusters, key=lambda c: (-c["count"], -c["max_depth_mm"]))[:15]:
        pts = np.vstack(cl["_pts"])
        out.append(
            {
                "crossing_pairs": cl["count"],
                "max_depth_mm": round(float(cl["max_depth_mm"]), 4),
                "centroid_xyz_mm": [round(float(c), 2) for c in pts.mean(axis=0)],
                "bbox_min_xyz_mm": [round(float(c), 2) for c in pts.min(axis=0)],
                "bbox_max_xyz_mm": [round(float(c), 2) for c in pts.max(axis=0)],
                "worst_pair": cl["worst_pair"],
                "worst_xyz_mm": cl["worst_xyz_mm"],
            }
        )
    return out


# ---- Main Audit Entrypoint -------------------------------------------------


def audit_mesh(mesh: LoadedMesh, config: AuditConfig | None = None) -> SurfaceAuditResult:
    """Run complete read-only surface integrity & nonadjacent self-intersection audit."""
    t0 = time.perf_counter()
    cfg = config or AuditConfig()
    v = mesh.vertices
    f = mesh.faces
    n_v = int(len(v))
    n_f = int(len(f))

    if n_f == 0 or n_v == 0:
        return SurfaceAuditResult(
            identifier=mesh.identifier,
            source_path=mesh.source_path,
            sha256=mesh.sha256,
            status="FAIL",
            duration_s=time.perf_counter() - t0,
            summary={"vertices": n_v, "faces": n_f, "watertight": False, "volume_mm3": 0.0},
            topology={},
            crossings={},
            islands=[],
            uncertainty={},
            failures=["Empty mesh (0 vertices or 0 faces)."],
            warnings=[],
        )

    # Quantization floor estimate from source precision
    max_abs_coord = float(np.max(np.abs(v)))
    if mesh.source_dtype == "float32":
        ulp_est = max_abs_coord * float(np.finfo(np.float32).eps)
        near_tol = max(cfg.near_contact_tol_mm, 10.0 * ulp_est)
    else:
        ulp_est = max_abs_coord * float(np.finfo(np.float64).eps)
        near_tol = cfg.near_contact_tol_mm

    # ---- 1. Triangle geometry, normals, degenerates ----
    v0, v1, v2 = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    e0 = v1 - v0
    e1 = v2 - v1
    e2 = v0 - v2
    l0 = np.linalg.norm(e0, axis=1)
    l1 = np.linalg.norm(e1, axis=1)
    l2 = np.linalg.norm(e2, axis=1)
    min_edge = np.minimum(np.minimum(l0, l1), l2)
    max_edge = np.maximum(np.maximum(l0, l1), l2)

    cross_vec = np.cross(e0, v2 - v0)
    dbl_area = np.linalg.norm(cross_vec, axis=1)
    areas = 0.5 * dbl_area

    dup_vert_face = (f[:, 0] == f[:, 1]) | (f[:, 1] == f[:, 2]) | (f[:, 2] == f[:, 0])
    tiny_area = areas < cfg.degenerate_area_mm2
    tiny_edge = min_edge < cfg.degenerate_edge_mm
    is_degenerate = dup_vert_face | tiny_area | tiny_edge
    valid_tri = ~is_degenerate

    # Aspect ratio of non-degenerate triangles (sliver check)
    sliver = valid_tri & ((max_edge ** 2) / np.maximum(areas, 1e-18) > 1e5)

    unit_normals = np.zeros_like(cross_vec)
    unit_normals[valid_tri] = cross_vec[valid_tri] / dbl_area[valid_tri, None]

    e0_u = np.zeros_like(e0)
    e1_u = np.zeros_like(e1)
    e2_u = np.zeros_like(e2)
    e0_u[valid_tri] = e0[valid_tri] / l0[valid_tri, None]
    e1_u[valid_tri] = e1[valid_tri] / l1[valid_tri, None]
    e2_u[valid_tri] = e2[valid_tri] / l2[valid_tri, None]

    # Signed volume of each triangle relative to origin
    tri_signed_vol = np.einsum("ij,ij->i", v0, np.cross(v1, v2)) / 6.0
    total_signed_vol = float(tri_signed_vol.sum())

    # ---- 2. Edge topology: manifoldness, open rims, winding consistency, sewing folds ----
    # Directed half-edges: (u, v) for all 3 edges of all faces
    he_u = np.concatenate([f[:, 0], f[:, 1], f[:, 2]])
    he_v = np.concatenate([f[:, 1], f[:, 2], f[:, 0]])
    he_f = np.tile(np.arange(n_f, dtype=np.int32), 3)

    # Canonical undirected edge key = (min(u, v), max(u, v))
    u_lo = np.minimum(he_u, he_v).astype(np.int64)
    u_hi = np.maximum(he_u, he_v).astype(np.int64)
    edge_key = u_lo * (n_v + 1) + u_hi
    he_dir = (he_u < he_v)  # True if u -> v matches canonical lo -> hi

    order = np.argsort(edge_key)
    sk = edge_key[order]
    sf = he_f[order]
    sd = he_dir[order]

    # Group runs of identical undirected edges
    chg = np.empty(len(sk) + 1, dtype=bool)
    chg[0] = True
    chg[-1] = True
    chg[1:-1] = sk[1:] != sk[:-1]
    starts = np.nonzero(chg)[0]
    counts = np.diff(starts)

    boundary_mask = counts == 1
    manifold_mask = counts == 2
    non_manifold_mask = counts > 2

    n_boundary_edges = int(boundary_mask.sum())
    n_manifold_edges = int(manifold_mask.sum())
    n_non_manifold_edges = int(non_manifold_mask.sum())
    is_watertight = (n_boundary_edges == 0) and (n_non_manifold_edges == 0)

    # Boundary (open rim) loops count
    n_open_rim_loops = 0
    if n_boundary_edges > 0:
        b_idx = order[starts[:-1][boundary_mask]]
        bu, bv = he_u[b_idx], he_v[b_idx]
        b_adj = coo_matrix(
            (np.ones(len(bu) * 2, dtype=np.int8), (np.concatenate([bu, bv]), np.concatenate([bv, bu]))),
            shape=(n_v, n_v),
        )
        # Count connected components among boundary vertices only
        b_verts = np.unique(np.concatenate([bu, bv]))
        sub_adj = b_adj.tocsr()[b_verts][:, b_verts]
        n_open_rim_loops = int(connected_components(sub_adj, directed=False, return_labels=False))

    # Winding consistency & adjacent sharp sewing folds on manifold edges
    m_starts = starts[:-1][manifold_mask]
    f1 = sf[m_starts]
    f2 = sf[m_starts + 1]
    d1 = sd[m_starts]
    d2 = sd[m_starts + 1]
    winding_inconsistent = int((d1 == d2).sum())

    # Dihedral fold angle on valid manifold edges (0 deg = flat, 180 deg = folded back on self)
    both_valid = valid_tri[f1] & valid_tri[f2]
    fold_cos_thresh = float(np.cos(np.radians(cfg.sewing_fold_deg)))
    n_sewing_folds = 0
    sewing_fold_examples: list[dict[str, Any]] = []
    if both_valid.any():
        dots = np.einsum("ij,ij->i", unit_normals[f1[both_valid]], unit_normals[f2[both_valid]])
        # If winding is consistent, outward normals oppose (dot <= -0.996) on a 180 deg fold
        # If winding is flipped on that edge, dot >= +0.996 would look flat; only check consistent edges!
        cons = d1[both_valid] != d2[both_valid]
        fold_hit = cons & (dots <= fold_cos_thresh)
        n_sewing_folds = int(fold_hit.sum())
        if n_sewing_folds > 0:
            fi_hit = np.nonzero(fold_hit)[0][:10]
            f1_v, f2_v = f1[both_valid], f2[both_valid]
            for k in fi_hit:
                a, b = int(f1_v[k]), int(f2_v[k])
                ang = float(np.degrees(np.arccos(np.clip(dots[k], -1.0, 1.0))))
                ctr = (v[f[a]].mean(axis=0) + v[f[b]].mean(axis=0)) * 0.5
                sewing_fold_examples.append(
                    {"faces": [a, b], "fold_deg": round(ang, 2), "xyz_mm": [round(float(c), 2) for c in ctr]}
                )

    # ---- 3. Disconnected islands / shells ----
    # Connect faces sharing any undirected edge (manifold or non-manifold)
    adj_r = np.concatenate([f1, f2])
    adj_c = np.concatenate([f2, f1])
    face_adj = coo_matrix((np.ones(len(adj_r), dtype=np.int8), (adj_r, adj_c)), shape=(n_f, n_f))
    n_islands, labels = connected_components(face_adj, directed=False, return_labels=True)

    # Per-island boundary check & signed volume
    b_face_flag = np.zeros(n_f, dtype=bool)
    if n_boundary_edges > 0:
        b_face_flag[sf[starts[:-1][boundary_mask]]] = True

    islands_info: list[dict[str, Any]] = []
    inverted_islands = 0
    for isl_id in range(n_islands):
        mask = labels == isl_id
        isl_faces = int(mask.sum())
        isl_vol = float(tri_signed_vol[mask].sum())
        isl_open = bool(b_face_flag[mask].any())
        isl_verts = v[np.unique(f[mask])]
        if (not isl_open) and isl_vol < -1e-4:
            inverted_islands += 1
        islands_info.append(
            {
                "island_id": isl_id,
                "faces": isl_faces,
                "watertight": not isl_open,
                "signed_volume_mm3": round(isl_vol, 3),
                "bbox_min_xyz_mm": [round(float(c), 2) for c in isl_verts.min(axis=0)],
                "bbox_max_xyz_mm": [round(float(c), 2) for c in isl_verts.max(axis=0)],
            }
        )
    islands_info.sort(key=lambda r: r["faces"], reverse=True)

    # ---- 4. Spatial-hash broad-phase + exact nonadjacent transverse crossing engine ----
    tri_min = np.minimum(np.minimum(v0, v1), v2)
    tri_max = np.maximum(np.maximum(v0, v1), v2)
    tri_span = tri_max - tri_min

    # Adaptive grid cell size based on median triangle extent (bounded to [0.5, 4.0] mm)
    med_ext = float(np.median(np.max(tri_span[valid_tri], axis=1))) if valid_tri.any() else 1.0
    cell_size = float(np.clip(2.0 * med_ext, 0.5, 4.0))
    origin = tri_min.min(axis=0) - cell_size

    # Pad triangle AABBs by +-near_tol BEFORE grid cell insertion so pairs straddling an
    # exact cell boundary (within near_tol or float64 rounding) are ALWAYS co-indexed.
    c0 = np.floor((tri_min - near_tol - origin) / cell_size).astype(np.int64)
    c1 = np.floor((tri_max + near_tol - origin) / cell_size).astype(np.int64)
    n_cells_per_tri = (c1[:, 0] - c0[:, 0] + 1) * (c1[:, 1] - c0[:, 1] + 1) * (c1[:, 2] - c0[:, 2] + 1)

    large_mask = valid_tri & (n_cells_per_tri > cfg.max_cell_span)
    normal_mask = valid_tri & (~large_mask)

    crossing_map: dict[tuple[int, int], CrossingWitness] = {}
    near_set: set[tuple[int, int]] = set()
    coplanar_set: set[tuple[int, int]] = set()
    total_pairs_tested = 0

    # 4a. Normal triangles via uniform 3D spatial hash grid
    if normal_mask.any():
        norm_ids = np.nonzero(normal_mask)[0]
        # Build (cell_key, tri_id) flat arrays in chunks to keep peak RAM low
        P1, P2 = np.int64(73856093), np.int64(19349663)
        P3 = np.int64(83492791)
        keys_list = []
        tids_list = []
        # Fast path for single-cell triangles (usually 50-70% of triangles!)
        single_m = n_cells_per_tri[norm_ids] == 1
        s_ids = norm_ids[single_m]
        if len(s_ids) > 0:
            sc = c0[s_ids]
            keys_list.append((sc[:, 0] * P1) ^ (sc[:, 1] * P2) ^ (sc[:, 2] * P3))
            tids_list.append(s_ids.astype(np.int32))
        m_ids = norm_ids[~single_m]
        if len(m_ids) > 0:
            mc0, mc1 = c0[m_ids], c1[m_ids]
            exp_k = []
            exp_t = []
            for tid, a, b in zip(m_ids, mc0, mc1):
                for ix in range(int(a[0]), int(b[0]) + 1):
                    kx = np.int64(ix) * P1
                    for iy in range(int(a[1]), int(b[1]) + 1):
                        kxy = kx ^ (np.int64(iy) * P2)
                        for iz in range(int(a[2]), int(b[2]) + 1):
                            exp_k.append(kxy ^ (np.int64(iz) * P3))
                            exp_t.append(int(tid))
            if exp_k:
                keys_list.append(np.asarray(exp_k, dtype=np.int64))
                tids_list.append(np.asarray(exp_t, dtype=np.int32))

        all_keys = np.concatenate(keys_list)
        all_tids = np.concatenate(tids_list)
        ord_k = np.argsort(all_keys)
        sk_g = all_keys[ord_k]
        st_g = all_tids[ord_k]

        chg_g = np.empty(len(sk_g) + 1, dtype=bool)
        chg_g[0] = True
        chg_g[-1] = True
        chg_g[1:-1] = sk_g[1:] != sk_g[:-1]
        g_starts = np.nonzero(chg_g)[0]
        g_counts = np.diff(g_starts)

        batch_a: list[np.ndarray] = []
        batch_b: list[np.ndarray] = []
        batch_len = 0

        for s_idx, cnt in zip(g_starts[:-1], g_counts):
            if cnt < 2:
                continue
            members = st_g[s_idx : s_idx + cnt]
            ii, jj = np.triu_indices(int(cnt), k=1)
            batch_a.append(members[ii])
            batch_b.append(members[jj])
            batch_len += len(ii)
            if batch_len >= cfg.pair_batch_size:
                total_pairs_tested += _evaluate_candidate_pairs(
                    np.concatenate(batch_a),
                    np.concatenate(batch_b),
                    v, f, tri_min, tri_max, unit_normals, e0_u, e1_u, e2_u, valid_tri,
                    cfg, crossing_map, near_set, coplanar_set, near_tol,
                )
                batch_a.clear()
                batch_b.clear()
                batch_len = 0

        if batch_len > 0:
            total_pairs_tested += _evaluate_candidate_pairs(
                np.concatenate(batch_a),
                np.concatenate(batch_b),
                v, f, tri_min, tri_max, unit_normals, e0_u, e1_u, e2_u, valid_tri,
                cfg, crossing_map, near_set, coplanar_set, near_tol,
            )

    # 4b. Large triangles vs all valid triangles (vectorized AABB sweep)
    if large_mask.any():
        large_ids = np.nonzero(large_mask)[0]
        all_valid_ids = np.nonzero(valid_tri)[0]
        for lid in large_ids:
            lmin = tri_min[lid] - near_tol
            lmax = tri_max[lid] + near_tol
            ov = (
                (tri_max[all_valid_ids, 0] >= lmin[0])
                & (tri_min[all_valid_ids, 0] <= lmax[0])
                & (tri_max[all_valid_ids, 1] >= lmin[1])
                & (tri_min[all_valid_ids, 1] <= lmax[1])
                & (tri_max[all_valid_ids, 2] >= lmin[2])
                & (tri_min[all_valid_ids, 2] <= lmax[2])
            )
            others = all_valid_ids[ov]
            others = others[others != lid]
            if len(others) > 0:
                total_pairs_tested += _evaluate_candidate_pairs(
                    np.full(len(others), lid, dtype=np.int32),
                    others.astype(np.int32),
                    v, f, tri_min, tri_max, unit_normals, e0_u, e1_u, e2_u, valid_tri,
                    cfg, crossing_map, near_set, coplanar_set, near_tol,
                )

    cross_list = sorted(crossing_map.values(), key=lambda w: w.depth_mm, reverse=True)
    n_exact = len(cross_list)
    n_nonadj = sum(1 for w in cross_list if w.kind == "nonadjacent_transverse")
    n_shared_v = sum(1 for w in cross_list if w.kind == "shared_vertex_transverse")
    n_gross = sum(1 for w in cross_list if w.depth_mm >= cfg.gross_depth_mm)
    n_fine = n_exact - n_gross
    n_near = len(near_set)
    n_coplanar = len(coplanar_set)
    hotspots = _cluster_hotspots(cross_list, radius_mm=cfg.hotspot_radius_mm)

    # ---- 5. Honest PASS / FAIL / WARN classification (NO depth cut-off for FAIL!) ----
    failures: list[str] = []
    warnings: list[str] = []

    if n_exact > 0:
        max_d = cross_list[0].depth_mm
        failures.append(
            f"EXACT TRANSVERSE SELF-INTERSECTION: {n_exact} triangle pairs "
            f"(nonadjacent={n_nonadj}, shared_vertex={n_shared_v}; "
            f"gross>={cfg.gross_depth_mm}mm={n_gross}, fine<{cfg.gross_depth_mm}mm={n_fine}) "
            f"across {len(hotspots)} spatial hotspot(s), max depth {max_d:.5f} mm "
            f"at {cross_list[0].xyz_mm} (faces {cross_list[0].face_a}, {cross_list[0].face_b})."
        )
    if n_boundary_edges > 0:
        failures.append(f"OPEN RIMS / NOT WATERTIGHT: {n_boundary_edges} boundary edges across {n_open_rim_loops} loop(s).")
    if n_non_manifold_edges > 0:
        failures.append(f"NON-MANIFOLD EDGES: {n_non_manifold_edges} edges shared by >2 faces.")
    if winding_inconsistent > 0:
        failures.append(f"INCONSISTENT WINDING / FLIPPED NORMALS: {winding_inconsistent} manifold edges with opposing winding.")
    if inverted_islands > 0:
        failures.append(f"INVERTED CLOSED SHELL(S): {inverted_islands} watertight island(s) with negative signed volume.")
    if int(is_degenerate.sum()) > 0:
        warnings.append(
            f"DEGENERATE TRIANGLES: {int(is_degenerate.sum())} faces "
            f"(dup_vert={int(dup_vert_face.sum())}, tiny_area={int(tiny_area.sum())}, tiny_edge={int(tiny_edge.sum())})."
        )
    if n_sewing_folds > 0:
        warnings.append(f"ADJACENT SEWING FOLDS (>={cfg.sewing_fold_deg} deg): {n_sewing_folds} manifold edges.")
    if n_islands > 1:
        warnings.append(f"DISCONNECTED ISLANDS: {n_islands} shells (largest={islands_info[0]['faces']} faces).")
    if n_near > 0:
        warnings.append(f"NEAR-CONTACT / GRAZING PAIRS (non-crossing, within {near_tol:.4f} mm): {n_near} pairs.")

    status = "FAIL" if failures else ("WARN" if warnings else "PASS")

    return SurfaceAuditResult(
        identifier=mesh.identifier,
        source_path=mesh.source_path,
        sha256=mesh.sha256,
        status=status,
        duration_s=time.perf_counter() - t0,
        summary={
            "vertices": n_v,
            "faces": n_f,
            "watertight": is_watertight,
            "winding_consistent": winding_inconsistent == 0,
            "signed_volume_mm3": round(total_signed_vol, 3),
            "disconnected_islands": int(n_islands),
            "exact_transverse_crossings": n_exact,
            "nonadjacent_crossings": n_nonadj,
            "shared_vertex_crossings": n_shared_v,
            "gross_self_intersections": n_gross,
            "fine_self_intersections": n_fine,
            "near_contact_grazing_pairs": n_near,
            "coplanar_touching_pairs": n_coplanar,
            "adjacent_sewing_folds": n_sewing_folds,
            "degenerate_triangles": int(is_degenerate.sum()),
            "meta": dict(mesh.meta),
        },
        topology={
            "manifold_edges": n_manifold_edges,
            "boundary_edges_open_rim": n_boundary_edges,
            "open_rim_loops": n_open_rim_loops,
            "non_manifold_edges": n_non_manifold_edges,
            "winding_inconsistent_edges": winding_inconsistent,
            "inverted_closed_islands": inverted_islands,
            "degenerate_duplicate_vertex": int(dup_vert_face.sum()),
            "degenerate_tiny_area": int(tiny_area.sum()),
            "degenerate_tiny_edge": int(tiny_edge.sum()),
            "extreme_sliver_triangles": int(sliver.sum()),
            "adjacent_sewing_fold_edges": n_sewing_folds,
            "sewing_fold_examples": sewing_fold_examples,
        },
        crossings={
            "method": "uniform_3d_spatial_hash + exact_moller_trumbore_transverse_piercing_no_depth_cutoff",
            "candidate_pairs_tested": int(total_pairs_tested),
            "cell_size_mm": round(cell_size, 3),
            "large_triangles_count": int(large_mask.sum()),
            "exact_count": n_exact,
            "nonadjacent_count": n_nonadj,
            "shared_vertex_count": n_shared_v,
            "gross_count": n_gross,
            "fine_count": n_fine,
            "near_contact_grazing_count": n_near,
            "coplanar_touching_count": n_coplanar,
            "max_depth_mm": round(cross_list[0].depth_mm, 6) if cross_list else 0.0,
            "max_gross_depth_mm": round(cross_list[0].depth_mm, 6) if n_gross > 0 else 0.0,
            "hotspots": hotspots,
            "top_witnesses": [
                {
                    "face_a": w.face_a,
                    "face_b": w.face_b,
                    "kind": w.kind,
                    "xyz_mm": w.xyz_mm,
                    "depth_mm": w.depth_mm,
                    "inplane_margin_mm": w.inplane_margin_mm,
                }
                for w in cross_list[: cfg.max_witnesses]
            ],
        },
        islands=islands_info[:20],
        uncertainty={
            "source_dtype": mesh.source_dtype,
            "max_abs_coord_mm": round(max_abs_coord, 3),
            "estimated_ulp_mm": float(f"{ulp_est:.3e}"),
            "exact_plane_eps_mm": cfg.exact_eps_mm,
            "inplane_interior_eps_mm": cfg.inplane_eps_mm,
            "gross_reporting_bucket_mm": cfg.gross_depth_mm,
            "near_contact_band_mm": round(near_tol, 6),
            "shared_vertex_folds_checked": cfg.include_shared_vertex_folds,
            "caveats": [
                "Read-only audit on exported tessellated triangles; no geometry auto-repair performed.",
                "Strict FAIL triggers on ANY genuine transverse crossing (no depth cut-off; depth > 1e-9 mm and strictly inside triangle by > 1e-7 mm). Gross (>=0.02 mm) vs fine (<0.02 mm) buckets are reported for triage.",
                "Shared-edge pairs (>=2 shared vertices) are excluded from transverse piercing (legitimate manifold edge touching) and audited separately via dihedral sewing-fold angles (>= 175 deg) and winding consistency.",
                "Shared-vertex pairs (1 shared vertex) are tested ONLY on their opposite edges not incident on the shared vertex, catching pinched shared-vertex folds without flagging valid vertex fans.",
            ],
        },
        failures=failures,
        warnings=warnings,
    )
