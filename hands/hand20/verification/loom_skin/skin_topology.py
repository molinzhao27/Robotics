"""Exact topological classification for closed hollow soft-cover skins.

Disambiguates four mutually exclusive regions relative to a watertight hollow
glove/skin mesh whose inner and outer surfaces meet at an open wrist rim:
  - IN_CAVITY: inside the hollow hand cavity (safe clear space)
  - IN_WALL: inside the solid silicone/knit wall
  - EXTERIOR: completely emerged outside the outer skin into free air
  - OPEN_END_RIM: at the open wrist cuff rim (open end allowed)

Standard signed distance to a single watertight hollow shell conflates
IN_CAVITY and EXTERIOR (both have contains==False and d > 0). By splitting
faces above the open wrist rim into connected OUTER and INNER shells via
scipy.sparse.csgraph.connected_components, closest-face labeling plus exact
mesh containment cleanly separates all four states with zero ambiguity.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
import trimesh


class PointClass(IntEnum):
    IN_CAVITY = 0
    IN_WALL = 1
    EXTERIOR = 2
    OPEN_END_RIM = 3


# Face labels on the full watertight hollow mesh
FACE_RIM = 0
FACE_OUTER = 1
FACE_INNER = 2


@dataclass
class SkinClassification:
    """Per-point exact classification and distances against a hollow skin."""
    states: np.ndarray            # (N,) int8 of PointClass
    d_full: np.ndarray            # (N,) unsigned dist to full skin surface (mm)
    d_inner: np.ndarray           # (N,) unsigned dist to INNER cavity wall (mm)
    d_outer: np.ndarray           # (N,) unsigned dist to OUTER skin surface (mm)
    signed_cavity_mm: np.ndarray  # (N,) +d_inner if IN_CAVITY, -d_inner if IN_WALL or EXTERIOR, +d_full if OPEN_END_RIM


class SkinTopology:
    """Precomputed topological & BVH acceleration structure for one hollow skin."""

    def __init__(
        self,
        mesh: trimesh.Trimesh,
        rim_axis: int = 1,
        rim_margin_mm: float = 4.0,
        max_half_wall_mm: float = 1.4,
        kdtree_samples: int = 120000,
    ):
        if not mesh.is_watertight:
            raise ValueError('Skin mesh must be watertight for exact containment')
        self.mesh = mesh
        self.rim_axis = int(rim_axis)
        self.rim_min = float(mesh.bounds[0, self.rim_axis])
        self.rim_cut = self.rim_min + float(rim_margin_mm)
        self.max_half_wall_mm = float(max_half_wall_mm)

        # Split faces above the open wrist rim into connected OUTER and INNER components
        keep = mesh.triangles_center[:, self.rim_axis] > self.rim_cut
        adj = mesh.face_adjacency
        adj_keep = adj[keep[adj[:, 0]] & keep[adj[:, 1]]]
        n_faces = len(mesh.faces)
        graph = csr_matrix(
            (np.ones(len(adj_keep), dtype=np.int8), (adj_keep[:, 0], adj_keep[:, 1])),
            shape=(n_faces, n_faces),
        )
        _, comp_labels = connected_components(graph, directed=False)
        keep_ids = comp_labels[keep]
        vals, cnts = np.unique(keep_ids, return_counts=True)
        if len(vals) < 2:
            raise ValueError(
                f'Expected >=2 components (OUTER & INNER) above rim_cut={self.rim_cut:.2f}, got {len(vals)}'
            )
        order = np.argsort(-cnts)
        c0, c1 = int(vals[order[0]]), int(vals[order[1]])
        a0 = float(mesh.area_faces[comp_labels == c0].sum())
        a1 = float(mesh.area_faces[comp_labels == c1].sum())
        outer_id, inner_id = (c0, c1) if a0 >= a1 else (c1, c0)

        self.face_label = np.full(n_faces, FACE_RIM, dtype=np.int8)
        self.face_label[comp_labels == outer_id] = FACE_OUTER
        self.face_label[comp_labels == inner_id] = FACE_INNER

        self.outer_area_mm2 = max(a0, a1)
        self.inner_area_mm2 = min(a0, a1)
        self.outer_face_count = int(np.sum(self.face_label == FACE_OUTER))
        self.inner_face_count = int(np.sum(self.face_label == FACE_INNER))
        self.rim_face_count = int(np.sum(self.face_label == FACE_RIM))

        # Build dedicated submeshes and BVH ProximityQueries
        self.inner_mesh = mesh.submesh([self.face_label == FACE_INNER], append=True)
        self.outer_mesh = mesh.submesh([self.face_label == FACE_OUTER], append=True)
        self.pq_full = trimesh.proximity.ProximityQuery(mesh)
        self.pq_inner = trimesh.proximity.ProximityQuery(self.inner_mesh)
        self.pq_outer = trimesh.proximity.ProximityQuery(self.outer_mesh)

        # Fast approximate KDTree on full surface for pre-filtering far points
        n_samp = min(kdtree_samples, max(20000, n_faces))
        sp, _ = trimesh.sample.sample_surface(mesh, n_samp, seed=7)
        self._kdtree = cKDTree(sp)

        # CollisionManager (FCL BVH) for exact swept-mesh collision tests
        self._cm = trimesh.collision.CollisionManager()
        self._cm.add_object('skin', mesh)

    @classmethod
    def from_stl(cls, path: Path, **kwargs) -> 'SkinTopology':
        mesh = trimesh.load(str(path), force='mesh')
        return cls(mesh, **kwargs)

    def mesh_collides(self, solid: trimesh.Trimesh) -> tuple[bool, int]:
        """Exact FCL mesh-to-mesh collision test between a swept solid and the skin."""
        hit, contacts = self._cm.in_collision_single(solid, return_data=True)
        return bool(hit), len(contacts)

    def classify_points(self, pts: np.ndarray, near_exact_mm: float = 2.0) -> SkinClassification:
        """Classify 3D points into IN_CAVITY / IN_WALL / EXTERIOR / OPEN_END_RIM.

        Uses fast KDTree prefilter for far points, exact ProximityQuery on all
        points within near_exact_mm (and any point needing inner/outer disambiguation),
        and exact mesh.contains only on points within max_half_wall_mm of the wall.
        """
        pts = np.asarray(pts, dtype=np.float64)
        n = len(pts)
        if n == 0:
            z = np.zeros(0, dtype=np.float64)
            return SkinClassification(np.zeros(0, dtype=np.int8), z, z, z, z)

        # Exact closest point & triangle ID on the full hollow mesh gives both d_full and face_label!
        closest, d_full, tri_id = self.pq_full.on_surface(pts)
        flab = self.face_label[tri_id]

        # Exact containment only needed for points close enough to possibly be inside solid wall
        # AND not cleanly on the outward-normal side of the closest face (dot > 0.35 * d_full).
        vec = pts - closest
        fnorm = self.mesh.face_normals[tri_id]
        dot_n = np.einsum('ij,ij->i', vec, fnorm)
        in_wall = np.zeros(n, dtype=bool)
        wall_cand = np.where((d_full <= self.max_half_wall_mm) & (dot_n <= 0.35 * d_full + 1e-6))[0]
        if len(wall_cand):
            in_wall[wall_cand] = self.mesh.contains(pts[wall_cand])

        states = np.empty(n, dtype=np.int8)
        states[in_wall] = PointClass.IN_WALL
        not_wall = ~in_wall
        states[not_wall & (flab == FACE_INNER)] = PointClass.IN_CAVITY
        states[not_wall & (flab == FACE_OUTER)] = PointClass.EXTERIOR
        states[not_wall & (flab == FACE_RIM)] = PointClass.OPEN_END_RIM

        # Compute exact d_inner and d_outer where needed:
        # - If closest face is INNER and not in_wall, d_inner == d_full!
        # - If closest face is OUTER and not in_wall, d_outer == d_full!
        # - Only evaluate pq_inner on non-IN_CAVITY points (IN_WALL / EXTERIOR / RIM)
        # - Only evaluate pq_outer on IN_WALL points (or EXTERIOR where d_outer == d_full)
        d_inner = d_full.copy()
        need_inner = np.where(states != PointClass.IN_CAVITY)[0]
        if len(need_inner):
            _, d_inner[need_inner], _ = self.pq_inner.on_surface(pts[need_inner])

        d_outer = d_full.copy()
        need_outer = np.where(states != PointClass.EXTERIOR)[0]
        if len(need_outer):
            # Only compute exact d_outer for IN_WALL or close points; far cavity points don't need outer
            need_outer_close = need_outer[d_full[need_outer] <= max(near_exact_mm, self.max_half_wall_mm * 2.0)]
            if len(need_outer_close):
                _, d_outer[need_outer_close], _ = self.pq_outer.on_surface(pts[need_outer_close])

        signed_cavity = np.empty(n, dtype=np.float64)
        signed_cavity[states == PointClass.IN_CAVITY] = d_inner[states == PointClass.IN_CAVITY]
        signed_cavity[states == PointClass.IN_WALL] = -d_inner[states == PointClass.IN_WALL]
        signed_cavity[states == PointClass.EXTERIOR] = -d_inner[states == PointClass.EXTERIOR]
        signed_cavity[states == PointClass.OPEN_END_RIM] = d_full[states == PointClass.OPEN_END_RIM]

        return SkinClassification(
            states=states,
            d_full=d_full,
            d_inner=d_inner,
            d_outer=d_outer,
            signed_cavity_mm=signed_cavity,
        )
