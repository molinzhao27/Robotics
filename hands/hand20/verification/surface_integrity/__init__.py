"""Independent, read-only surface integrity audit for HAND20 exported meshes.

Detects nonadjacent transverse self-intersections (distinguished from adjacent
faces, coplanar touching, and float32 quantization noise), flipped/inconsistent
winding, degenerate triangles, open rims, non-manifold edges, sewing folds, and
disconnected islands. Never auto-repairs geometry.
"""
from __future__ import annotations

from .audit import AuditConfig, SurfaceAuditResult, audit_mesh
from .loader import LoadedMesh, discover_export_meshes, load_mesh_file

__all__ = [
    "AuditConfig",
    "LoadedMesh",
    "SurfaceAuditResult",
    "audit_mesh",
    "discover_export_meshes",
    "load_mesh_file",
]
