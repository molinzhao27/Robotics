"""Portable loom-to-skin swept-solid clearance and deformation verification."""
from .skin_topology import SkinTopology, PointClass
from .swept_solid import build_swept_tube, evaluate_crossing_against_skin
from .source_lookup import audit_cover_adaptation

__all__ = [
    'SkinTopology',
    'PointClass',
    'build_swept_tube',
    'evaluate_crossing_against_skin',
    'audit_cover_adaptation',
]
