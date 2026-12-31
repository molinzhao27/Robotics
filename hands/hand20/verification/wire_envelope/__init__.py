"""Strict reusable free-wire rear-zone envelope and frozen-export margin gate."""
from .audit import (
    ProvenanceError,
    audit_wiring,
    evaluate_gates,
    measure_mesh_clearance,
    verify_provenance,
)

__all__ = [
    "ProvenanceError",
    "audit_wiring",
    "evaluate_gates",
    "measure_mesh_clearance",
    "verify_provenance",
]
