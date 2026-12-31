"""First-party skin-material burden & shell-volume verification for HAND20 Slim covers.

Supports both strict validated final release manifests (``hand20.export.v1``) and
live OCCT CAD cover modules (current Slim and future/Opus covers).
"""
from .audit import (
    CoverAudit,
    PartRecord,
    audit_all_covers,
    audit_cover_parts,
    audit_from_manifest,
    audit_historical_tip_handouts,
    classify_part,
    load_materials,
    validate_cover_completeness,
    validate_negative_controls,
)

__all__ = [
    "CoverAudit",
    "PartRecord",
    "audit_all_covers",
    "audit_cover_parts",
    "audit_from_manifest",
    "audit_historical_tip_handouts",
    "classify_part",
    "load_materials",
    "validate_cover_completeness",
    "validate_negative_controls",
]
