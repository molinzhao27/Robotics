"""Numerical fidelity audit for HAND20 Slim (s0.2) fingertips.

Read-only technical metrology against the frozen approved middle-finger profile
and per-digit Slim hardware keepouts. No modeling changes.
"""
from __future__ import annotations

from .approved import APPROVED_DIGESTS, ApprovedTarget, load_approved
from .metrics import AuditResult, DigitMetrics, audit_assembly

__all__ = [
    "APPROVED_DIGESTS",
    "ApprovedTarget",
    "AuditResult",
    "DigitMetrics",
    "audit_assembly",
    "load_approved",
]
