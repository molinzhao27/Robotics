"""Independent 399-body final-revision audit for Contour fork_revision (`verification.contour_fork`).

Additive, portable verification module and test suite. Zero host/local paths embedded.
"""
from .audit import run_audit

__all__ = ['run_audit']
