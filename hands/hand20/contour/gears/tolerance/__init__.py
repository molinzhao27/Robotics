"""Additive tolerance, jam-onset, and metrology sensitivity package for HAND20 Contour m0.5/z20 miter drives.

Strictly read-only on parent gear geometry (no CAD shape modifications).
"""
from .analyze import run_analysis

__all__ = ['run_analysis']
