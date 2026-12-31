"""HAND20 Contour palm, wrist, kinematic layout, and full 20-axis real-CAD integration package.

Drop-in package designed to sit at `hand20/contour/layout/` alongside `gears/`, `cable/`, and `metal/`.
"""
from . import frames, layout, palm_cad

__all__ = ['frames', 'layout', 'palm_cad']
