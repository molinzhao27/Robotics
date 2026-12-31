"""Geometric elastic-indentation & contact-stack study for HAND20 Slim distal pads.

Purely geometric analysis from validated mechanical STL layers (no assumed
elastomer modulus, strength, or contact force claims).
"""

from .study import (
    DIGITS,
    INDENT_STEPS_MM,
    USE_DIRECTIONS,
    analyze_digit,
    run_control_shapes,
    run_mesh_convergence,
    run_study,
)

__all__ = [
    "DIGITS",
    "INDENT_STEPS_MM",
    "USE_DIRECTIONS",
    "analyze_digit",
    "run_control_shapes",
    "run_mesh_convergence",
    "run_study",
]
