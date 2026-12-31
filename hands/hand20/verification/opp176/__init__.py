"""Investigation-only thumb_opposition 2.5 deg convergence & bifurcation verification (NOT production)."""
from .investigation import (
    DENSE_GRID_2P5,
    KEY_QS,
    NAME,
    TAP_R,
    can_rim_clip_subsampled,
    detect_bifurcation,
    physical_vs_term_motor_gaps,
    rear_stack_metrics,
    resample_bundle,
    solver_identity,
    strip_budget,
)

__all__ = [
    "DENSE_GRID_2P5",
    "KEY_QS",
    "NAME",
    "TAP_R",
    "can_rim_clip_subsampled",
    "detect_bifurcation",
    "physical_vs_term_motor_gaps",
    "rear_stack_metrics",
    "resample_bundle",
    "solver_identity",
    "strip_budget",
]
