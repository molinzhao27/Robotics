"""Investigation-only thumb_cmc 2.5 deg convergence, BRep tap clip & bifurcation verification (NOT production)."""
from .investigation import (
    DENSE_GRID_2P5,
    NAME,
    PASS_R,
    STATOR_R,
    TAP_R,
    audit_tap_brep,
    detect_hysteresis,
    physical_vs_term_motor_gaps,
    real_obs,
    solver_identity,
)

__all__ = [
    "DENSE_GRID_2P5",
    "NAME",
    "PASS_R",
    "STATOR_R",
    "TAP_R",
    "audit_tap_brep",
    "detect_hysteresis",
    "physical_vs_term_motor_gaps",
    "real_obs",
    "solver_identity",
]
