"""Conservative coupled normal+tangential Jacobian static payload calculator for Hand20 (Option C)."""
from .calculator import (
    G_STD,
    compute_payload245_report,
    solve_coupled_two_pad_limit,
    static_friction_mass_g,
)

__all__ = [
    "G_STD",
    "compute_payload245_report",
    "solve_coupled_two_pad_limit",
    "static_friction_mass_g",
]
