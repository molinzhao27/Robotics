"""Reconciled analytic brackets, seat-bearing review, and FEA wrapper for Contour fork_revision.

Assumed design inputs only — NO manufacturing approval, NO 10 N rating, NO lab/creep validation.
First-party portable module; zero host/local paths embedded.
"""
from .brackets import compute_all_brackets, screw_reaction_palmar_press, screw_reaction_dorsal_pull
from .seat_study import evaluate_options, measure_cap_breps, run_reconciled_study

__all__ = [
    'compute_all_brackets', 'screw_reaction_palmar_press', 'screw_reaction_dorsal_pull',
    'evaluate_options', 'measure_cap_breps', 'run_reconciled_study',
]
