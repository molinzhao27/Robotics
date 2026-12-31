"""Contour v4.2 alternate precision-machinable hard distal core (tip70 — true 3D & B-Rep screw QA verified).

Drop-in replacement for tip68 with identical API for contour.tip_fit exports, fixing localized
internal M1.6 countersink registration against actual assembled 399-solid STEP hardware.
First-party portable module; zero host/local paths embedded.
"""
from .curves import (
    DIGITS, DIGIT_L3, Y_SPLIT, TENON_SOCKET, SCREW_Y, SCREW_Z, SCREW_R_HEAD, SCREW_HEAD_H,
    hard_tip_bounds, hard_tip_station, panel_a_outer_station, pure_panel_a_outer_station,
)

__all__ = [
    'DIGITS', 'DIGIT_L3', 'Y_SPLIT', 'TENON_SOCKET', 'SCREW_Y', 'SCREW_Z', 'SCREW_R_HEAD', 'SCREW_HEAD_H',
    'hard_tip_bounds', 'hard_tip_station', 'panel_a_outer_station', 'pure_panel_a_outer_station',
]
