"""Shared strict tests on unrounded CAD contacts, in link coordinates and millimetres."""
from math import isfinite

ANGLE = 45.
CORE = .50
PULP_INSET_MM = 1.5
PULP_MIN_Y_MM = 10.5


def pulp_contact_ok(contact_y: float, cup_y_min: float) -> bool:
    return (contact_y - cup_y_min) >= PULP_INSET_MM and contact_y >= PULP_MIN_Y_MM


def on_pad(side):
    return bool(abs(side['lateral_deg']) <= ANGLE and -30. <= side['pitch_deg'] <= 80.)


def covered_contact(finger, hit):
    """Check both angular windows and retain the additional little-finger flank condition."""
    f, t = hit['finger'], hit['thumb']
    on = {k: on_pad(hit[k]) for k in ('finger', 'thumb')}
    flank = finger != 'little' or f['point_mm'][0] < -5.
    values = [hit[k] for k in ('exact_gap_mm', 'mesh_gap_mm', 'nail_gap_mm', 'hard_core_gap_mm',
                                'cup_y_min_mm', 'approach_deg')]
    closing = bool(
        all(isfinite(x) for x in (*values, *f['point_mm'], *t['point_mm']))
        and 0. <= hit['approach_deg'] <= ANGLE
        and 0. < hit['exact_gap_mm'] <= .25
        and 0. < hit['mesh_gap_mm'] <= .25
        and hit['nail_gap_mm'] >= CORE and hit['hard_core_gap_mm'] >= CORE
        and pulp_contact_ok(f['point_mm'][1], hit['cup_y_min_mm'])
        and f['point_mm'][2] < 0. and t['point_mm'][2] < 1.5 and flank)
    return dict(on_pad=on, closing=closing)
