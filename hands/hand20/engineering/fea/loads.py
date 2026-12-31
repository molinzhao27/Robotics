"""Fingertip and gravity loads carried to a root, from the Slim kinematics (N, mm)."""
from __future__ import annotations

from functools import lru_cache

import numpy as np

from slim import links, profile as P

RATED, PEAK = 350., 900.        # J1506 output torque, N mm. Not a bearing rating.
G_ACCEL = 9.80665e-3            # N / g
DRIVE_MASS_G = 26.0             # published J1506 total mass, g
RHO_G_MM3 = {
    '17-4PH H900 stainless steel': 7.8e-3,
    '7075-T6 aluminium': 2.81e-3,
    'PETG': 1.23e-3,
    'stainless steel': 7.9e-3,
    '1.4567 stainless steel, A2-50': 7.9e-3,
}
# Reference poses for straight and bent load cases.
POSES = {
    'neutral': 'neutral',
    'reach': {'index_mcp': 40., 'middle_mcp': 40., 'ring_mcp': 40., 'little_mcp': 40.},
    'rest': 'rest',
    'hook': {'middle_mcp': 5., 'middle_pip': 85., 'middle_dip': 55.},
    'pinch_middle': 'pinch_middle',
}
# Legacy baseline straight-finger gravity sensitivity (N, N mm), kept for comparison.
GRAVITY = {'middle_spread': (.974, 63.1), 'middle_mcp': (.686, 40.6),
           'index_spread': (.969, 59.4), 'index_mcp': (.681, 37.1)}
DIRECTIONS = {'press': (0., 0., 1.), 'side': (1., 0., 0.), 'pull': (0., 1., 0.)}


def resolve_pose(pose='neutral'):
    return POSES[pose] if isinstance(pose, str) and pose in POSES else pose


def tip_in_drive(joint: str, direction, pose='neutral') -> tuple[np.ndarray, np.ndarray]:
    """Fingertip point and unit force in the drive frame of `joint` for `pose`.

    `press` is the reaction of a palmar push, along the distal link's +Z.
    `side` is along the distal link's +X.
    """
    p_spec = resolve_pose(pose)
    digit = joint.split('_')[0]
    T = np.linalg.inv(P.drive_frame(joint, p_spec))
    tip = T[:3, :3] @ P.tips(p_spec)[digit] + T[:3, 3]
    d = np.asarray(DIRECTIONS[direction] if isinstance(direction, str) else direction, float)
    n = T[:3, :3] @ P.frames(p_spec)[f'{digit}_dip'][:3, :3] @ d
    return tip, n/np.linalg.norm(n)


@lru_cache(maxsize=8)
def _digit_link_masses(digit: str) -> dict[str, list[tuple[float, np.ndarray]]]:
    """Exact CAD solid masses (g) and local COMs in each joint's neutral frame."""
    spread, mcp, pip, dip = (f'{digit}_{s}' for s in ('spread', 'mcp', 'pip', 'dip'))
    parts = [*links.yoke(spread), *links.phalanx(mcp, pip),
             *links.phalanx(pip, dip), *links.terminal(dip)]
    frames_0 = P.frames('neutral')
    out: dict[str, list[tuple[float, np.ndarray]]] = {j: [] for j in (spread, mcp, pip, dip)}
    for part in parts:
        rho = RHO_G_MM3.get(part.material)
        if rho is None or part.link not in out:
            continue
        m = part.shape.Volume()*rho
        c_w = np.array([part.shape.Center().x, part.shape.Center().y, part.shape.Center().z])
        T_inv = np.linalg.inv(frames_0[part.link])
        out[part.link].append((float(m), T_inv[:3, :3] @ c_w + T_inv[:3, 3]))
    # Add distal J1506 drive masses (26 g each) at their drive frame origins on the parent link.
    for parent, child in ((spread, mcp), (mcp, pip), (pip, dip)):
        T_inv = np.linalg.inv(frames_0[parent])
        o_w = P.drive_frame(child, 'neutral')[:3, 3]
        out[parent].append((DRIVE_MASS_G, T_inv[:3, :3] @ o_w + T_inv[:3, 3]))
    return out


def gravity_wrench(joint: str, pose='neutral', down=(0., 0., -1.)) -> tuple[np.ndarray, np.ndarray, float]:
    """Distal gravity force (N), moment about drive origin (N mm), and total distal mass (g).

    Computed directly from the current CAD solids (including steel MCP links) and 26 g drives.
    `down` is a unit vector in world (palm) coordinates.
    """
    p_spec = resolve_pose(pose)
    digit, stage = joint.split('_')
    order = ('spread', 'mcp', 'pip', 'dip')
    downstream = [f'{digit}_{s}' for s in order[order.index(stage):]]
    masses = _digit_link_masses(digit)
    F_pose = P.frames(p_spec)
    T_inv = np.linalg.inv(P.drive_frame(joint, p_spec))
    g_w = np.asarray(down, float)
    g_w = g_w/np.linalg.norm(g_w)
    g_d = T_inv[:3, :3] @ g_w
    total_m = 0.0
    m_c = np.zeros(3)
    for lk in downstream:
        T_lk = T_inv @ F_pose[lk]
        for m_g, c_l in masses[lk]:
            c_d = T_lk[:3, :3] @ c_l + T_lk[:3, 3]
            total_m += m_g
            m_c += m_g*c_d
    F_g = (total_m*G_ACCEL)*g_d
    M_g = np.cross(m_c/total_m, F_g) if total_m > 0 else np.zeros(3)
    return F_g, M_g, float(total_m)


def adverse_down(joint: str, direction, pose='neutral') -> np.ndarray:
    """World `down` unit vector aligned with the tip force direction (worst-case additive gravity)."""
    p_spec = resolve_pose(pose)
    _, n_d = tip_in_drive(joint, direction, p_spec)
    T = P.drive_frame(joint, p_spec)
    return T[:3, :3] @ n_d


def split(point, force, face=9.55):
    """Motor torque and bearing demand of one force at the output face, N mm."""
    m = np.cross(np.asarray(point) - (face, 0, 0), force)
    return {'motor_torque_Nmm': float(m[0]), 'face_moment_Nmm': float(np.hypot(m[1], m[2])),
            'axial_N': float(force[0]), 'radial_N': float(np.hypot(force[1], force[2])),
            'torque_over_rated': float(abs(m[0])/RATED), 'torque_over_peak': float(abs(m[0])/PEAK)}


def section(point, force, y, thickness, width, front=11.2):
    """Beam estimate at a neck section, extreme-fibre MPa. No concentration."""
    m = np.cross(np.asarray(point) - (front - thickness/2, y, 0), force)
    out = 6*abs(m[2])/(width*thickness**2)
    plane = 6*abs(m[0])/(thickness*width**2)
    q = thickness/width
    tau = abs(m[1])*3*(1 + .6095*q + .8865*q**2 - 1.8023*q**3 + .91*q**4)/(width*thickness**2)
    axial = abs(force[1])/(width*thickness)
    return {'thin_bending_MPa': float(out), 'in_plane_bending_MPa': float(plane),
            'axial_MPa': float(axial), 'torsion_shear_MPa': float(tau),
            'M_thin_Nmm': float(m[2]), 'M_plane_Nmm': float(m[0]), 'T_Nmm': float(m[1])}
