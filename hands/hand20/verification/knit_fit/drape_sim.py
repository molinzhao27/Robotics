"""Lightweight 1-thread CPU tension-only mass-spring drape & buckling sample (pure NumPy).

Dimensionless buckling demonstration (NO yarn modulus, material force, or fatigue claims).
"""
from __future__ import annotations
import numpy as np


def simulate_sleeve_drape(
    s_mm: np.ndarray,
    r_form_mm: np.ndarray,
    c_knit_mm: np.ndarray,
    axial_scale: float = 1.0,
    n_theta: int = 36,
    k_bend_ratio: float = 0.005,
    n_steps: int = 320,
    dt: float = 0.12,
    damping: float = 0.88,
) -> dict:
    nz = len(s_mm)
    nt = int(n_theta)
    theta = np.linspace(0.0, 2.0 * np.pi, nt, endpoint=False)

    l0_h = (c_knit_mm / nt)[:, None]
    ds_form = np.diff(s_mm)
    l0_z = (ds_form / max(axial_scale, 0.25))[:, None]

    rng_mode = 0.02 * np.cos(4.0 * theta)[None, :] + 0.015 * np.sin(
        3.0 * np.pi * (s_mm - s_mm[0]) / max(s_mm[-1] - s_mm[0], 1.0)
    )[:, None]
    r_target_slack = np.maximum(r_form_mm[:, None], (c_knit_mm / (2.0 * np.pi))[:, None])
    r = r_target_slack + np.abs(rng_mode) + 0.02
    z = np.repeat(s_mm[:, None], nt, axis=1)

    vr = np.zeros_like(r)
    vz = np.zeros_like(z)
    r_min = np.repeat(r_form_mm[:, None], nt, axis=1)
    cos_t = np.cos(theta)[None, :]
    sin_t = np.sin(theta)[None, :]

    for _ in range(n_steps):
        x = r * cos_t
        y = r * sin_t
        fr = np.zeros_like(r)
        fz = np.zeros_like(z)

        for shift in (-1, 1):
            xr = np.roll(x, shift, axis=1)
            yr = np.roll(y, shift, axis=1)
            zr = np.roll(z, shift, axis=1)
            dx, dy, dz = xr - x, yr - y, zr - z
            dist = np.sqrt(dx * dx + dy * dy + dz * dz) + 1e-9
            stretch = np.maximum(0.0, dist - l0_h)
            comp = np.maximum(0.0, l0_h - dist)
            f_mag = (stretch / (l0_h + 1e-9)) - 0.15 * (comp / (l0_h + 1e-9))
            fr += f_mag * ((dx * cos_t + dy * sin_t) / dist)
            fz += f_mag * (dz / dist)

        dx_a = x[1:] - x[:-1]
        dy_a = y[1:] - y[:-1]
        dz_a = z[1:] - z[:-1]
        dist_a = np.sqrt(dx_a * dx_a + dy_a * dy_a + dz_a * dz_a) + 1e-9
        stretch_a = np.maximum(0.0, dist_a - l0_z)
        comp_a = np.maximum(0.0, l0_z - dist_a)
        fa_mag = (stretch_a / (l0_z + 1e-9)) - 0.25 * (comp_a / (l0_z + 1e-9))
        fr_a = fa_mag * ((dx_a * cos_t + dy_a * sin_t) / dist_a)
        fz_a = fa_mag * (dz_a / dist_a)
        fr[:-1] += fr_a
        fr[1:] -= fr_a
        fz[:-1] += fz_a
        fz[1:] -= fz_a

        lift = r - r_min
        lap_t = np.roll(lift, 1, axis=1) + np.roll(lift, -1, axis=1) - 2.0 * lift
        lap_z = np.zeros_like(lift)
        lap_z[1:-1] = lift[2:] + lift[:-2] - 2.0 * lift[1:-1]
        fr += k_bend_ratio * (lap_t + lap_z)
        fz[-1, :] = 0.0
        fz[0, :] = 0.0

        vr = damping * vr + dt * fr
        vz = damping * vz + dt * fz
        r = r + dt * vr
        z = z + dt * vz

        contact = r < r_min
        r[contact] = r_min[contact]
        vr[contact] = np.maximum(0.0, vr[contact])
        z = np.clip(z, s_mm[0], s_mm[-1])

    lift_final = r - r_min
    station_max_lift = lift_final.max(axis=1)
    station_wrinkle_ptp = lift_final.max(axis=1) - lift_final.min(axis=1)

    return {
        'axial_scale': round(float(axial_scale), 4),
        'k_bend_ratio': float(k_bend_ratio),
        'max_radial_lift_mm': round(float(station_max_lift.max()), 3),
        'max_wrinkle_ptp_mm': round(float(station_wrinkle_ptp.max()), 3),
        'root_max_lift_mm': round(float(station_max_lift[0]), 3),
        'wrinkled_stations_gt_0p25mm': int(np.sum(station_max_lift > 0.25)),
        'station_max_lift_mm': [round(float(v), 3) for v in station_max_lift],
    }
