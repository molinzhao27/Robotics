"""Angle tolerance, PETG wedge pressure and approach-speed bounds.

python -m engineering.overtravel.bounds RELEASE/assembly.step --strength strength.json --out bounds.json

Hand calculations on measured geometry. The part tolerances are assumptions, no
part has been made. The motor's rotor inertia is not published, so speeds are
given for the links alone and for an assumed rotor. Both ignore motor torque.
"""
from __future__ import annotations

import argparse
import json
from math import asin, degrees, pi, radians, sqrt
from pathlib import Path

import numpy as np

from engineering.overtravel import limiter as L
from engineering.overtravel import release as R
from slim import profile as S

METAL, PRINT = .05, .20             # assumed one-sided error of each machined and printed face, mm
MOTOR_G = 26.                       # published mass of one J1506
RHO = {'17-4': 7.8, '7075': 2.81, 'PETG': 1.27, 'Polyurethane': 1.1, 'SUS': 7.9, 'teel': 7.9, 'Brass': 8.5}
ROTOR = 5e-8 * 100**2               # kg m2 at the output, assumed 5 g at 3.2 mm through 100:1


def tolerance(joint: str, touch_past: float, flex: dict) -> dict:
    """Arch: three machined faces in line, acting at the height of the land."""
    o, n, u = L.far_face(joint)
    z = L.land_top(joint, L.LAND_X[L.kind(joint)])
    p = np.array([o[0] + z * u[0], o[1] + z * u[1]])
    arm = abs(p[1] * n[0] - p[0] * n[1])
    worst = degrees(asin(3 * METAL / arm))
    return {'arm_mm': round(float(arm), 2), 'worst_case_deg': round(worst, 2),
            'earliest_touch_past_limit_deg': round(touch_past - worst, 2),
            'latest_stop_at_rated_deg': round(L.PAST + worst + flex['rated'], 2),
            'latest_stop_at_peak_deg': round(L.PAST + worst + flex['peak'], 2)}


def wedge(joint: str = 'middle_pip', torque: float = .9) -> dict:
    """PIP bar: mean pressure on its land from the exact contact face."""
    child = L.facets(joint)[1] - L.PAST
    best = None
    for f in L.bar(joint).Faces():
        if f.geomType() != 'PLANE':
            continue
        n, c = f.normalAt(), f.Center()
        a = np.degrees(np.arctan2(c.z, c.y)) % 360
        flat = abs(n.y * np.cos(radians(child)) + n.z * np.sin(radians(child)))
        if flat < 1e-6 and abs(a - child) < 1. and c.x > L.BAR_LAND:
            best = f if best is None or f.Area() > best.Area() else best
    c = best.Center()
    arm = float(np.hypot(c.y, c.z))
    force = torque * 1000 / arm
    err = degrees((PRINT + 2 * METAL) / arm)
    return {'torque_Nm': torque, 'land_mm2': round(best.Area(), 2), 'arm_mm': round(arm, 2), 'force_N': round(force, 1),
            'mean_pressure_MPa': round(force / best.Area(), 2), 'worst_case_deg': round(err, 2),
            'touch_past_limit_deg': [round(2.73 - err, 2), round(L.PAST + err, 2)]}


def mass_g(name, shape, material) -> float:
    if 'contacts' in name or 'loom' in name or 'tap_' in name:
        return 0.
    if name.startswith('drive_'):
        return MOTOR_G * (.1 if name.endswith('rotor') else .9)
    return shape.Volume() / 1000 * next((r for k, r in RHO.items() if k in material), 1.3)


def approach(solids, rows, joint, row) -> dict:
    """Speed at which stopping the moving parts alone brings the weaker metal to first yield."""
    F, moving = S.drive_frame(joint), R.subtree(S._BY_NAME[joint].child)
    I = m = 0.
    for n, s in solids.items():
        if rows[n]['link'] in moving:
            g = mass_g(n, s, rows[n]['material'])
            c = s.Center()
            p = F[:3, :3].T @ (np.array([c.x, c.y, c.z]) - F[:3, 3])
            I += g * 1e-3 * (p[1]**2 + p[2]**2) * 1e-6
            m += g
    k = row['torque_Nm'] / radians(row['turn_deg'])         # N m per rad, the arch alone
    out = {'moving_mass_g': round(m, 1), 'link_inertia_kg_m2': float(f'{I:.3g}'),
           'stop_stiffness_Nm_per_deg': round(k * pi / 180, 3)}
    for tag, limit in row['first_yield_Nm'].items():
        out[f'rpm_to_yield_{tag}'] = {
            'links_only': round(limit / sqrt(k * I) * 30 / pi, 1),
            'with_assumed_rotor': round(limit / sqrt(k * (I + ROTOR)) * 30 / pi, 1)}
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', type=Path)
    p.add_argument('--strength', type=Path, required=True)
    p.add_argument('--bench', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    strong, bench = json.loads(a.strength.read_text()), json.loads(a.bench.read_text())
    solids = R.read_step(a.step)
    rows = {q['name']: q for q in json.loads((a.step.parent / 'manifest.json').read_text())['parts']}
    out = {'assumed': {'machined_face_mm': METAL, 'printed_face_mm': PRINT, 'rotor_at_output_kg_m2': ROTOR}}
    for j, r in strong.items():
        flex = {'peak': r['turn_deg'], 'rated': r['turn_deg'] * .35 / r['torque_Nm']}
        out[j] = {**tolerance(j, bench[j]['as_drawn']['back']['past_limit_deg'], flex), **approach(solids, rows, j, r)}
        if j.endswith('_pip'):
            out[j]['bar'] = wedge(j)
        print(j, json.dumps(out[j]))
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
