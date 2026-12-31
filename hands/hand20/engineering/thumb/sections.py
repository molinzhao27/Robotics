"""Transverse cuts through the opposition yoke for a neutral 2 N tip load."""
from __future__ import annotations

import argparse
import json

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from handcad.core import place


def section(body, tip, y):
    """CAD area and centroidal moments, including all disconnected webs."""
    plane = cq.Face.makePlane(56., 56., (12., y, 0.), (0, 1, 0))
    cut = body.intersect(plane)
    if not cut.Faces() or not cut.isValid():
        raise ValueError(f'Invalid opposition section at Y={y}')
    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(cut.wrapped, props, 1e-7)
    area = props.Mass()
    centre = np.array(props.CentreOfMass().Coord())
    inertia = props.MatrixOfInertia()
    # XZ moments of a section perpendicular to drive Y. Bending stress is
    # linear in X,Z and balances int(sigma * [x,z]) = [Mz,-Mx].
    cov = np.array([[inertia.Value(3, 3), -inertia.Value(1, 3)],
                    [-inertia.Value(1, 3), inertia.Value(1, 1)]])
    x, length, z = np.asarray(tip) - centre
    coeff = np.linalg.solve(cov, [[-length, x, 0.], [0., z, -length]])
    # The support of a skewed cut need not lie at a bounding-box corner.
    # Sample parametric trim curves including both endpoints. The stresses
    # below are per unit force along each possible load direction.
    perimeter = []
    for edge in cut.Edges():
        curve = BRepAdaptor_Curve(edge.wrapped)
        params = np.linspace(curve.FirstParameter(), curve.LastParameter(), 65)
        perimeter.extend(curve.Value(t).Coord() for t in params)
    stress = (np.array(perimeter) - centre)[:, (0, 2)] @ coeff
    stress[:, 1] += 1 / area
    magnitudes = np.linalg.norm(stress, axis=1)
    worst = int(magnitudes.argmax())
    bounds = cut.BoundingBox()
    # The box corners bound stress even on elliptical and skewed cuts.
    box = np.array([[a, b] for a in (bounds.xmin, bounds.xmax)
                    for b in (bounds.zmin, bounds.zmax)])
    bound = (box - centre[[0, 2]]) @ coeff
    bound[:, 1] += 1 / area
    return {
        'y_mm': y, 'webs': len(cut.Faces()), 'area_mm2': area,
        'izz_mm4': cov[0, 0], 'izx_mm4': -cov[0, 1],
        'x_load_MPa': 2 * np.max(abs(stress[:, 0])),
        'z_load_MPa': 2 * np.max(abs(stress[:, 2])),
        'any_direction_MPa': 2 * magnitudes[worst],
        'direction_xyz': (stress[worst] / magnitudes[worst]).tolist(),
        'any_direction_bound_MPa': 2 * np.linalg.norm(bound, axis=1).max(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--slim', action='store_true')
    args = parser.parse_args()
    if args.slim:
        from slim import profile as sk, thumb
    else:
        from handcad import skeleton as sk, thumb
    from verification.clearance.geometry import limit_occt
    limit_occt()
    yoke = next(p for p in thumb.build() if p.name == 'thumb_opposition_yoke')
    local = np.linalg.inv(sk.drive_frame(yoke.link))
    body = place(yoke.shape, local)
    tip = (local @ [*sk.tips()['thumb'], 1.])[:3]
    # Stop before the returning rails and saddle meet the section at Y=12.
    stations = (6., 6.25, 6.4, 6.5, 6.55, 6.62, 6.68, 6.72, 6.85,
                *np.arange(7., 12., .25), 8.55, 10.7, 10.8)
    if args.slim:
        # Additional diagnostic cuts across the bolted flange and downstream
        # shoulder. The former carry bearing reactions, not pure bending.
        stations += (5.5, 5.65, 5.8, 5.89, 5.91, 12., 13., 14., 15., 15.45, 15.6, 15.7)
    rows = [section(body, tip, float(y)) for y in sorted(stations)]
    print(json.dumps(rows, allow_nan=False, indent=2))


if __name__ == '__main__':
    main()
