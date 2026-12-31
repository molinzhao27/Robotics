"""Physical registration checks for the single right-hand R120 L8 fit kit."""
from __future__ import annotations

import hashlib
import json

import numpy as np


GEOMETRY_SHA256 = '05eed961e9b4912c52dc8ef9b14db0ea3211006c56e434b395e69845eb805504'


def registration(live, frames):
    """Require the complete seat transform, independent of any pose refinements."""
    if (live.get('thumb_roll') != -120 or live.get('thumb_seat_cant_deg') != 8
            or not live.get('tip_profile_c') or live['lengths']['thumb'] != [24.378, 30.815, 28.396]):
        raise ValueError('expected R120 L8 and full-length Option C digits')
    M = np.asarray(next(j['origin'] for j in live['joints'] if j['name'] == 'thumb_mcp'))
    expected = (frames.rot((1, 0, 0), -8) @ frames.shift(y=live['lengths']['thumb'][0])
                @ frames.rot((0, 1, 0), -120))
    if not np.allclose(M, expected, rtol=0, atol=1.e-10):
        raise ValueError('thumb MCP origin must include the lift before span and roll')
    shape = {key: val for key, val in live.items() if key not in ('source', 'poses')}
    actual = hashlib.sha256(json.dumps(shape, sort_keys=True).encode()).hexdigest()
    if actual != GEOMETRY_SHA256:
        raise ValueError('R120 L8 palm, digit or interface geometry changed')
    return dict(model='R120 L8', units='mm', roll_deg=-120, lift_deg=8,
                geometry_sha256=actual,
                cmc_from_mcp=M.tolist(), thumb_axis_to_apex_mm=live['lengths']['thumb'][2])


def check_bores(shape, M):
    """Inspect the cylindrical faces, including the tilted pair on T2 itself."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    M = np.asarray(M)
    axes = {'CMC': np.eye(4), 'MCP': M}
    found = {joint: [] for joint in axes}
    for face in shape.Faces():
        surface = BRepAdaptor_Surface(face.wrapped)
        if surface.GetType() != GeomAbs_Cylinder or abs(surface.Cylinder().Radius() - 1.7) > 1.e-6:
            continue
        a = surface.Cylinder().Axis()
        p, d = np.array(a.Location().Coord()), np.array(a.Direction().Coord())
        for joint, frame in axes.items():
            v, origin = frame[:3, 0], frame[:3, 3]
            direction_error = float(np.linalg.norm(np.cross(v, d)))
            offset = float(np.linalg.norm(np.cross(v, p - origin)))
            if direction_error < 1.e-7 and offset < 1.e-6:
                along = float(np.dot(np.array(face.Center().toTuple()) - origin, v))
                found[joint].append(dict(offset_mm=offset, direction_sine=direction_error, ear_axial_mm=along))
    for joint, faces in found.items():
        if len(faces) != 2 or {np.sign(r['ear_axial_mm']) for r in faces} != {-1, 1}:
            raise ValueError(f'T2 requires two coaxial Ø3.4 mm ears at the physical {joint} axis')
    return found


def print_from_local(mesh, down):
    """Translation after canonical orientation, matching the actual STL exporter."""
    T = np.array(down, float, copy=True)
    b = mesh.copy().apply_transform(T).bounds
    T[:3, 3] -= np.r_[b.mean(0)[:2], b[0, 2]]
    return T
