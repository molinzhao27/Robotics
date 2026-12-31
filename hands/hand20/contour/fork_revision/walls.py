"""Wall and engagement measurements taken on the finished solids."""
from __future__ import annotations
import numpy as np, trimesh, cadquery as cq
from . import parts as P
from .form import M, SPLIT, Cover
from .parts import box, cyl


def mesh(shape, tol=.02, ang=.1):
    v, f = shape.tessellate(tol, ang); return trimesh.Trimesh([a.toTuple() for a in v], f)


def _outer(m, d, tol=.03):
    """Sampled skin of the cap: points on faces that see the cover, not the interface."""
    q, _ = trimesh.sample.sample_surface(m, 60000, seed=5)
    r = np.hypot(q[:, 0], q[:, 1] - P.SCREW_Y)
    sock = (abs(q[:, 0]) <= P.NOSE_X + P.NOSE_AIR + tol) & (q[:, 1] <= P.NOSE_END + P.NOSE_AIR + tol) & (q[:, 2] >= P.NOSE_LOW - P.NOSE_AIR - tol) & (q[:, 2] <= P.FLOOR + tol)
    tang = (q[:, 1] < SPLIT - tol) & ((q[:, 2] <= P.FLOOR + tol) | (abs(q[:, 0]) >= P.SLOT_X - P.TANG_AIR - P.SLOT_R * .3 - tol) | (q[:, 1] < P.SLOT_Y + P.TANG_END + P.SLOT_R + .1))
    return q[~(sock | tang | (r < P.POCKET_R + tol) | (abs(q[:, 1] - SPLIT) < tol))]


def measure(d, fork=None, cap=None):
    fork = fork or P.fork(d).val(); cap = cap or P.cap(d).val(); r = M.digit(d).r_dip
    from scipy.spatial import cKDTree
    skin = cKDTree(_outer(mesh(cap), d))
    def to_skin(s): return round(float(skin.query(mesh(s.val(), .05, .2).sample(20000, seed=2) if hasattr(s, 'val') else s)[0].min()), 3)
    bay = M._c02_bay_cuts(r).val(); tap = cyl('Z', .8, P.TAP_FULL, P.FLOOR, (0, P.SCREW_Y, 0)); pilot = cyl('Z', P.PILOT_R, P.TAP_PILOT, P.FLOOR, (0, P.SCREW_Y, 0))
    slot = P._tongue(P.SLOT_X, P.SLOT_Y, 20, P.SLOT_R).val()
    k = cyl('Z', P.HEAD_D / 2 + .15, P.SEAT, P.SEAT + P.HEAD_K, (0, P.SCREW_Y, 0))
    sock = P._nose(P.NOSE_AIR).intersect(box(-9, 9, SPLIT + .2, 40, -9, 9))
    land = fork.intersect(box(-3.12, 3.12, 13.35, 40, P.FLOOR - .02, P.FLOOR).val()).Volume() / .02
    s = cyl('Z', .8, 0, 5, (0, P.SCREW_Y, 0))
    return dict(cap_skin_to_nose_socket=to_skin(sock), cap_floor_under_head=round(P.SEAT - P.FLOOR, 3),
                cap_pocket_side_wall=round(P.SLOT_X - P.TANG_AIR - P.POCKET_R, 3),
                fork_thread_to_bay=round(tap.val().distance(bay), 3), fork_pilot_to_bay=round(pilot.val().distance(bay), 3),
                fork_slot_to_bay=round(slot.distance(bay), 3), fork_thread_to_nose_end=round(P.NOSE_END - P.SCREW_Y - .8, 3),
                thread_engagement=round(P.FLOOR - P.LEAD - (P.SEAT - P.LENGTH), 3), land_mm2=round(land, 2))


def stack():
    """Screw length against hole depth. ISO 4762 x3 is 2.80 to 3.20 long; the cap floor is allowed +/- 0.10."""
    tip = {k: P.SEAT + df - L for k, L, df in (('nominal', 3.0, 0), ('long', 3.2, 0), ('long_thin_floor', 3.2, -.1), ('short_thick_floor', 2.8, .1))}
    return {k: dict(tip_z=round(z, 2), engaged_mm=round(P.FLOOR - P.LEAD - z, 2), to_flat_bottom_mm=round(z - P.TAP_PILOT, 2), inside_full_thread=bool(z >= P.TAP_FULL - 1e-9)) for k, z in tip.items()}


PAD_Y = dict(little=19.3, middle=22.5)      # pad centres used in the strength study; none set for index and ring
SCREEN_NOTE = ('Screening arithmetic for a hypothetical press, not a rating. Rigid parts, nose ignored, clamp force added in full. '
               'No creep, fatigue, shock, thread roots, print layers or measured material.')


def screen(y, force=10., clamps=(0., 40., 80.)):
    """Screw tension for a fingertip force at height y along the finger. The longer the reach, the higher the tension.

    `press` pushes on the pad and the tang heel is the pivot. `pull` drags the tip the other way: the pivot is the split
    face until the 0.10 mm nose gap closes, then the nose end. Bearing is on the smallest ISO 4762 washer face.
    """
    heel = P.SLOT_Y + P.TANG_END + .4; back = P.SCREW_Y - heel
    head = np.pi / 4 * (2.72 ** 2 - (2 * (P.HOLE_R + P.MOUTH)) ** 2)
    press = force * (y - heel) / back
    pull = {k: force * (y - p) / (p - P.SCREW_Y) for k, p in (('pull_before_nose_touches', SPLIT), ('pull_on_nose', P.NOSE_END))}
    return dict(load_y_mm=round(y, 2), force_N=force, screw_tension_press_N=round(press, 1), **{f'screw_tension_{k}_N': round(v, 1) for k, v in pull.items()},
                head_land_mm2=round(head, 2), bearing_MPa_press_plus_clamp={f'{c:.0f}N': round((press + c) / head, 1) for c in clamps})


def screen_finger(d, end):
    """`end` is the hard end of the cap, read from its solid."""
    return dict(note=SCREEN_NOTE, **({'at_pad_centre': screen(PAD_Y[d])} if d in PAD_Y else {}), at_hard_end=screen(end))


def seat(cap, screw_, fork_):
    """Screw seat read back from finished solids: cone and cylinder faces on the screw axis, and the head fillet gap."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    out = {}
    for n, s in (('cap', cap), ('screw', screw_), ('fork', fork_)):
        for f in s.Faces():
            t = f.geomType(); b = f.BoundingBox()
            if t not in ('CONE', 'CYLINDER') or abs((b.xmin + b.xmax) / 2) > .01 or abs((b.ymin + b.ymax) / 2 - P.SCREW_Y) > .01 or b.xmax > 1.8: continue
            r = [round(e.radius(), 3) for e in f.Edges() if e.geomType() == 'CIRCLE']
            out.setdefault(n, []).append(dict(face=t.lower(), z=[round(b.zmin, 2), round(b.zmax, 2)], diameters=sorted({round(2 * x, 2) for x in r})))
    mouth = max(max(k['diameters']) for k in out['cap'] if k['face'] == 'cone')
    out['fillet_gap_radial_mm'] = round((mouth - 2.00) / 2, 3); out['bearing_width_mm'] = round((2.72 - mouth) / 2, 3); out['bearing_area_mm2'] = round(np.pi / 4 * (2.72 ** 2 - mouth ** 2), 3)
    return out
