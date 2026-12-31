"""Slim only: can a finger's max-size DF57H plug + wire pass the palm drop?"""
from __future__ import annotations

import cadquery as cq
import numpy as np
from matplotlib.path import Path as Outline
from scipy.ndimage import label
from scipy.signal import fftconvolve

from .model import Item, _tessellate, placed
from .sweep import insertion

GRID = .1
# Verified official Hirose loose-socket maxima (EDC3-343901-00, EDC-387994-00-01):
# (L width across 4 pins, W length along wire axis, H height).
DF57H_MAX = (6.05, 4.80, 1.35)      # DF57H-4S-1.2C: 5.9±0.15 x 4.6±0.2 x 1.2±0.15 (Slim Option A)
DF57AH_MAX = (6.05, 4.80, 1.55)     # DF57AH-4S-1.2C: 5.9±0.15 x 4.6±0.2 x 1.4±0.15 (Option B)
WIRE_EXIT = (4.23, 3.00, 0.63)      # 4 x 28 AWG OD 0.63 at 1.2 pitch, 3.0 mm straight exit before bend
RESERVATION = (7.4, 3.0)            # Board connector keepout (not the loose plug), for reference
MARGIN = .3                         # Handling/print clearance per side


def _raster(shapes, low, high, z0, z1):
    """True where a straight vertical line is free of every solid."""
    xs, ys = (np.arange(a, b, GRID) for a, b in zip(low, high))
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    points = np.column_stack((X.ravel(), Y.ravel()))
    solid = np.zeros(len(points), bool)
    for body in shapes:
        x0, y0, _, x1, y1, _ = body.bounding_box()
        if x1 < low[0] or x0 > high[0] or y1 < low[1] or y0 > high[1]:
            continue
        cut = body.trim_by_plane((0, 0, 1), z0).trim_by_plane((0, 0, -1), -z1)
        if cut.is_empty():
            continue
        # Test only grid points inside the shadow's own box.
        x0, y0, _, x1, y1, _ = cut.bounding_box()
        some = np.flatnonzero((points[:, 0] >= x0) & (points[:, 0] <= x1)
                              & (points[:, 1] >= y0) & (points[:, 1] <= y1) & ~solid)
        inside = np.zeros(len(some), int)
        for loop in cut.project().simplify(.01).to_polygons():
            inside += Outline(np.vstack([loop, loop[:1]])).contains_points(points[some])
        solid[some[inside % 2 == 1]] = True
    return xs, ys, ~solid.reshape(X.shape)


def _bar(w, h, angle):
    n = int(np.hypot(w, h) / GRID / 2) + 1
    u, v = np.meshgrid(*[np.arange(-n, n + 1) * GRID] * 2, indexing="ij")
    a = np.radians(angle)
    return ((abs(u * np.cos(a) + v * np.sin(a)) <= w / 2)
            & (abs(-u * np.sin(a) + v * np.cos(a)) <= h / 2))


def _fits(free, bar):
    """Centres where the whole bar lies on free cells. The border counts as solid."""
    solid = np.pad(~free, bar.shape[0], constant_values=True).astype(np.float32)
    n = bar.shape[0]
    return (fftconvolve(solid, bar.astype(np.float32), mode="same") < .5)[n:-n, n:-n]


def plug_item(x: float, y: float, z0: float, deg: float,
              dims=DF57H_MAX, wire_exit=WIRE_EXIT, name="df57h_plug") -> Item:
    """3D max-size loose plug oriented nose-first along +Z, plus straight wire exit behind it."""
    from types import SimpleNamespace
    pw, pl, ph = dims
    ww, wl, wh = wire_exit
    plug = cq.Solid.makeBox(pw, ph, pl, (-pw / 2, -ph / 2, 0.))
    if wl > 0:
        tail = cq.Solid.makeBox(ww, wh, wl, (-ww / 2, -wh / 2, -wl))
        shape = plug.fuse(tail)
    else:
        shape = plug
    shape = shape.rotate((0, 0, 0), (0, 0, 1), float(deg)).translate((float(x), float(y), float(z0)))
    part = SimpleNamespace(name=name, link="palm", shape=shape, group="electronics", meta={})
    return Item(part, _tessellate([part])[0])


def turning_clearance(x: float, y: float, z: float, yaw_deg: float, solids,
                      dims=DF57H_MAX, pitches=range(0, 91, 15)):
    """Minimum clearance (or negative clip volume) pitching a max-size plug 0..90 deg."""
    import manifold3d as m3
    pw, pl, ph = dims
    base = m3.Manifold.cube([pw, ph, pl], center=True).rotate([0, 0, float(yaw_deg)])
    worst_g, worst_who = 99.0, None
    for pitch in pitches:
        m = base.rotate([0, float(pitch), 0]).translate([float(x), float(y), float(z)])
        b = m.bounding_box()
        for o in solids:
            if (b[0] > o.box[1][0] + 2.5 or b[3] < o.box[0][0] - 2.5
                    or b[1] > o.box[1][1] + 2.5 or b[4] < o.box[0][1] - 2.5
                    or b[2] > o.box[1][2] + 2.5 or b[5] < o.box[0][2] - 2.5):
                continue
            vol = sum((m ^ s).volume() for s in o.solids)
            if vol > 1e-4:
                return -round(float(vol), 4), f"{pitch}deg/{o.name}"
            g = min(m.min_gap(s, 2.5) for s in o.solids)
            if g < worst_g:
                worst_g, worst_who = g, f"{pitch}deg/{o.name}"
    return round(float(worst_g), 3), worst_who


# Planned drop points relative to baseline SLOT_Y = 43.0 (world X, Y).
DROPS = {"index": (-33., 43.5), "middle": (-8., 44.5), "ring": (13., 44.5), "little": (26., 42.)}


def _drops_for_edge(edge: float) -> dict[str, tuple[float, float]]:
    """Shift planned drop probe points parametrically with palm.SLOT_Y (e.g. 43.0 -> 39.25 on Option C)."""
    dy = float(edge) - 43.0
    return {digit: (x, round(y + dy, 3)) for digit, (x, y) in DROPS.items()}


def openings(hand, solids, edge, z0=-12., z1=9.):
    """One row per finger for the palm gap its loom threads through, guard off, board on.

    Checks 2D cross-section for max-size DF57H-4S-1.2C (6.05 x 1.35 nose-first,
    6.05 x 4.80 flat), DF57AH-4S-1.2C (6.05 x 1.55), board reservation (7.4 x 3.0),
    and four unhoused wires, then sweeps the full 3D plug + straight wire exit
    (6.05 x 4.80 x 1.35 + 3.0 mm wire) vertically through the gap for both
    installation (up) and withdrawal (down).
    """
    bases = [hand.sk.drive_frame(c[0])[:3, 3] for d, c in hand.digits.items() if d != "thumb"]
    low = min(p[0] for p in bases) - 25, edge - 6
    high = max(p[0] for p in bases) + 25, max(p[1] for p in bases) + 30
    xs, ys, free = _raster([s for i in solids for s in i.solids], low, high, z0, z1)
    parts, _ = label(free)
    outside = set(np.unique(np.r_[parts[0], parts[-1], parts[:, -1]]))
    band = (ys > edge - 5) & (ys < edge + 6)
    sizes = {
        "df57h_nose": (DF57H_MAX[0] + 2 * MARGIN, DF57H_MAX[2] + 2 * MARGIN),
        "df57h_nose_bare": (DF57H_MAX[0], DF57H_MAX[2]),
        "df57ah_nose": (DF57AH_MAX[0] + 2 * MARGIN, DF57AH_MAX[2] + 2 * MARGIN),
        "df57h_flat": (DF57H_MAX[0] + 2 * MARGIN, DF57H_MAX[1] + 2 * MARGIN),
        "df57h_flat_bare": (DF57H_MAX[0], DF57H_MAX[1]),
        "reservation": (RESERVATION[0] + 2 * MARGIN, RESERVATION[1] + 2 * MARGIN),
        "reservation_bare": RESERVATION,
        "four_wires": (3.0 + 2 * MARGIN, 0.9 + 2 * MARGIN),
    }
    scene = placed(solids)
    rows = []
    for digit, (x, y) in _drops_for_edge(edge).items():
        n = parts[np.argmin(abs(xs - x)), np.argmin(abs(ys - y))]
        if not n:
            rows.append({"stage": "D5", "kind": "opening", "part": f"{digit} drop", "status": "blocked",
                         "fits": "drop point is solid", "blockers": []})
            continue
        cells = np.argwhere((parts == n) & band)
        lo, hi = cells.min(0), cells.max(0) + 1
        own = np.pad((parts == n)[lo[0]:hi[0], lo[1]:min(hi[1] + 60, len(ys))], 1)
        fits = {}
        best_pose = None
        for name, (w, h) in sizes.items():
            ok_any = False
            for a in range(0, 180, 5):
                mask = _fits(own, _bar(w, h, a))
                if mask.any():
                    ok_any = True
                    if name in ("df57h_nose", "df57h_nose_bare") and best_pose is None:
                        ij = np.argwhere(mask)
                        mid = ij[len(ij) // 2]
                        best_pose = (float(xs[lo[0] + mid[0] - 1]), float(ys[lo[1] + mid[1] - 1]), int(a))
                    break
            fits[name] = ok_any
        closed = n not in outside
        plug_clear, least_gaps, blockers = False, [], []
        turn = None
        if best_pose is not None:
            mover = plug_item(best_pose[0], best_pose[1], -15., best_pose[2])
            gaps = {}
            hits = insertion(placed([mover]), scene, [0, 0, 1], 28., gaps=gaps)
            plug_clear = not hits
            least_gaps = sorted((*v, a, b) for (a, b), v in gaps.items())[:3]
            blockers = [[a, b, *v] for (a, b), v in sorted(hits.items())]
            if closed:
                p_gap, p_who = turning_clearance(best_pose[0], best_pose[1], -13.5, best_pose[2], solids)
                d_gap, d_who = turning_clearance(best_pose[0], best_pose[1], 7.5, best_pose[2], solids)
                turn = {"palmar_z-13.5": [p_gap, p_who], "dorsal_z+7.5": [d_gap, d_who]}
        if (fits["df57h_nose"] and plug_clear) or (not closed and fits["four_wires"]):
            status = "ok"
        elif (fits["df57h_nose_bare"] and plug_clear) or (fits["df57h_nose"] and not plug_clear):
            status = "tight"
        else:
            status = "blocked"
        rows.append({
            "stage": "D5", "kind": "opening",
            "part": f"{digit} gap x {xs[lo[0]]:.1f}..{xs[hi[0]-1]:.1f}, y {ys[lo[1]]:.1f}..{ys[hi[1]-1]:.1f}",
            "status": status, "closed": bool(closed), "fits": fits,
            "plug_3d_clear": plug_clear,
            "plug_3d_pose": [round(best_pose[0], 2), round(best_pose[1], 2), best_pose[2]] if best_pose else None,
            "turn_clearance": turn,
            "least_gaps": least_gaps, "blockers": blockers,
        })
    return rows
