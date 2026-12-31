"""Isolated static wrist-feed solver and single-pass lacing geometry (A-A-52081-C-3 target).

Preserves the released slim-palm v1.0 hardware (3.0 mm tie slot Y=1.0..4.0, Z=-2.4..1.52,
arm-face exits, DF57 headers, connectors, taps, base-motor feeds, and all 15 moving crossings).

Supply status: UNCONFIRMED / UNPURCHASED; physical bench fit remains on HOLD.
Target lacing: A-A-52081-C-3 polyester, synthetic rubber finish (nominal 2.16 mm,
range 1.96-2.39 mm x 0.28-0.43 mm), SINGLE PASS ONLY (double pass 2*t + 0.63 can
exceed the 0.96 mm saddle pocket). 4x OD (2.52 mm inner / 2.835 mm centerline at
OD 0.63 mm) is our own provisional static screen only, not a supplier rating.
"""
from __future__ import annotations

from functools import lru_cache

import numpy as np

from slim.wiring import feeds, rod, routes, shapes

OD = float(routes.OD)                               # 0.630 mm
WIRE_R = OD / 2.0                                   # 0.315 mm
PAD = 0.05                                          # solver inter-wire padding (mm)
GAP = 0.65                                          # nominal solver palm-wall margin (mm; >=0.72 mm BRep palm_frame)
GOAL_INNER_OVER_OD = 4.0                            # provisional static screen only
PROVISIONAL_4X_CL = GOAL_INNER_OVER_OD * OD + WIRE_R  # 2.835 mm centerline
NODES = 58
Y_AXIS = np.array([0.0, 1.0, 0.0])

# Actual palm tie slot (slim/palm.py): Y in [1.0, 4.0] (3.00 mm), floor Z = -2.40 mm.
SLOT_Y = (1.0, 4.0)
SLOT_Z_FLOOR = -2.40
SLOT_Z = -2.00                                      # 0.40 mm above slot floor (0.390 nom / 0.305 max band-to-palm > 0.30)

# Target single-pass lacing: A-A-52081-C-3 Size 3 (unconfirmed supply, bench fit on HOLD).
TAPE_W_NOM = 2.16
TAPE_W_MIN = 1.96
TAPE_W_MAX = 2.39
TAPE_T_NOM = 0.36
TAPE_T_MIN = 0.28
TAPE_T_MAX = 0.43
TAPE_Y_NOM = (2.5 - TAPE_W_NOM / 2.0, 2.5 + TAPE_W_NOM / 2.0)  # (1.42, 3.58), centered nominal in slot
TAPE_Y_MAX = (2.5 - TAPE_W_MAX / 2.0, 2.5 + TAPE_W_MAX / 2.0)  # (1.305, 3.695), max Size 3 envelope

# Ceiling level with header wire center (JZ = 5.20 mm); CAD buffer ensures 0.000 mm^3 wire clash.
TAPE_Z_SOLVE = 5.35
TAPE_Z_CAD = 5.50
TAPE_Y_WRIST_FLUSH_NOM = (SLOT_Y[0], SLOT_Y[0] + TAPE_W_NOM)  # (1.00, 3.16), flush against Y=1.00 tie-slot wall
TAPE_Y_WRIST_FLUSH_MAX = (SLOT_Y[0], SLOT_Y[0] + TAPE_W_MAX)  # (1.00, 3.39), flush max Size 3 envelope
TAPE_Y_SOLVE = TAPE_Y_WRIST_FLUSH_MAX                          # wrist-flush max Size 3 (1.00, 3.39): >=4.84x bends & 0.0000 mm^3 nom/max clash
LEGS_SOLVE = (-9.90, 16.45)                         # solver leg walls (0.000000 mm^3 nom & max Size 3 wire clash)
LEGS = (-10.25, 16.85)                              # CAD lacing inner leg X faces (0.3900 mm nom / 0.3050 mm max band-to-palm)

# Modular free arm-end vertical organizer (Y = -25.0 mm, outside 17.6 mm duct, zero added saddle comb).
ARM_CLAMP = {
    'y_mm': -25.0,
    'xs_mm': (-7.10, -2.25, 0.55, 4.60, 7.30),
    'zs_mm': (-0.40, 3.60, -0.40, 3.60, -0.40),     # alternating 2-deck: J1,J3,J5 low; J2,J4 high
    'clock_sign': (+1.0, +1.0, +1.0, -1.0, -1.0),   # +1: Pin 1 bottom -> Pin 4 top; -1: Pin 1 top -> Pin 4 bottom
    'z_pitch_mm': 0.78,                             # vertical intra-row pitch (0.15 mm air gap at clamp)
    'slack_mm': (1.35, 0.90, 0.90, 0.90, 1.25),
}
KNOT = ((17.45, 1.30, 0.50), (19.75, 3.70, 2.90))   # accessible flat-knot envelope on little-finger side

# Fail-closed nominal solver acceptance gates.
RESIDUAL_FAIL_CLOSED = 0.05
STRETCH_FAIL_CLOSED = 5e-4

# Initial seed stations (y, x, z, pitch) per row J1..J5.
GUIDE = (
    ((-10.0, -5.6, 1.4, 0.72), (-3.0, -5.0, 2.7, 0.72), (1.0, -6.8, 3.7, 0.80), (4.0, -8.8, 4.2, 0.95)),
    ((-10.0, -1.7, 4.6, 0.72), (-3.0, -1.7, 4.8, 0.72), (1.0, -2.2, 4.8, 0.80), (4.0, -3.4, 4.9, 0.95)),
    ((-10.0,  1.6, 1.4, 0.72), (-3.0,  2.2, 2.7, 0.72), (1.0,  2.6, 3.9, 0.80), (4.0,  2.9, 4.6, 0.95)),
    ((-10.0,  5.8, 4.6, 0.72), (-3.0,  6.7, 4.8, 0.72), (1.0,  7.7, 4.8, 0.80), (4.0,  9.1, 4.9, 0.95)),
    ((-10.0,  7.8, 1.4, 0.72), (-3.0, 10.6, 2.7, 0.72), (1.0, 12.6, 3.7, 0.80), (4.0, 14.5, 4.2, 0.95)),
)


def endpoints(clamp: dict | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Derive exact 20 wrist endpoints from modular ARM_CLAMP (Y=-25) and unchanged #1 DF57 headers."""
    cfg = ARM_CLAMP if clamp is None else clamp
    y0 = float(cfg['y_mm'])
    xs, zs, clk = cfg['xs_mm'], cfg['zs_mm'], cfg['clock_sign']
    pz = float(cfg['z_pitch_mm'])
    offs = routes.OFFSETS * feeds.ROW
    starts, ends = [], []
    for i in range(5):
        for j, o in enumerate(offs):
            starts.append([xs[i], y0, zs[i] + clk[i] * (j - 1.5) * pz])
            ends.append([feeds.JX[i] + o / (feeds.ROW * routes.PITCH) * feeds.PIN, feeds.JY[0], feeds.JZ])
    return np.asarray(starts, float), np.asarray(ends, float)


def lengths(x: np.ndarray) -> np.ndarray:
    return np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1)


def radius(x: np.ndarray) -> np.ndarray:
    """Smallest centerline bend radius (mm) per wire."""
    return 1.0 / np.maximum(np.linalg.norm(rod.curvature(x), axis=2).max(1), 1e-12)


def inner_over_od(r_center: np.ndarray | float, od: float = OD) -> np.ndarray | float:
    return (np.asarray(r_center) - od / 2.0) / od


@lru_cache(maxsize=1)
def _palm_field():
    return feeds.palm_field(margin=0.0, step=0.2, lo=(-17.0, -26.0, -7.0), hi=(23.0, 11.0, 9.6))


def walls(
    tape_z: float | None = TAPE_Z_SOLVE,
    tape_y: tuple[float, float] = TAPE_Y_NOM,
    gap: float = GAP,
    legs: tuple[float, float] = LEGS_SOLVE,
) -> list:
    f, E = _palm_field(), np.eye(4)
    out = [rod.Field(f.values, f.lo, f.step, gap)]
    if tape_z is not None:
        y0, y1 = tape_y
        out += [
            rod.Box(E, (-20.0, y0, tape_z), (26.0, y1, tape_z + 4.0)),
            rod.Box(E, (legs[0] - 4.0, y0, -7.0), (legs[0], y1, 9.0)),
            rod.Box(E, (legs[1], y0, -7.0), (legs[1] + 4.0, y1, 9.0)),
        ]
    return out


def relax(
    x: np.ndarray,
    length: np.ndarray,
    obstacles: list,
    iters: int = 60,
    ends: tuple[np.ndarray, np.ndarray] | None = None,
    od: float = OD + PAD,
):
    a, b = endpoints() if ends is None else ends
    h = np.asarray(length, float) / (x.shape[1] - 1)
    y = rod.pin(np.array(x, float), [(p, Y_AXIS) for p in a], [(p, Y_AXIS) for p in b], h)
    return rod.relax(y, h, od, obstacles, iters)


def guide() -> np.ndarray:
    a, b = endpoints()
    return np.stack([
        feeds._smooth(
            [
                a[q],
                a[q] + 3.0 * Y_AXIS,
                *(np.array([x + (q % 4 - 1.5) * w, y, z]) for y, x, z, w in GUIDE[q // 4]),
                b[q] - Y_AXIS,
                b[q],
            ],
            NODES,
        )
        for q in range(20)
    ])


def solve_all(*, slack: float | tuple[float, ...] = ARM_CLAMP["slack_mm"], iters: int = 550, fail_closed: bool = True) -> tuple[np.ndarray, dict]:
    """Solve all 20 static wrist wires (J1..J5) under centered single-pass A-A-52081-C-3 lacing."""
    a, b = endpoints()
    x0 = guide()
    W = walls(tape_z=TAPE_Z_SOLVE, tape_y=TAPE_Y_SOLVE, gap=GAP, legs=LEGS_SOLVE)
    s_vec = np.repeat(slack, 4) if np.ndim(slack) == 1 else np.full(20, float(slack))
    # Independent per-row pre-relax (real OD=0.63) before coupled 20-wire equilibrium.
    x_ind = np.zeros_like(x0)
    target_L = np.zeros(20)
    for i in range(5):
        sl = slice(4 * i, 4 * i + 4)
        L0 = lengths(x0[sl]) - 0.4
        s_pin = [(a[q], Y_AXIS) for q in range(4 * i, 4 * i + 4)]
        e_pin = [(b[q], Y_AXIS) for q in range(4 * i, 4 * i + 4)]
        yi, _ = rod.relax(rod.pin(x0[sl].copy(), s_pin, e_pin, L0 / (NODES - 1)), L0 / (NODES - 1), OD, W, 30)
        Lt = L0 + s_vec[sl]
        target_L[sl] = Lt
        yi, _ = rod.relax(rod.pin(yi, s_pin, e_pin, Lt / (NODES - 1)), Lt / (NODES - 1), OD, W, 260)
        x_ind[sl] = yi
    x, info = relax(x_ind, target_L, W, iters, ends=(a, b), od=OD)

    real_L = lengths(x)
    stretch = float(np.abs(real_L / target_L - 1.0).max())
    spacing = float(rod.spacing(x))
    row_min_r = radius(x).reshape(5, 4).min(1)
    res = float(info["residual"])

    summary = {
        "residual": res,
        "stretch": stretch,
        "wire_spacing_mm": spacing,
        "row_min_radius_mm": row_min_r.tolist(),
        "min_radius_mm": float(row_min_r.min()),
        "min_inner_over_od": float(inner_over_od(row_min_r.min())),
        "lengths_mm": real_L.tolist(),
    }
    if fail_closed:
        if res > RESIDUAL_FAIL_CLOSED:
            raise RuntimeError(f"Static wrist solve residual {res:.5f} exceeds fail-closed gate {RESIDUAL_FAIL_CLOSED}")
        if stretch > STRETCH_FAIL_CLOSED:
            raise RuntimeError(f"Static wrist solve stretch {stretch:.6f} exceeds gate {STRETCH_FAIL_CLOSED}")
        if spacing < OD - 0.005:
            raise RuntimeError(f"Static wrist wire spacing {spacing:.4f} mm < OD {OD}")
        if float(row_min_r.min()) < PROVISIONAL_4X_CL:
            raise RuntimeError(f"Static wrist min radius {row_min_r.min():.3f} mm < 4x provisional screen {PROVISIONAL_4X_CL:.3f}")
    return x, summary


def solve_rows(*, slack: float = 1.0, iters: int = 300, fail_closed: bool = True) -> dict[str, tuple[np.ndarray, dict]]:
    """Return {digit: (nodes_4x58x3, summary_metrics)} for integration with slim.wiring.simulate."""
    x, info = solve_all(slack=slack, iters=iters, fail_closed=fail_closed)
    out = {}
    for i, digit in enumerate(feeds.PORTS):
        sl = slice(4 * i, 4 * i + 4)
        xi = x[sl]
        r_min = float(radius(xi).min())
        out[digit] = (
            xi,
            dict(
                lengths=lengths(xi).tolist(),
                min_radius=r_min,
                wire_gap=float(rod.spacing(xi) - OD),
                residual=float(info["residual"]),
            ),
        )
    return out


def inside_perimeter_mm(
    *,
    thickness: float = TAPE_T_NOM,
    z_top: float = TAPE_Z_CAD,
    z_bot: float = SLOT_Z,
    legs: tuple[float, float] = LEGS,
) -> float:
    return float(2.0 * ((legs[1] - legs[0]) + (z_top - z_bot - thickness)))


def lashing(
    *,
    width: float = TAPE_W_NOM,
    thickness: float = TAPE_T_NOM,
    y_center: float | None = None,
    z_top: float = TAPE_Z_CAD,
    z_bot: float = SLOT_Z,
    legs: tuple[float, float] = LEGS,
):
    """Exact CAD solid of the single-pass flat lacing loop (wrist-flush at Y=1.00 by default) and knot envelope."""
    import cadquery as cq

    y0 = SLOT_Y[0] if y_center is None else y_center - width / 2.0
    box = lambda t: cq.Solid.makeBox(
        legs[1] - legs[0] + 2.0 * t,
        width,
        z_top - z_bot - thickness + 2.0 * t,
        cq.Vector(legs[0] - t, y0, z_bot + thickness - t),
    )
    outer, inner = box(thickness), box(0.0)
    turn = lambda s, r: s.fillet(r, cq.Workplane(obj=s).edges("|Y").vals())
    tape = turn(outer, 0.6).cut(turn(inner, 0.3))
    knot = cq.Solid.makeBox(*(np.subtract(KNOT[1], KNOT[0])), cq.Vector(*KNOT[0]))
    return tape, knot


def band_solid():
    """Nominal wrist-flush (Y=1.00..3.16) A-A-52081-C-3 single-pass lacing solid for slim.electronics._band()."""
    return lashing()[0]


def settle_case(
    x_init: np.ndarray,
    target_lengths: np.ndarray,
    obstacle_steps: list[list],
    ends: tuple[np.ndarray, np.ndarray] | None = None,
) -> dict:
    """Re-settle wires under realistic placement/tolerance perturbations (torque-free elastic model)."""
    x = np.array(x_init, float)
    for obs in obstacle_steps:
        for _ in range(4):
            x, info = relax(x, target_lengths, obs, iters=40, ends=ends, od=OD)
            if info["residual"] < 0.3:
                break
    r = radius(x).reshape(5, 4).min(1)
    stretch = float(np.abs(lengths(x) / target_lengths - 1.0).max())
    settled = bool(info["residual"] < 0.5 and stretch < STRETCH_FAIL_CLOSED)
    palm_wall = walls(None, gap=0.0)[0]
    palm_gap = float(palm_wall.gap(x.reshape(-1, 3))[0].min()) - WIRE_R
    min_cl = float(r.min())
    return {
        "settled": settled,
        "meets_4x_provisional": bool(settled and inner_over_od(min_cl) >= GOAL_INNER_OVER_OD),
        "row_radii_mm": [round(float(v), 2) for v in r],
        "worst_center_R_mm": round(min_cl, 2),
        "worst_inner_R_mm": round(min_cl - WIRE_R, 2),
        "worst_inner_over_OD": round(float(inner_over_od(min_cl)), 2),
        "palm_gap_mm": round(palm_gap, 2),
        "residual": round(float(info["residual"]), 4),
        "stretch": round(stretch, 6),
    }


def overlay_static_wrist_npz(shapes_path, summary_path, *, slack: float = 1.0, iters: int = 300) -> dict:
    """Reusable static-only overlay: updates ONLY {digit}.wrist in shapes.npz & summary.json.

    Preserves all moving crossing arrays ({crossing}.angles, {crossing}.nodes, crossings) and
    all five base-motor feeds ({digit}.feed) byte-for-byte from any newer moving-wire snapshot
    (e.g. Route172), then verifies static-vs-moving clearances across neutral/fist/hero/pinch_little.
    """
    import json
    from pathlib import Path
    from slim.wiring import simulate

    sp, jp = Path(shapes_path), Path(summary_path)
    old_npz = {k: v for k, v in np.load(sp).items() if k != "stamp"}
    old_sum = json.loads(jp.read_text())

    rows = solve_rows(slack=slack, iters=iters, fail_closed=True)
    new_npz = dict(old_npz)
    new_fixed = dict(old_sum["fixed"])
    for digit, (xi, metrics) in rows.items():
        new_npz[f"{digit}.wrist"] = np.round(xi, 4).astype("f4")
        new_fixed[f"{digit}.wrist"] = feeds.show(metrics)

    new_stamp = simulate.stamp()
    np.savez_compressed(sp, **{**new_npz, "stamp": new_stamp})
    old_sum["stamp"] = new_stamp
    old_sum["sources"] = simulate.sources()
    old_sum["fixed"] = new_fixed
    jp.write_text(json.dumps(old_sum, indent=1) + "\n")
    return {
        "updated_keys": [f"{d}.wrist" for d in feeds.PORTS],
        "preserved_moving_crossings": len(old_sum["crossings"]),
        "stamp": new_stamp,
        "fixed_wrist_summary": {f"{d}.wrist": new_fixed[f"{d}.wrist"] for d in feeds.PORTS},
    }


if __name__ == "__main__":
    import argparse
    import json

    p = argparse.ArgumentParser(description="Solve and optionally overlay static wrist feeds only.")
    p.add_argument("--overlay-npz", type=str, default=None)
    p.add_argument("--overlay-summary", type=str, default=None)
    a = p.parse_args()
    if a.overlay_npz and a.overlay_summary:
        print(json.dumps(overlay_static_wrist_npz(a.overlay_npz, a.overlay_summary), indent=2))
    else:
        _, info = solve_all(fail_closed=True)
        print(json.dumps(info, indent=2))
