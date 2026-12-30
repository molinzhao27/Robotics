"""Deterministic, simulation-only tests of a prescribed Talon motion.

No training, external assets or servo I/O. A free 24 mm cube travels by
two pad contacts. Nothing sets its position after the initial reset.
"""

from __future__ import annotations

import json
import math
from argparse import ArgumentParser
from pathlib import Path

import numpy as np

from .demo import expert
from .geometry import HIGH, LOW, NAMES, TIP, inverse, tcp
from .plant import Plant, Task
from .settings import CAP, PERIOD

# Distances measured from the centre of rotation. All expressed in mm.
REST_R = 300.0
Z_GRIP = 17.8
Z_TRAVEL = 70.0
HOLD = 22.35
OPEN = 38.5
APPROACH = 7.0
# Preserve the original vertical pickup range. Closer in, hold one
# inward pitch throughout the transfer so the cube stays level.
VERTICAL_R = 185.0
INWARD_LEAN = -26.0


def transfer_lean(radius, lean=None):
    """Resolve degrees from vertical once for both ends of a transfer."""
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("Radius must be finite and positive")
    if lean is None:
        return INWARD_LEAN if radius < VERTICAL_R else 0.0
    if not math.isfinite(lean):
        raise ValueError("Lean must be finite")
    return lean


def at(radius, bearing, offset=0.0):
    """Polar point plus a signed offset along the finger closing axis."""
    a = math.radians(bearing)
    return (
        radius * math.cos(a) - offset * math.sin(a),
        radius * math.sin(a) + offset * math.cos(a),
    )


def station(r, z, bearing, width, offset=0.0, lean=0.0):
    """Solve a single pose. With lean, the closing axis follows actual yaw."""
    x, y = at(r, bearing, offset)
    if lean == 0.0:
        return expert(x, y, z, math.radians(bearing), width)
    return inverse(x, y, z, tilt=math.radians(lean - 90.0), width=width)


def rest_radius(lean):
    # Keep space for the elbow to fold with the tool held at constant pitch.
    return max(REST_R, round(205 + TIP * math.sin(math.radians(lean))))


def trajectory(radius, bearing=0.0, lean=None, travel=Z_TRAVEL, outward=False):
    """Fold in before yawing. Face across a radial line when in contact.

    Both pickup and placement are explicit. The hook approaches with the fixed
    finger offset, centres during closing, then backs out before withdrawing.
    """
    lean = transfer_lean(radius, lean)
    if not LOW[0] <= math.radians(bearing) <= HIGH[0]:
        raise ValueError("joint window exceeded: yaw")
    inner = (rest_radius(lean), 0.0, lean)
    outer = (radius, bearing, lean)
    src, dst = (inner, outer) if outward else (outer, inner)
    # Turn just inside home for inward leans to leave room at the J4 stop.
    turn_r = inner[0] + (-5.0 if lean < 0 else 5.0)

    def pose(where, z, width, dy=0.0):
        r, a, t = where
        return np.array([r, z, a, width, dy, t])

    start = pose(inner, travel, 24.0)
    # Start the carry by pulling back before changing the bearing.
    stages = [
        ("face", 4.6, pose((turn_r, src[1], lean), travel, OPEN, -APPROACH)),
        ("approach", 5.0, pose(src, travel, OPEN, -APPROACH)),
        ("descend", 1.6, pose(src, Z_GRIP, OPEN, -APPROACH)),
        ("close", 0.8, pose(src, Z_GRIP, HOLD)),
        ("lift", 1.75, pose(src, travel, HOLD)),
        ("retract", 2.95, pose((turn_r, src[1], lean), travel, HOLD)),
        ("rotate", 4.6, pose((turn_r, dst[1], lean), travel, HOLD)),
        ("reach", 5.0, pose(dst, travel, HOLD)),
        ("lower", 1.65, pose(dst, Z_GRIP, HOLD)),
        ("release", 0.8, pose(dst, Z_GRIP, OPEN, -APPROACH)),
        ("clear", 1.65, pose(dst, travel, OPEN, -APPROACH)),
        ("return", 2.9, pose((turn_r, dst[1], lean), travel, OPEN, -APPROACH)),
    ]
    # Reject impossible endpoints before moving, including the extra yaw
    # needed by the offset open jaw. Intermediate IK stays checked below.
    for _, _, endpoint in stages:
        station(*endpoint)
    for phase, seconds, end in stages:
        if np.array_equal(start, end):
            continue
        pull = phase in ("retract", "return") and start[0] > 360
        if pull:
            # At long extension J2 sees the largest moment. A linear hand
            # path can demand a large elbow rate here. Interpolate angles and
            # keep the tool pitch sum constant for the first part of withdrawal.
            q0, q1 = station(*start), station(*end)
            seconds = 7.7 + 0.055 * (start[0] - 420)
        n = round(seconds / PERIOD)
        for j in range(1, n + 1):
            u = min(j / (n - 8), 1.0)
            w = u**3 * (10 + u * (-15 + 6 * u))
            if pull:
                # Rounded velocity ramps and gradual acceleration as the
                # moment drops. Keep the old model torque limits unchanged.
                a = 0.15
                v = (
                    u**2 / (2 * a)
                    if u < a
                    else 1 - a - (1 - u) ** 2 / (2 * a)
                    if u > 1 - a
                    else u - a / 2
                ) / (1 - a)
                yield phase, q0 + (q1 - q0) * (0.38 * v + 0.62 * v**2.8)
            else:
                yield phase, station(*(start + (end - start) * w))
        start = end


def exercise(
    plant,
    radius=450.0,
    bearing=0.0,
    lean=None,
    mass=7.0,
    outward=False,
    travel=Z_TRAVEL,
    record=None,
    *,
    friction=1.15,
):
    """Check joint limits, contacts, lift and release on the same path."""
    if not all(math.isfinite(v) and v > 0 for v in (mass, friction)):
        raise ValueError("Object mass and pad friction must be finite and positive")
    lean = transfer_lean(radius, lean)
    inner = at(rest_radius(lean), 0)
    outer = at(radius, bearing)
    task = (
        Task(inner, outer, 0.0, mass, friction)
        if outward
        else Task(outer, inner, math.radians(bearing), mass, friction)
    )
    if not plant.audit:
        raise ValueError("Use Plant(audit=True) to catch brief torque clipping.")
    plant.reset(task, station(rest_radius(lean), travel, 0.0, 24.0, lean=lean))
    n, missing = 0, 0
    limit = np.zeros(len(CAP), dtype=int)
    maxerror = 0.0
    margin = 1e6
    height = 1e6
    for phase, q in trajectory(radius, bearing, lean, travel, outward):
        pads = plant.tick(q)
        n += 1
        if phase in ("rotate", "retract", "reach"):
            missing += int(len(pads) != 2)
            height = min(plant.block[2], height)
        margin = min(margin, np.min(np.minimum(plant.d.qpos[:6] - LOW, HIGH - plant.d.qpos[:6])))
        limit += plant.tick_peak >= CAP - 0.0001
        maxerror = max(maxerror, float(np.linalg.norm(tcp(q) - plant.tcp)))
        if record is not None:
            record(phase, q, plant)
    result = plant.metrics()
    result["success"] = bool(
        result["success"] and not missing and height > 42 and margin > 0 and not limit.any()
    )
    return dict(
        radius_mm=radius,
        transfer_station_mm=rest_radius(lean),
        bearing_deg=bearing,
        lean_deg=lean,
        object_g=mass,
        outward=outward,
        travel_mm=travel,
        samples=n,
        lost_pad_ticks=missing,
        saturated_ticks={k: int(v) for k, v in zip(NAMES, limit) if v},
        min_margin_deg=round(float(np.degrees(margin)), 3),
        min_carry_mm=round(float(height), 2),
        peak_tracking_mm=round(maxerror, 3),
        **result,
    )


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("--radius", type=float, default=450.0)
    cli.add_argument("--bearing", type=float, default=0.0)
    cli.add_argument(
        "--lean",
        type=lambda value: None if value == "auto" else float(value),
        metavar="DEG|auto",
        help=f"degrees from vertical, negative inward (auto: {INWARD_LEAN:g} below "
        f"{VERTICAL_R:g} mm, otherwise 0)",
    )
    cli.add_argument("--grams", type=float, default=7.0, help="Mass of the 24 mm free cube")
    cli.add_argument(
        "--friction", type=float, default=1.15, help="Sliding coefficient at both sleeve contacts"
    )
    cli.add_argument("--outward", action="store_true")
    cli.add_argument("--out", type=Path)
    args = cli.parse_args()
    result = exercise(
        Plant(audit=True),
        args.radius,
        args.bearing,
        args.lean,
        mass=args.grams,
        outward=args.outward,
        friction=args.friction,
    )
    result["pad_friction"] = args.friction
    message = json.dumps(result, indent=2)
    print(message)
    if args.out:
        args.out.write_text(message + "\n")
    if not result["success"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
