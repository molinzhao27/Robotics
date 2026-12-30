"""Compare the named Hiwonder HM STEP to the socket, deck and assembled interfaces.

The manufacturer model is optional. The download is deliberately left to the
builder. This datuming is for a particular drawing revision, not an automatic
alignment for arbitrary STEP files. All lengths are in mm.
"""

from __future__ import annotations

import hashlib
from argparse import ArgumentParser
from pathlib import Path

import cadquery as cq
import numpy as np

from .assembly import build
from .base import YAW_Z
from .common import T, rot, transform

REFERENCE = "563126ec7d397ac5922dad63899c6ed7b4fa65404c7c14768f8edfec2ef62d07"


def overlaps(a, b):
    aa, bb = a.BoundingBox(), b.BoundingBox()
    if any(
        getattr(aa, axis + "min") >= getattr(bb, axis + "max")
        or getattr(bb, axis + "min") >= getattr(aa, axis + "max")
        for axis in "xyz"
    ):
        return 0.0, 0.0
    common = a.intersect(b)
    volume = common.Volume()
    if volume < 1e-5:
        return 0.0, 0.0
    bb = common.BoundingBox()
    return volume, min(bb.xlen, bb.ylen, bb.zlen)


def validate(path, slide=True):
    if hashlib.sha256(path.read_bytes()).hexdigest() != REFERENCE:
        raise ValueError("Different reference file. Check the STEP coordinate frame before use.")
    servo = cq.importers.importStep(str(path)).val()
    servo = transform(servo, rot("y", 90) @ T(0, -0.8, -35.34877976))
    deck_frame = rot("x", 90) @ T(z=-YAW_Z)
    design = build()
    errors, tests = [], 0
    for part, shoulder in [(p, False) for p in design.items] + [
        (p, True) for p in design.items if p.name == "04_turntable"
    ]:
        k, body = part.name, part.body
        distances, direction = [0], np.zeros(3)
        if shoulder:
            from deskarm.geometry import SHOULDER

            k = "04_turntable_J2"
            shape = transform(part.local, rot("y", 90) @ T(z=-SHOULDER))
            if slide:
                distances, direction = range(49), np.array([1, 0, 0])
        elif k in ("01_deck", "03_yaw_strap", "04_turntable"):
            shape = transform(part.local, deck_frame)
            if k == "01_deck" and slide:
                distances, direction = range(41), np.array([0, -1, 0])
        elif k in ("09_socket", "25_crown"):
            if k in ("09_socket", "25_crown") and body != "upper":
                continue
            shape = part.shape
            if k != "25_crown" and slide:
                distances, direction = range(49), np.array([1, 0, 0])
        elif body == "upper" and k.startswith("06_upper_"):
            shape = part.local
        else:
            continue
        cases = 0
        for step in distances:
            move = T(*(step * direction))
            for n, solid in enumerate(servo.Solids()):
                placed = transform(solid, move) if step else solid
                volume, thickness = overlaps(placed, shape)
                cases += 1
                if not volume:
                    continue
                record = (k, n, step, round(volume, 6), round(thickness, 6))
                # Imported faces are a few microns off the nominal horn plane.
                # Only these known contact surfaces get that tolerance.
                permitted = (
                    step == 0
                    and (k == "03_yaw_strap" or k.startswith("06_upper_"))
                    and volume < 0.11
                    and thickness < 0.004
                )
                if permitted:
                    print("Seating contact", record, flush=True)
                else:
                    errors.append(record)
        print(k, cases, "solid comparisons", flush=True)
        tests += cases
    if errors:
        raise ValueError(f"Interference (part, solid, travel, volume, thickness) {errors[:10]}")
    print(f"Verified {tests} solid pairs, including {len(servo.Solids())} HM solids.")


if __name__ == "__main__":
    p = ArgumentParser(description=__doc__)
    p.add_argument("step", type=Path)
    p.add_argument("--static", action="store_true", help="skip sampled insertion paths")
    args = p.parse_args()
    validate(args.step, not args.static)
