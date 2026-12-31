"""Split each committed loom curve into flatwise and edgewise bending. No solids are built.

From the HAND20 directory: PYTHONPATH=. python -B verification/electrical/flex.py
Needs cadquery 2.8.0, numpy, scipy. Reads handcad.electronics private route builders.
"""
import json
import numpy as np
from scipy.interpolate import BSpline
import handcad.electronics as e
from handcad.skeleton import drive_frame, frames, joints

e._ribbon = np.asarray  # Keep the control sections, skip the solid
WIRES = 3.2             # Outer wire centres, four 0.8 wires side by side
rows = []


def add(name, sec, joint=None, axis=None):
    n = len(sec)
    k = np.r_[[0]*4, range(1, n-3), [n-3]*4].astype(float)
    t = np.linspace(0, n-3, 4001)
    c = BSpline(k, sec[:, 0], 3)
    w = BSpline(k, sec[:, 1], 3)(t)
    d1, d2 = c(t, 1), c(t, 2)
    v = np.linalg.norm(d1, axis=1)
    tan = d1 / v[:, None]
    curve = (d2 - (d2*tan).sum(1)[:, None]*tan) / v[:, None]**2
    wide = np.linalg.norm(w, axis=1)
    edge = np.abs((curve * w / wide[:, None]).sum(1))
    flat = np.sqrt(np.maximum((curve**2).sum(1) - edge**2, 0))
    r = {"span": name, "length_mm": round(float(np.trapezoid(v, t)), 1),
         "min_R_mm": round(float(1/np.linalg.norm(curve, axis=1).max()), 2),
         "min_R_flat_mm": round(float(1/max(flat.max(), 1e-9)), 2),
         "min_R_edge_mm": round(float(1/edge.max()), 2) if edge.max() > 1e-6 else None}
    if joint:
        normal = sec[0, 2] / np.linalg.norm(sec[0, 2])
        lo, hi = joint.limits
        r |= {"crosses": joint.name, "normal_dot_axis": round(abs(float(normal @ axis)), 3),
              "max_deg": max(abs(lo), abs(hi)),
              "outer_wire_difference_mm": round(float(WIRES*np.radians(max(abs(lo), abs(hi)))), 2)}
    rows.append(r)


world = frames()
for i, digit in enumerate(e.PORTS):
    chain = [j for j in joints() if j.digit == digit]
    base = world[chain[0].name]
    add(f"wrist to J{i+1}", e._wrist(i-2))
    add(f"J{i+6} to {chain[0].name}",
        e._thumb_feed(base) if digit == "thumb" else e._spread_feed(8*i-16, base))
    add(f"{chain[0].name} to {chain[1].name}", e._turn(digit == "thumb"), chain[0],
        np.asarray(chain[0].axis, float))
    for a, b in zip(chain[1:], chain[2:]):
        start = drive_frame(a.name)
        axis = np.linalg.inv(start)[:3, :3] @ world[a.name][:3, :3] @ np.asarray(a.axis, float)
        add(f"{a.name} to {b.name}", e._span(start, drive_frame(b.name)), a, axis)
print(json.dumps(rows, indent=1))
