"""Verify the Talon workspace against sliced mass, collision primitives and the export solids.

No policy, actuator interface or physical measurements.
"""

from __future__ import annotations

import itertools
import json
import math
from argparse import ArgumentParser
from xml.etree import ElementTree as ET

import numpy as np
from manifold3d import Manifold

from deskarm.geometry import (
    EXAMPLE,
    HIGH,
    LOW,
    PROFILE,
    REACHING,
    ROOT,
    frames,
    inverse,
)
from deskarm.plant import Plant
from deskarm.reach import HOLD, INWARD_LEAN, OPEN, Z_GRIP, Z_TRAVEL, exercise, station
from deskarm.settings import CAP

from .clearance import disjoint
from .contact_check import key_clearance
from .fold_check import audit as elbow_audit
from .verify import Check

STATIC = (("assembled", EXAMPLE), ("profile", PROFILE), ("open", REACHING))
STATIC += (("desk view", np.radians([4, 69, -84, -72, 80, 6])),)
# Report cases independently. The target is a single 7 g, 24 mm practice cube.
NEAR = (80, 100, 130, 160)
STRAIGHT = (155, 160)
VERTICAL = (200, 250, 350, 400, 425, 450)
SLOPE = (460, 480, 500)
LEAN = 20.0
AZIMUTHS = (-70, 0, 70)
# Very steep reaches are straight-ahead, experimental probes only.
PROBES = ((520, 30), (540, 45), (550, 50), (560, 55))


def workspace():
    for degrees, radii in (
        (INWARD_LEAN, NEAR),
        (0, STRAIGHT),
        (0, range(200, 451, 10)),
        (LEAN, range(450, 501, 10)),
    ):
        for r, z in itertools.product(radii, (Z_GRIP, 44.0, Z_TRAVEL)):
            for yaw in AZIMUTHS if r in (*NEAR, *STRAIGHT, 200, 400, 450, 500) else (0,):
                for width in (HOLD, OPEN):
                    offset = -7 if width == OPEN else 0
                    yield (
                        f"{r} mm × {z} mm, yaw {yaw}°, lean {degrees}°, {width} mm",
                        station(r, z, yaw, width, offset, degrees),
                    )


def check_adjacent(check):
    """Isolate each moving pair to check all new channel contacts through pitch."""
    counts = {}
    for j, a, b in [(1, "turret", "upper"), (2, "upper", "fore"), (3, "fore", "wrist")]:
        fixed = [(n, s) for n, g, s in zip(check.names, check.group, check.shapes) if g == a]
        moving = [(n, s) for n, g, s in zip(check.names, check.group, check.shapes) if g == b]
        lo, hi = np.rint(np.rad2deg([LOW[j], HIGH[j]])).astype(int)
        for angle in range(lo, hi + 1):
            q = np.zeros(6)
            q[j] = math.radians(angle)
            f = frames(q)
            rel = np.linalg.inv(f[a]) @ f[b]
            for name, part in moving:
                other = part.transform(rel[:3])
                for ref, s in fixed:
                    if disjoint(s, other):
                        continue
                    v = (s ^ other).volume()
                    if v > 0.02:
                        raise ValueError((j + 1, angle, ref, name, v))
        counts[f"J{j + 1}"] = int(hi - lo + 1)
    return counts


class MeshReplay:
    """Compare the moved parts and actual cube transform, allowing the compliant liners."""

    def __init__(self, ck, self_check=False):
        self.self_check = self_check
        self.body_checks = 0
        self.ck = ck
        self.cube = Manifold.cube((24, 24, 24), center=True)
        self.hits = set()
        self.minimum = 1e6
        self.rigid = 0.0
        self.n = 0
        self.samples = 0

    def __call__(self, phase, q, plant):
        self.n += 1
        # The physics engine watches *every* substep. Mesh checks are sampled.
        if self.n % 8:
            return
        self.samples += 1
        f = frames(plant.d.qpos[:6])
        if self.self_check and self.n % 48 == 0:
            self.body_checks += 1
            hit = self.ck.overlaps_at(f)
            if hit:
                raise ValueError((phase, hit))
        block = plant.d.body("block")
        obj = self.cube.transform(np.c_[block.xmat.reshape(3, 3), block.xpos * 1000])
        for name, body, s in zip(self.ck.names, self.ck.group, self.ck.shapes):
            if body not in ("hand", "hook"):
                continue
            moved = s.transform(f[body][:3])
            self.minimum = min(self.minimum, moved.bounding_box()[2])
            if self.minimum < -0.02:
                raise ValueError(f"desk strike at {phase}, {name}")
            if not disjoint(moved, obj):
                volume = (moved ^ obj).volume()
                if name.endswith(("/grip_liner", "/38_round_tip_TPU")):
                    if volume > 0.02:
                        self.hits.add(str(body))
                else:
                    self.rigid = max(self.rigid, volume)
                    if volume > 0.02:
                        raise ValueError((phase, name, volume))

    def result(self):
        if self.hits != {"hand", "hook"}:
            raise ValueError(f"missing contact on replay: {self.hits}")
        return dict(
            arm_mesh_samples=self.body_checks,
            tool_mesh_samples=self.samples,
            desk_gap_mm=round(self.minimum, 3),
            max_rigid_overlap_mm3=round(self.rigid, 4),
        )


def loads(plant):
    rows = []
    for r, lean in [
        (300, 0),
        (350, 0),
        (400, 0),
        (425, 0),
        (450, 0),
        (480, LEAN),
        (500, LEAN),
        *PROBES,
    ]:
        plant.reset(q=station(r, Z_GRIP, 0, 24, lean=lean))
        moment = float(plant.d.qfrc_bias[1])
        rows.append(
            dict(
                radius_mm=r,
                lean_deg=lean,
                empty_nm=round(moment, 4),
                with_cube_nm=round(moment + 9.81e-6 * r * 7, 4),
            )
        )
    return rows


def window(z):
    radii = []
    for r in range(10, 660):
        try:
            inverse(r, 0, z, width=24)
        except ValueError:
            continue
        radii.append(r)
    return [min(radii), max(radii)]


def mesh_checks(ck):
    poses = 0
    for name, q in itertools.chain(STATIC, workspace()):
        hits = ck.overlaps(q, static=poses == 0)
        if hits:
            raise ValueError((name, hits))
        poses += 1
    print(f"{poses} complete assembly poses clear", flush=True)
    fold = elbow_audit()
    # Guard both handed channels against the other link, the black socket,
    # the crown and the head envelopes. Check the actuator disc separately.
    for side in "LR":
        for fixture in (f"06_upper_{side}", "09_socket"):
            gap = fold["pairs"][f"upper/{fixture} vs fore/07_forearm_{side}"]["gap_mm"]
            if gap < 1.2:
                raise ValueError((fixture, side, gap))
    for pair, row in fold["pairs"].items():
        limit = 0.60 if pair.endswith("/J3_horn") else 0.80
        if row["gap_mm"] < limit:
            raise ValueError((pair, row))
    return dict(
        assembly_poses=poses,
        adjacent_poses=check_adjacent(ck),
        volume_tolerance_mm3=0.02,
        elbow=fold,
    )


def checks():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("--only", choices=("mesh", "motion", "keys"))
    arg = cli.parse_args()
    fixtures = [
        ET.parse(ROOT / f"sim/{name}.xml").find('worldbody/body[@name="base"]')
        for name in ("deskarm", "keypad")
    ]
    if (
        fixtures[0] is None
        or fixtures[1] is None
        or ET.tostring(fixtures[0]).strip() != ET.tostring(fixtures[1]).strip()
    ):
        raise ValueError("Inconsistent MuJoCo models. Rebuild using python -m cad.mjcf.")
    ck = Check()
    p = Plant(audit=True)
    data = dict(
        assumptions="Unobstructed flat desk, ideal rigid mount, nominal masses. No measured payload, servo heating, wire drag, electrical limits, structural compliance or backlash.",
        torque_caps_nm=CAP.tolist(),
        loaded_moments=loads(p),
        vertical_kinematics_mm={"pickup": window(Z_GRIP), "carry": window(Z_TRAVEL)},
    )
    if arg.only in (None, "mesh"):
        data["clearance"] = mesh_checks(ck)
        print(data["clearance"], flush=True)
    if arg.only in (None, "keys"):
        data["keypad"] = key_clearance()
    if arg.only in (None, "motion"):
        rows = []
        for angle, radii in [(INWARD_LEAN, NEAR), (0, STRAIGHT), (0, VERTICAL), (LEAN, SLOPE)]:
            for r, a, out in itertools.product(radii, AZIMUTHS, (False, True)):
                reporter = MeshReplay(
                    ck,
                    self_check=r in (*NEAR, *STRAIGHT)
                    or (a == 0 and not out and r in (200, 400, 450, 500)),
                )
                row = exercise(
                    p, r, a, None if angle == INWARD_LEAN else angle, outward=out, record=reporter
                )
                if not row["success"] or row["lean_deg"] != angle:
                    raise ValueError(row)
                row.update(reporter.result())
                rows.append(row)
                if out and a == AZIMUTHS[-1]:
                    print(f"{r} mm at {angle}° · {len(rows)} transfers passed", flush=True)
        data["transfers"] = rows
        probes = []
        for r, angle in PROBES:
            for out in (False, True):
                replay = MeshReplay(ck, self_check=not out)
                row = exercise(p, r, 0, angle, outward=out, record=replay)
                row.update(replay.result())
                if (
                    row["incidents"]
                    or row["lost_pad_ticks"]
                    or row["error_mm"] >= 10
                    or not row["held"]
                ):
                    raise ValueError(row)
                print(
                    f"{r} mm, {angle}° outward lean, outward transfer {out}: peak J2 {row['peak_nm'][1]} Nm, saturated ticks {row['saturated_ticks']}",
                    flush=True,
                )
                probes.append(row)
        data["boundary_trials"] = probes
    if arg.only is None:
        (ROOT / "sim/checks.json").write_text(json.dumps(data, indent=2) + "\n")


if __name__ == "__main__":
    checks()
