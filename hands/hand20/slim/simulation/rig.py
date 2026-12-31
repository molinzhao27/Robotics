"""Bind one kinematic profile to its simulation numbers.

Everything downstream takes a `Rig`. No module here imports a skeleton as a
global, so Slim and baseline frames can never be mixed in one process.
"""
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
from types import ModuleType

import numpy as np

from simulation.mass import DRIVE, GRAM, MM  # Unit constants and actuator evidence only.

HERE = Path(__file__).resolve().parent
PARAM = json.loads((HERE / "assumptions.json").read_text())
SERVO, CONTACT = PARAM["output_servo"], PARAM["contact"]


@dataclass(frozen=True, eq=False)
class Rig:
    name: str
    sk: ModuleType
    proxy: dict

    def __post_init__(self):
        object.__setattr__(self, "joints", self.sk.joints())
        object.__setattr__(self, "links_rule", _links_rule(self.name))
        neutral = self.sk.frames()
        object.__setattr__(self, "stators", {
            j.name: np.linalg.solve(neutral[j.parent], self.sk.drive_frame(j.name)) for j in self.joints})

    @property
    def limits(self):
        return np.deg2rad([j.limits for j in self.joints])

    def is_tip(self, joint):
        return not any(k.parent == joint.child for k in self.joints)

    def endpoint(self, joint):
        """End of a link in its own frame. The skin tip for the last one."""
        for child in self.joints:
            if child.parent == joint.child:
                return child.origin[:3, 3]
        return np.array([0., self.sk.lengths(joint.digit)[-1], 0.])

    def pose(self, p):
        return self.sk.pose(p, check_limits=True)

    def angles(self, p):
        q = self.pose(p)
        return np.deg2rad([q[n] for n in self.sk.JOINTS])

    def named(self, q_deg):
        return dict(zip(self.sk.JOINTS, map(float, np.ravel(q_deg)), strict=True))

    def warnings(self, q_deg):
        """The profile's own reasons to reject a command. Empty is acceptable."""
        q = self.named(q_deg)
        flags = list(self.sk.motion_warnings(q))
        if self.links_rule and not flags:
            ok = self.links_rule(q)
            if moved := [k for k in q if abs(ok[k] - q[k]) > 1e-6]:
                flags.append("hard finger links conflict at " + ", ".join(moved))
        rule = PARAM["thumb_owner_rule"]
        (lo, hi), least = rule["opposition_deg"], rule["cmc_min_deg"]
        if self.name == rule["rig"] and lo <= q["thumb_opposition"] <= hi and q["thumb_cmc"] < least:
            flags.append(f"thumb_cmc below {least} while opposition is {lo} to {hi}")
        return tuple(flags)

    def crowding(self, q_deg):
        """How far neighbouring fingers break the profile rule, mm (Slim) or degrees (baseline)."""
        q = self.named(q_deg)
        if hasattr(self.sk, "finger_gaps"):
            need = self.sk.CONFIG["spread_plan"]["min_gap"]
            return sum(max(0., need - gap) for gap in self.sk.finger_gaps(q).values())
        s = np.array([q[f + "_spread"] for f in self.sk.FINGERS])
        return max(0., (-np.diff(s)).max() - self.sk.CONFIG["screening"]["convergence_warning_deg"])

    def allowed(self, q_rad):
        """Nearest simple repair of a command in radians. `warnings` still decides."""
        q = np.rad2deg(np.clip(q_rad, *self.limits.T))
        if hasattr(self.sk, "feasible_pose"):
            try:
                ok = self.sk.feasible_pose(self.named(q))
                ok = self.links_rule(ok) if self.links_rule else ok
                q = np.array([ok[k] for k in self.sk.JOINTS])
            except ValueError:
                pass
        else:
            at = [self.sk.JOINTS.index(f + "_spread") for f in self.sk.FINGERS]
            for a, b in zip(at[-2::-1], at[:0:-1]):
                q[a] = min(q[a], q[b] + self.sk.CONFIG["screening"]["convergence_warning_deg"])
        rule = PARAM["thumb_owner_rule"]
        if self.name == rule["rig"]:
            opp_i = self.sk.JOINTS.index("thumb_opposition")
            cmc_i = self.sk.JOINTS.index("thumb_cmc")
            (lo, hi), least = rule["opposition_deg"], rule["cmc_min_deg"]
            if lo <= q[opp_i] <= hi and q[cmc_i] < least:
                q[cmc_i] = float(least) + 0.1
        return np.deg2rad(q)

    def geometry_id(self):
        """Fingerprint of axes, lengths, limits, drive stations and motor mass."""
        rows = [[j.name, j.parent, np.round(j.origin, 6).tolist(), list(j.axis), list(map(float, j.limits)),
                 np.round(self.stators[j.name], 6).tolist()] for j in self.joints]
        data = dict(joints=rows, tips={d: list(map(float, self.sk.lengths(d))) for d in self.sk.DIGITS},
                    stack=list(self.sk.drive_stack()), motor_g=DRIVE["mass_g"])
        return sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def _links_rule(name):
    """`slim.fingers.feasible`, which knows the real links. None before they exist or without CadQuery."""
    if name != "slim":
        return None
    try:
        from slim.fingers import feasible
    except ImportError:
        return None
    return feasible


def load(name="slim"):
    if name == "slim":
        from slim import profile as sk
    elif name == "baseline":
        from handcad import skeleton as sk
    else:
        raise ValueError(f"Unknown rig {name!r}")
    return Rig(name, sk, PARAM["geometry"][name])


__all__ = ["CONTACT", "DRIVE", "GRAM", "HERE", "MM", "PARAM", "SERVO", "Rig", "load"]
