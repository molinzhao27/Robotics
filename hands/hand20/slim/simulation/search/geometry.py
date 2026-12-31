"""Actual-STL FCL clearance, pad-zone classification, and path self-contact screening.

Discriminates proxy false positives BEFORE any MuJoCo integration by checking actual exported
triangle meshes (Solids BVHs) at pre-grasp, approach sweep, close waypoints, and grip pose.
"""
from __future__ import annotations

from dataclasses import dataclass
import fcl
import numpy as np

from .. import audit as audits, grasp
from ..grasp import APPROACH, Trial
from ..rig import MM

FORBIDDEN_TOKENS = (
    "screw", "bolt", "fastener", "nut", "insert", "washer",
    "_nail", "_back", "stator", "rotor", "cheek", "brace",
    "guard", "board", "interposer", "loom", "tap", "band",
)
SHELL_TOKENS = ("_shell", "_clamp", "_spread_cap", "plate_palm", "plate_shield")


def classify_part(name: str, variant: str, material: str | None = None) -> str:
    """Classify a CAD part into 'soft_elastomer_pad', 'intended_rigid_tip', 'shell', or 'forbidden'.

    Uses audit.classify_contact_part for material truth when material is provided, and never
    reclassifies shell/backing/screw/nail. On Plate ('mechanical'), only explicit soft elastomer
    cups/palm grip/thumb_ip_pad are approved contact surfaces; underlying bare tips/links remain
    'forbidden'. On bare 'mechanism', both soft_elastomer_pad and intended_rigid_tip (e.g. PETG
    *_tip) are functional surfaces, while bare metal links/blades and unrecognized materials are
    'forbidden' (fail-closed).
    """
    low = name.lower()
    if any(tok in low for tok in FORBIDDEN_TOKENS):
        return "forbidden"
    if any(tok in low for tok in SHELL_TOKENS) and not low.endswith("_grip"):
        return "shell"
    if variant == "mechanical":
        if low.endswith(("_dip_cup", "_palm_grip")) or low == "thumb_ip_pad":
            if material is not None:
                bucket = audits.classify_contact_part(name, material)
                return "soft_elastomer_pad" if bucket == "soft_elastomer_pad" else "forbidden"
            return "soft_elastomer_pad"
        return "forbidden"
    # Bare mechanism: distinguish soft elastomer vs intended rigid polymer tip; fail-closed otherwise
    if material is not None:
        bucket = audits.classify_contact_part(name, material)
        if bucket in ("soft_elastomer_pad", "intended_rigid_tip"):
            return bucket
        return "forbidden"
    # Legacy material-omitted fallback: only explicit named pads/tips allowed, not bare metal links
    if low == "thumb_ip_pad" or low.endswith(("_dip_cup", "_palm_grip")):
        return "soft_elastomer_pad"
    if low.endswith("_tip"):
        return "intended_rigid_tip"
    return "forbidden"


def object_fcl(trial: Trial) -> fcl.CollisionGeometry:
    if trial.shape == "sphere":
        return fcl.Sphere(float(trial.size_mm[0]))
    if trial.shape == "cylinder":
        return fcl.Cylinder(float(trial.size_mm[0]), float(2.0 * trial.size_mm[1]))
    return fcl.Box(*(2.0 * np.asarray(trial.size_mm, dtype=float)))


@dataclass
class FCLGateResult:
    passed: bool
    reasons: tuple[str, ...]
    approach_min_gap_mm: float
    min_pad_gap_mm: float
    min_forbidden_gap_mm: float
    worst_forbidden_part: str
    self_clashes: int
    rule_warnings: tuple[str, ...]


class FCLWorkspace:
    """Actual-STL FCL workspace in the palm frame for fast deterministic geometric screening."""

    def __init__(self, rig, data: dict):
        self.rig = rig
        self.variant = data["variant"]
        self.solids = audits.Solids(data)
        self.solids.place(rig.sk.frames())
        self.mated_neutral = self.solids.meeting()
        self.classes = {
            n: classify_part(n, self.variant, material=self.solids.materials.get(n))
            for n in self.solids.names
        }
        self.pad_idx = [
            i for i, n in enumerate(self.solids.names)
            if self.classes[n] in ("soft_elastomer_pad", "intended_rigid_tip")
        ]
        self.forbid_idx = [
            i for i, n in enumerate(self.solids.names)
            if self.classes[n] in ("forbidden", "shell")
        ]

    def _signed_distance_to_indices(self, obj: fcl.CollisionObject, x_palm: np.ndarray,
                                    reach_mm: float, indices: list[int]) -> tuple[float, str]:
        best_d, best_name = float("inf"), ""
        req = fcl.DistanceRequest(enable_nearest_points=False)
        creq = fcl.CollisionRequest(num_max_contacts=8, enable_contact=True)
        for idx in indices:
            # Broadphase sphere cull
            bound = float(np.linalg.norm(self.solids.centre[idx] - x_palm)) - reach_mm - float(self.solids.size[idx])
            if bound > best_d and best_d < float("inf"):
                continue
            name = self.solids.names[idx]
            res = fcl.DistanceResult()
            d = float(fcl.distance(self.solids.bvh[name], obj, req, res))
            if d <= 0.0:
                cres = fcl.CollisionResult()
                fcl.collide(self.solids.bvh[name], obj, creq, cres)
                if cres.is_collision and cres.contacts:
                    d = -max(float(c.penetration_depth) for c in cres.contacts)
            if d < best_d:
                best_d, best_name = d, name
        return best_d, best_name

    def evaluate_pose(self, trial: Trial, q_deg: np.ndarray, *, slide_mm: float = 0.0) -> dict:
        """Signed pad/forbidden clearances (mm) and cross-link self-clashes at one pose in palm frame."""
        frames = self.rig.sk.frames(self.rig.named(q_deg))
        self.solids.place(frames)
        clashes = self.solids.meeting() - self.mated_neutral

        # Object pose in palm frame: at arrived pose center is trial.center_mm;
        # pulling back by slide_mm along palm +Z (approach axis) shifts object by -slide_mm in palm Z
        r_stage = grasp.stage_rotation(trial)
        x_palm = np.asarray(trial.center_mm, dtype=float).copy()
        x_palm[2] -= slide_mm
        obj = fcl.CollisionObject(object_fcl(trial), fcl.Transform(r_stage.T, x_palm))
        reach = float(np.linalg.norm(trial.size_mm))

        pad_d, pad_name = self._signed_distance_to_indices(obj, x_palm, reach, self.pad_idx)
        forb_d, forb_name = self._signed_distance_to_indices(obj, x_palm, reach, self.forbid_idx)
        return dict(
            pad_gap_mm=pad_d,
            pad_part=pad_name,
            forbidden_gap_mm=forb_d,
            forbidden_part=forb_name,
            self_clashes=len(clashes),
        )

    def gate_candidate(self, trial: Trial, *, min_approach_mm: float = 2.0,
                       min_forbidden_mm: float = 0.25) -> FCLGateResult:
        """Independent Stage-1 actual-STL FCL gate across pre-grasp, approach, close path, and grip."""
        reasons = []
        pre = np.ravel(trial.pre).astype(float)
        grip = np.ravel(trial.grip).astype(float)

        # 1. Kinematic rules & cross-link self-contact along close path pre -> grip
        all_warnings = []
        max_clashes = 0
        for f in (0.0, 0.25, 0.50, 0.75, 1.0):
            qf = (1.0 - f) * pre + f * grip
            w = self.rig.warnings(qf)
            if w:
                all_warnings.extend(w)
            ev = self.evaluate_pose(trial, qf, slide_mm=0.0)
            max_clashes = max(max_clashes, ev["self_clashes"])

        if all_warnings:
            reasons.append("rule_warnings:" + ";".join(sorted(set(all_warnings))))
        if max_clashes > 0:
            reasons.append(f"self_clashes:{max_clashes}")

        # 2. Approach sweep at pre pose (slide_mm = 45, 22.5, 0 mm)
        app_min = float("inf")
        for s_mm in (APPROACH / MM, 0.5 * APPROACH / MM, 0.0):
            ev_s = self.evaluate_pose(trial, pre, slide_mm=s_mm)
            app_min = min(app_min, ev_s["pad_gap_mm"], ev_s["forbidden_gap_mm"])
        if app_min < min_approach_mm:
            reasons.append(f"approach_clearance_low:{app_min:.2f}mm")

        # 3. Pre-close & grip forbidden-hardware clearance
        ev_grip = self.evaluate_pose(trial, grip, slide_mm=0.0)
        ev_mid = self.evaluate_pose(trial, 0.5 * (pre + grip), slide_mm=0.0)
        min_forb = min(ev_mid["forbidden_gap_mm"], ev_grip["forbidden_gap_mm"])
        worst_forb = ev_grip["forbidden_part"] if ev_grip["forbidden_gap_mm"] <= ev_mid["forbidden_gap_mm"] else ev_mid["forbidden_part"]
        if min_forb < min_forbidden_mm:
            reasons.append(f"forbidden_clearance_low:{worst_forb}={min_forb:.2f}mm")

        return FCLGateResult(
            passed=(len(reasons) == 0),
            reasons=tuple(reasons),
            approach_min_gap_mm=round(app_min, 3),
            min_pad_gap_mm=round(ev_grip["pad_gap_mm"], 3),
            min_forbidden_gap_mm=round(min_forb, 3),
            worst_forbidden_part=worst_forb,
            self_clashes=max_clashes,
            rule_warnings=tuple(sorted(set(all_warnings))),
        )
