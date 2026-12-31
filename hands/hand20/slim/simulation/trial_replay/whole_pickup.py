"""Whole-pickup (initial touch through release/end) verdict across all MuJoCo solver steps.

Evaluates EVERY solver step (e.g. 1000 Hz), never just subsampled replay frames, so transient
pre-lift hard/hood/stator/fixture snags, premature support loss, or large pre-lift flips cannot
produce a false clean pass. Historical lift-only (`t >= RAISE`) measurements are preserved
verbatim alongside the independent whole-pickup verdict.
"""
from __future__ import annotations

from collections import defaultdict
import numpy as np

from .. import audit as audits
from ..grasp import CLOSE, END, HOLD, PRELOAD, RAISE, RELEASE_START
from ..rig import MM

FORBIDDEN_BUCKETS = frozenset((
    "clearance_hood", "nail", "backing_or_hardware", "shell",
    "other_hard_part", "screw", "unknown_material",
))
PRELIFT_MAX_ROT_DEG = 25.0
PRELIFT_MAX_DISP_MM = 10.0
EARLY_DROP_Z_MM = -5.0


class StepContactAccumulator:
    """Tracks every contact event at full solver rate (1/dt Hz) without altering physics."""

    def __init__(self, dt: float, *, release: bool = False):
        self.dt = float(dt)
        self.eval_end_s = float(RELEASE_START if release else END)
        self.first_touch_s: float | None = None
        self._parts: dict[str, dict] = {}
        self._fixtures: dict[tuple[str, str], dict] = {}
        self._self_hits: dict[tuple[str, str], dict] = {}

    def _part_rec(self, part: str, body: str, material: str, bucket: str) -> dict:
        rec = self._parts.get(part)
        if rec is None:
            rec = dict(
                part=part, body=body, material=material, bucket=bucket,
                peak_normal_N=0.0, impulse_Ns=0.0, max_depth_mm=0.0,
                first_s=None, last_s=None, steps=0,
                prelift_peak_N=0.0, prelift_impulse_Ns=0.0, prelift_steps=0,
                prelift_first_s=None, prelift_last_s=None,
                lift_hold_peak_N=0.0, lift_hold_impulse_Ns=0.0, lift_hold_steps=0,
            )
            self._parts[part] = rec
        return rec

    def record_step(
        self,
        t_s: float,
        obj_part_forces: dict[str, tuple[str, str, str, float, float]],
        fixture_hits: list[tuple[str, str, float, float]],
        self_hits: list[tuple[str, str, str, str, float, float]],
    ) -> None:
        """Record aggregated per-step forces/depths. Ignores contacts after RELEASE_START on release runs."""
        if t_s >= self.eval_end_s:
            return
        is_prelift = t_s < RAISE
        for part, (body, mat, bucket, f_n, depth_mm) in obj_part_forces.items():
            if f_n <= 1e-4:
                continue
            if self.first_touch_s is None:
                self.first_touch_s = t_s
            r = self._part_rec(part, body, mat, bucket)
            r["peak_normal_N"] = max(r["peak_normal_N"], f_n)
            r["impulse_Ns"] += f_n * self.dt
            r["max_depth_mm"] = max(r["max_depth_mm"], depth_mm)
            r["steps"] += 1
            if r["first_s"] is None:
                r["first_s"] = t_s
            r["last_s"] = t_s
            if is_prelift:
                r["prelift_peak_N"] = max(r["prelift_peak_N"], f_n)
                r["prelift_impulse_Ns"] += f_n * self.dt
                r["prelift_steps"] += 1
                if r["prelift_first_s"] is None:
                    r["prelift_first_s"] = t_s
                r["prelift_last_s"] = t_s
            else:
                r["lift_hold_peak_N"] = max(r["lift_hold_peak_N"], f_n)
                r["lift_hold_impulse_Ns"] += f_n * self.dt
                r["lift_hold_steps"] += 1

        for hand_g, fix_g, f_n, depth_mm in fixture_hits:
            key = (hand_g, fix_g)
            rec = self._fixtures.get(key)
            if rec is None:
                rec = dict(hand_geom=hand_g, fixture=fix_g, peak_normal_N=0.0, max_depth_mm=0.0,
                           first_s=t_s, last_s=t_s, steps=0)
                self._fixtures[key] = rec
            rec["peak_normal_N"] = max(rec["peak_normal_N"], f_n)
            rec["max_depth_mm"] = max(rec["max_depth_mm"], depth_mm)
            rec["last_s"] = t_s
            rec["steps"] += 1

        for ga, gb, ba, bb, f_n, depth_mm in self_hits:
            key = (ga, gb) if ga <= gb else (gb, ga)
            rec = self._self_hits.get(key)
            if rec is None:
                rec = dict(geom_a=key[0], geom_b=key[1], body_a=ba, body_b=bb,
                           peak_normal_N=0.0, max_depth_mm=0.0, first_s=t_s, last_s=t_s, steps=0)
                self._self_hits[key] = rec
            rec["peak_normal_N"] = max(rec["peak_normal_N"], f_n)
            rec["max_depth_mm"] = max(rec["max_depth_mm"], depth_mm)
            rec["last_s"] = t_s
            rec["steps"] += 1

    def finalize_contacts(self) -> dict:
        tot_imp = sum(r["impulse_Ns"] for r in self._parts.values())
        pre_imp = sum(r["prelift_impulse_Ns"] for r in self._parts.values())
        lh_imp = sum(r["lift_hold_impulse_Ns"] for r in self._parts.values())

        parts_out = {}
        by_bucket = defaultdict(lambda: dict(
            peak_normal_N=0.0, impulse_Ns=0.0, prelift_impulse_Ns=0.0, lift_hold_impulse_Ns=0.0,
            first_s=None, last_s=None, steps=0, parts=[],
        ))
        for pname, r in sorted(self._parts.items()):
            imp_frac = (r["impulse_Ns"] / tot_imp) if tot_imp > 1e-12 else 0.0
            pre_frac = (r["prelift_impulse_Ns"] / pre_imp) if pre_imp > 1e-12 else 0.0
            lh_frac = (r["lift_hold_impulse_Ns"] / lh_imp) if lh_imp > 1e-12 else 0.0
            parts_out[pname] = dict(
                body=r["body"], material=r["material"], bucket=r["bucket"],
                peak_normal_N=round(r["peak_normal_N"], 4),
                impulse_fraction=round(imp_frac, 4),
                prelift_peak_N=round(r["prelift_peak_N"], 4),
                prelift_impulse_fraction=round(pre_frac, 4),
                prelift_duration_s=round(r["prelift_steps"] * self.dt, 4),
                prelift_first_s=round(r["prelift_first_s"], 4) if r["prelift_first_s"] is not None else None,
                prelift_last_s=round(r["prelift_last_s"], 4) if r["prelift_last_s"] is not None else None,
                lift_hold_peak_N=round(r["lift_hold_peak_N"], 4),
                lift_hold_impulse_fraction=round(lh_frac, 4),
                lift_hold_duration_s=round(r["lift_hold_steps"] * self.dt, 4),
                max_depth_mm=round(r["max_depth_mm"], 4),
                first_s=round(r["first_s"], 4),
                last_s=round(r["last_s"], 4),
                duration_s=round(r["steps"] * self.dt, 4),
            )
            b = by_bucket[r["bucket"]]
            b["peak_normal_N"] = max(b["peak_normal_N"], r["peak_normal_N"])
            b["impulse_Ns"] += r["impulse_Ns"]
            b["prelift_impulse_Ns"] += r["prelift_impulse_Ns"]
            b["lift_hold_impulse_Ns"] += r["lift_hold_impulse_Ns"]
            b["steps"] = max(b["steps"], r["steps"])
            b["first_s"] = r["first_s"] if b["first_s"] is None else min(b["first_s"], r["first_s"])
            b["last_s"] = r["last_s"] if b["last_s"] is None else max(b["last_s"], r["last_s"])
            b["parts"].append(pname)

        buckets_out = {}
        for bname, b in sorted(by_bucket.items()):
            buckets_out[bname] = dict(
                peak_normal_N=round(b["peak_normal_N"], 4),
                impulse_fraction=round(b["impulse_Ns"] / tot_imp, 4) if tot_imp > 1e-12 else 0.0,
                prelift_impulse_fraction=round(b["prelift_impulse_Ns"] / pre_imp, 4) if pre_imp > 1e-12 else 0.0,
                lift_hold_impulse_fraction=round(b["lift_hold_impulse_Ns"] / lh_imp, 4) if lh_imp > 1e-12 else 0.0,
                first_s=round(b["first_s"], 4) if b["first_s"] is not None else None,
                last_s=round(b["last_s"], 4) if b["last_s"] is not None else None,
                max_part_duration_s=round(b["steps"] * self.dt, 4),
                parts=b["parts"],
            )

        fixtures_out = [
            dict(
                hand_geom=r["hand_geom"], fixture=r["fixture"],
                peak_normal_N=round(r["peak_normal_N"], 4),
                max_depth_mm=round(r["max_depth_mm"], 4),
                first_s=round(r["first_s"], 4), last_s=round(r["last_s"], 4),
                duration_s=round(r["steps"] * self.dt, 4),
            )
            for r in sorted(self._fixtures.values(), key=lambda x: (x["first_s"], x["hand_geom"]))
        ]
        self_out = [
            dict(
                geom_a=r["geom_a"], geom_b=r["geom_b"], body_a=r["body_a"], body_b=r["body_b"],
                peak_normal_N=round(r["peak_normal_N"], 4),
                max_depth_mm=round(r["max_depth_mm"], 4),
                first_s=round(r["first_s"], 4), last_s=round(r["last_s"], 4),
                duration_s=round(r["steps"] * self.dt, 4),
            )
            for r in sorted(self._self_hits.values(), key=lambda x: (x["first_s"], x["geom_a"]))
        ]
        return dict(
            eval_window_s=[0.0, round(self.eval_end_s, 4)],
            first_touch_s=round(self.first_touch_s, 4) if self.first_touch_s is not None else None,
            total_impulse_Ns=round(tot_imp, 4),
            buckets=buckets_out,
            parts=parts_out,
            hand_fixture_contacts=fixtures_out,
            hand_self_contacts=self_out,
        )


def evaluate_whole_pickup(
    v: dict,
    acc: StepContactAccumulator,
    historical_score: dict,
    historical_comparative: dict | None,
    historical_tips_only: dict | None,
    path_audit: dict | None,
    *,
    release: bool = False,
) -> dict:
    """Compute independent whole-pickup verdict across all solver steps without weakening historical checks."""
    t = v["t"]
    dt = float(t[1] - t[0]) if len(t) > 1 else acc.dt
    center_mm = v["center"] / MM
    rot = v["rotation"]
    sup = v["supported"]

    pre_mask = t < RAISE
    hold_mask = (t >= HOLD) & (t < (RELEASE_START if release else END + 1.0))

    # Pre-lift object kinematics (from t=0 through RAISE)
    disp_pre = np.linalg.norm(center_mm[pre_mask] - center_mm[0], axis=1)
    prelift_max_disp_mm = float(disp_pre.max()) if disp_pre.size else 0.0
    dot_pre = np.abs(rot[pre_mask] @ rot[0])
    ang_pre = np.rad2deg(2.0 * np.arccos(np.clip(dot_pre, 0.0, 1.0)))
    prelift_max_rot_deg = float(ang_pre.max()) if ang_pre.size else 0.0
    raise_idx = int(min(t.searchsorted(RAISE), len(t) - 1))
    prelift_z_delta_mm = float(center_mm[raise_idx, 2] - center_mm[0, 2])
    prelift_early_drop = prelift_z_delta_mm < EARLY_DROP_Z_MM

    contacts = acc.finalize_contacts()
    ft = contacts["first_touch_s"]
    sup_lost_s = None
    if ft is not None:
        after_touch_pre = (t >= ft) & pre_mask & (sup < 0.02)
        idx_lost = np.flatnonzero(after_touch_pre)
        if idx_lost.size:
            sup_lost_s = round(float(t[idx_lost[0]]), 4)
    persistent_hold_sup_s = round(float(np.sum(sup[hold_mask] >= 0.02) * dt), 4) if hold_mask.any() else 0.0
    early_loss_before_raise = bool(prelift_early_drop or (sup_lost_s is not None and sup_lost_s < PRELOAD))

    no_go: list[str] = []
    notes: list[str] = []
    early_snag_flags: list[str] = []
    lift_hold_snag_flags: list[str] = []
    has_unknown = False

    if not historical_score.get("retained"):
        no_go.append(f"historical_sim_failed:{historical_score.get('failed', '')}")

    for bname, binfo in contacts["buckets"].items():
        if bname in FORBIDDEN_BUCKETS:
            if bname == "unknown_material":
                has_unknown = True
            p_str = ",".join(
                f"{p}:{contacts['parts'][p]['peak_normal_N']:.2f}N@{contacts['parts'][p]['first_s']:.2f}s"
                for p in binfo["parts"]
            )
            tag = f"{bname}({p_str})"
            no_go.append(tag)
            if binfo["prelift_impulse_fraction"] > 0.0 and binfo["lift_hold_impulse_fraction"] == 0.0:
                early_snag_flags.append(tag)
            else:
                lift_hold_snag_flags.append(tag)

    if contacts["hand_fixture_contacts"]:
        f_str = ",".join(f"{r['hand_geom']}/{r['fixture']}@{r['first_s']:.2f}s" for r in contacts["hand_fixture_contacts"][:3])
        no_go.append(f"hand_fixture_contact({f_str})")
        if all(r["last_s"] < RAISE for r in contacts["hand_fixture_contacts"]):
            early_snag_flags.append("hand_fixture_prelift")
        else:
            lift_hold_snag_flags.append("hand_fixture_contact")

    if contacts["hand_self_contacts"]:
        s_str = ",".join(f"{r['geom_a']}/{r['geom_b']}:{r['max_depth_mm']:.2f}mm" for r in contacts["hand_self_contacts"][:3])
        no_go.append(f"hand_self_contact({s_str})")
        lift_hold_snag_flags.append("hand_self_contact")

    if path_audit and path_audit.get("new_part_contacts"):
        no_go.append(f"cad_hard_interference({len(path_audit['new_part_contacts'])})")
        lift_hold_snag_flags.append("cad_hard_interference")

    if persistent_hold_sup_s > 0.0:
        no_go.append(f"persistent_support_during_hold({persistent_hold_sup_s:.3f}s)")

    if prelift_max_rot_deg > PRELIFT_MAX_ROT_DEG:
        msg = f"prelift_excessive_rotation({prelift_max_rot_deg:.1f}deg>{PRELIFT_MAX_ROT_DEG:.0f}deg)"
        no_go.append(msg)
        early_snag_flags.append(msg)
    if prelift_max_disp_mm > PRELIFT_MAX_DISP_MM:
        msg = f"prelift_excessive_displacement({prelift_max_disp_mm:.1f}mm>{PRELIFT_MAX_DISP_MM:.0f}mm)"
        no_go.append(msg)
        early_snag_flags.append(msg)
    if prelift_early_drop:
        msg = f"prelift_early_drop({prelift_z_delta_mm:.2f}mm)"
        no_go.append(msg)
        early_snag_flags.append(msg)
    elif sup_lost_s is not None and sup_lost_s < PRELOAD:
        notes.append(f"Object lifted/slid off support before preload at t={sup_lost_s:.3f}s.")

    soft_frac = contacts["buckets"].get("soft_elastomer_pad", {}).get("impulse_fraction", 0.0)
    rigid_tip_frac = contacts["buckets"].get("intended_rigid_tip", {}).get("impulse_fraction", 0.0)
    clean_whole = (len(no_go) == 0 and contacts["total_impulse_Ns"] > 1e-6)
    clean_full_soft = bool(clean_whole and soft_frac >= 1.0 - 1e-4 and rigid_tip_frac == 0.0)
    clean_hybrid = bool(clean_whole and soft_frac > 0.0 and rigid_tip_frac > 0.0)

    if has_unknown:
        wp_class = "rejected_unknown_material"
    elif clean_full_soft:
        wp_class = "clean_whole_pickup_full_soft"
    elif clean_hybrid:
        wp_class = "clean_whole_pickup_hybrid"
    elif clean_whole and rigid_tip_frac > 0.0:
        wp_class = "clean_whole_pickup_rigid_tip_only"
    elif not historical_score.get("retained"):
        wp_class = "rejected_dropped"
    elif early_snag_flags and not lift_hold_snag_flags:
        wp_class = "rejected_early_snag"
    else:
        wp_class = "rejected_lift_or_hold_snag"

    hist_clean = bool(
        (historical_tips_only and historical_tips_only.get("verdict") in ("clean_full_soft", "clean_hybrid"))
        or (historical_comparative and historical_comparative.get("clean_functional_grasp"))
    )
    false_clean_prevented = bool(hist_clean and not clean_whole)
    if false_clean_prevented:
        notes.append("Prevented false clean pass: historical lift-only passed but full-sequence audit caught pre-lift/early snag.")

    return dict(
        whole_pickup_class=wp_class,
        clean_whole_pickup_full_soft=clean_full_soft,
        clean_whole_pickup_hybrid=clean_hybrid,
        false_clean_prevented=false_clean_prevented,
        no_go_reasons=no_go,
        notes=notes,
        prelift_kinematics=dict(
            first_touch_s=contacts["first_touch_s"],
            support_lost_first_s=sup_lost_s,
            early_loss_before_raise=early_loss_before_raise,
            prelift_z_delta_mm=round(prelift_z_delta_mm, 3),
            prelift_max_displacement_mm=round(prelift_max_disp_mm, 3),
            prelift_max_rotation_deg=round(prelift_max_rot_deg, 2),
            persistent_support_during_hold_s=persistent_hold_sup_s,
        ),
        full_sequence_contacts=contacts,
    )
