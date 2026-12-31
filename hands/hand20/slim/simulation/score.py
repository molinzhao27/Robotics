"""Scoring at every step, with the baseline package's screening thresholds."""
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from .grasp import CLOSE, HOLD, RAISE, shifted
from .rig import CONTACT, DRIVE, MM, SERVO

CONTROLS = ("held_open", "unpowered")


def cases(trial, *, full=True):
    """Change only the named factor. The command sequence never changes."""
    yield "baseline", trial, dict(measure_loads=True)
    yield "held_open", replace(trial, grip=trial.pre), {}
    yield "unpowered", trial, dict(unpowered=True)
    yield "release", trial, dict(release=True)
    yield "half_step", trial, dict(dt=0.0005)
    yield "slick", trial, dict(mu=CONTACT["slick_friction"])
    yield "double_mass", replace(trial, mass_g=2 * trial.mass_g), {}
    yield "shake", trial, dict(shake=2.0)
    if not full:
        return
    for mm in (-2., 2.):
        yield f"up_{mm:+g}mm", shifted(trial, up=mm), {}
        yield f"along_{mm:+g}mm", shifted(trial, along=mm), {}
        yield f"depth_{mm:+g}mm", shifted(trial, depth=mm), {}
    for mu in (0.15, 0.20):     # Where the hold is lost between slick and nominal.
        yield f"mu_{mu:.2f}", trial, dict(mu=mu)
    yield "soft_pads", trial, dict(soft_mu=CONTACT["elastomer_friction"])


def _clearance(trial, v):
    """Lowest object point above its initial supporting plane in mm."""
    up = Rotation.from_quat(v["rotation"], scalar_first=True).inv().apply([0, 0, 1])
    if trial.shape == "box":
        depth = abs(up) @ trial.size_mm
    elif trial.shape == "cylinder":
        r, half = trial.size_mm
        depth = r * np.linalg.norm(up[:, :2], axis=1) + half * abs(up[:, 2])
    else:
        depth = trial.size_mm[0]
    return v["center"][:, 2] / MM - depth - trial.stand_mm


def score(rig, trial, case, v):
    t, x, wrist = v["t"], v["center"] / MM, v["wrist"] / MM
    closing, lift, hold = t.searchsorted([CLOSE, RAISE, HOLD])
    relative = x - wrist
    travel = x[:, 2] - x[0, 2]
    slip = np.linalg.norm(relative[lift:] - relative[lift], axis=1)
    hold_slip = np.linalg.norm(relative[hold:] - relative[hold], axis=1)
    dot = abs(v["rotation"][lift:] @ v["rotation"][lift])
    turn = np.rad2deg(2 * np.arccos(np.clip(dot, 0., 1.))).max()
    touch = v["normal"] > 0.02
    digits = [rig.sk.DIGITS.index(k) for k in trial.digits if k != "thumb"]
    # A power wrap needs any two fingers, a precision grasp each named one.
    opposing = touch[:, digits].sum(axis=1) >= (2 if len(digits) > 2 else len(digits))
    paired = opposing & touch[:, 4]
    first = np.flatnonzero(touch.any(axis=1))
    delta = np.linalg.norm(x[:closing] - x[0], axis=1).max()
    approach = np.linalg.norm(wrist[closing] - wrist[0])
    limits = rig.limits
    excess = np.rad2deg(max(0., (limits[:, 0] - v["q"]).max(), (v["q"] - limits[:, 1]).max()))
    cap = SERVO["torque_cap_Nm"]
    rpm = abs(v["speed"]).max() * 30 / np.pi
    weight = trial.mass_g * 9.81 / 1000
    hand_up = v["hand_up"][hold:].mean()
    clearance = _clearance(trial, v)[hold:].min()
    abs_tau = abs(v["torque"])
    peak_j = int(np.argmax(abs_tau.max(axis=0)))
    at_cap_mask = np.any(abs_tau >= cap - 1e-8, axis=1)
    first_cap_idx = np.flatnonzero(at_cap_mask)
    drop_mask = (t >= RAISE) & ((~paired) | ((x[:, 2] - x[0, 2]) < (wrist[:, 2] - wrist[lift, 2]) - 10.0))
    first_drop_idx = np.flatnonzero(drop_mask)
    criteria = dict(
        approach=v["start_gap"] / MM > 3 and approach > 43 and delta < 1 and not touch[:closing].any(),
        hand_clear=not v["table_touch"].any(),
        lifted=clearance >= 50,
        unsupported=v["supported"][hold:].max() < 0.02,
        weight_balance=abs(hand_up / weight - 1) < 0.05,
        opposed=paired[lift:].mean() >= 0.95 and paired[-1],
        slip=slip.max() < 5,
        rotation=turn < 25,
        penetration=max(v["object_depth"].max(), v["self_depth"].max()) / MM < 1,
        limits=excess < 0.2 and rpm <= DRIVE["rated_speed_rpm"] and abs_tau.max() <= cap + 1e-8,
    )
    row = dict(
        trial=trial.name, case=case, mass_g=trial.mass_g, retained=all(criteria.values()),
        failed=" ".join(k for k, ok in criteria.items() if not ok),
        initial_gap_mm=v["start_gap"] / MM, initial_self_overlap_mm=v.get("initial_self_depth", 0.) / MM,
        preclose_motion_mm=delta, contact_s=t[first[0]] if first.size else "",
        first_drop_s=t[first_drop_idx[0]] if first_drop_idx.size else "",
        end_lift_mm=travel[-1], wrist_lift_mm=wrist[-1, 2] - wrist[lift, 2], min_hold_clearance_mm=clearance,
        max_slip_mm=slip.max(), hold_slip_mm=hold_slip.max(), max_rotation_deg=turn,
        opposed_fraction=paired[lift:].mean(), mean_up_N=hand_up, weight_N=weight,
        max_hold_support_N=v["supported"][hold:].max(), hand_support_touch_s=v["table_touch"].sum() * t[1],
        peak_squeeze_N=v["normal"].sum(axis=1).max(), mean_hold_squeeze_N=v["normal"][hold:].sum(axis=1).mean(),
        end_normal_N=v["normal"][-1].sum(),
        object_overlap_mm=v["object_depth"].max() / MM, self_overlap_mm=v["self_depth"].max() / MM,
        peak_torque_Nm=abs_tau.max(), peak_torque_joint=rig.sk.JOINTS[peak_j],
        peak_rpm=rpm, excess_deg=excess,
        first_cap_s=t[first_cap_idx[0]] if first_cap_idx.size else "",
        at_cap_s=at_cap_mask.sum() * t[1],
    )
    return {k: round(float(x), 5) if isinstance(x, (float, np.floating)) else (bool(x) if isinstance(x, np.bool_) else x)
            for k, x in row.items()}


def trajectory(rig, trial, case, v):
    """25 Hz plus the last sample. Seconds, world mm, wxyz, profile degrees, N."""
    step = round(0.04 / v["t"][1])
    for i in sorted(set(range(0, len(v["t"]), step)) | {len(v["t"]) - 1}):
        row = dict(trial=trial.name, case=case, t_s=round(float(v["t"][i]), 4))
        for label, xyz in (("palm", v["wrist"][i]), ("object", v["center"][i])):
            row.update({f"{label}_{a}_mm": round(float(x / MM), 4) for a, x in zip("xyz", xyz, strict=True)})
        row.update({"object_q" + a: round(float(x), 7) for a, x in zip("wxyz", v["rotation"][i], strict=True)})
        row.update(zip(rig.sk.JOINTS, np.rad2deg(v["q"][i]).round(4).tolist(), strict=True))
        row.update({k + "_N": round(float(f), 4) for k, f in zip((*rig.sk.DIGITS, "palm"), v["normal"][i], strict=True)})
        row["support_N"] = round(float(v["supported"][i]), 4)
        yield row


def reactions(rig, name, v):
    hold = v["t"] >= HOLD
    for i, key in enumerate(rig.sk.JOINTS):
        peak = v["loads"][:, i].max(axis=0)
        yield dict(trial=name, joint=key, peak_axial_N=round(float(peak[0]), 5), peak_radial_N=round(float(peak[1]), 5),
                   peak_bending_Nm=round(float(peak[2]), 6),
                   mean_hold_bending_Nm=round(float(v["loads"][hold, i, 2].mean()), 6),
                   peak_servo_Nm=round(float(abs(v["torque"][:, i]).max()), 6))
