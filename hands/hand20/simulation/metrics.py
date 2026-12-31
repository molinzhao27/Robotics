"""Full-rate trial scoring. CSV trajectories are downsampled after scoring."""
from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from handcad import skeleton as sk
from .grasp import CLOSE, HOLD, RAISE
from .mass import DRIVE, MM, PARAM


def cases(trial, *, friction_steps=False):
    """Change only the named factor, holding the command sequence fixed."""
    cfg = PARAM["contact"]
    yield "baseline", trial, dict(measure_loads=True)
    yield "held_open", replace(trial, grip=trial.pre), {}
    yield "unpowered", trial, dict(unpowered=True)
    yield "slick", trial, dict(mu=0.08)
    if friction_steps:
        # Locate the loss of hold between slick and baseline. All are assumed values.
        for mu in (0.15, 0.20):
            yield f"friction_{mu:.2f}", trial, dict(mu=mu)
    yield "double_mass", replace(trial, mass_g=2 * trial.mass_g), {}
    for shift in (-2., 2.):
        center = list(trial.center_mm)
        center[1 if trial.across else 0] += shift
        yield f"offset_{shift:+g}mm", replace(trial, center_mm=tuple(center)), {}
    yield "half_step", trial, dict(dt=0.0005)
    yield "high_friction", trial, dict(mu=cfg["wrap_sliding_friction"])
    yield "soft_wrap", trial, dict(mu=cfg["wrap_sliding_friction"], torsion=cfg["wrap_torsional_friction_m"])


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


def score(trial, case, v):
    t, x, wrist = v["t"], v["center"] / MM, v["wrist"] / MM
    closing, lift, hold = t.searchsorted([CLOSE, RAISE, HOLD])
    relative = x - wrist
    travel = x[:, 2] - x[0, 2]
    slip = np.linalg.norm(relative[lift:] - relative[lift], axis=1)
    hold_slip = np.linalg.norm(relative[hold:] - relative[hold], axis=1)
    dot = abs(v["rotation"][lift:] @ v["rotation"][lift])
    turn = np.rad2deg(2 * np.arccos(np.clip(dot, 0., 1.))).max()
    touch = v["normal"] > 0.02
    if trial.shape == "cylinder":
        opposing = touch[:, :4].sum(axis=1) >= 2
    elif trial.name == "sphere":
        opposing = touch[:, 0] & touch[:, 1]
    else:
        opposing = touch[:, 0]
    paired = opposing & touch[:, 4]
    first = np.flatnonzero(touch.any(axis=1))
    delta = np.linalg.norm(x[:closing] - x[0], axis=1).max()
    approach = np.linalg.norm(wrist[closing] - wrist[0])
    limits = np.deg2rad([j.limits for j in sk.joints()])
    excess = np.rad2deg(max(0., (limits[:, 0] - v["q"]).max(), (v["q"] - limits[:, 1]).max()))
    cap = PARAM["output_servo"]["torque_cap_Nm"]
    worst_rpm = abs(v["speed"]).max() * 30 / np.pi
    weight = trial.mass_g * 9.81 / 1000
    hand_up = v["hand_up"][hold:].mean()
    clearance = _clearance(trial, v)[hold:].min()
    # Distinguish a retained grasp from a transient throw, a supported object,
    # an initially interpenetrating setup or a badly slipping grasp.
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
        limits=excess < 0.2 and worst_rpm <= DRIVE["rated_speed_rpm"] and abs(v["torque"]).max() <= cap + 1e-8,
    )
    row = dict(
        trial=trial.name, case=case, mass_g=trial.mass_g, retained=all(criteria.values()),
        failed=" ".join(k for k, passed in criteria.items() if not passed),
        initial_gap_mm=v["start_gap"] / MM, approach_mm=approach, preclose_motion_mm=delta,
        contact_s=t[first[0]] if first.size else "", peak_lift_mm=travel.max(),
        end_lift_mm=travel[-1], wrist_lift_mm=wrist[-1, 2] - wrist[lift, 2],
        min_hold_clearance_mm=clearance, max_slip_mm=slip.max(), hold_slip_mm=hold_slip.max(),
        max_rotation_deg=turn, opposed_fraction=paired[lift:].mean(), mean_up_N=hand_up,
        weight_N=weight, max_hold_support_N=v["supported"][hold:].max(),
        hand_support_touch_s=v["table_touch"].sum() * t[1],
        peak_squeeze_N=v["normal"].sum(axis=1).max(),
        object_overlap_mm=v["object_depth"].max() / MM, self_overlap_mm=v["self_depth"].max() / MM,
        peak_torque_Nm=abs(v["torque"]).max(), peak_rpm=worst_rpm, excess_deg=excess,
        at_cap_s=np.any(abs(v["torque"]) >= cap - 1e-8, axis=1).sum() * t[1],
    )
    return {k: round(float(val), 5) if isinstance(val, (float, np.floating)) else val
            for k, val in row.items()}


def trajectory(trial, case, v):
    """25 Hz plus the last sample. SI timestamps, mm in world, CAD degrees."""
    for i in sorted(set(range(0, len(v["t"]), 40)) | {len(v["t"]) - 1}):
        row = dict(trial=trial.name, case=case, t_s=round(float(v["t"][i]), 4))
        for label, xyz in (("palm", v["wrist"][i]), ("object", v["center"][i])):
            for axis, value in zip("xyz", xyz, strict=True):
                row[f"{label}_{axis}_mm"] = round(float(value / MM), 4)
        for axis, value in zip("wxyz", v["rotation"][i], strict=True):
            row["object_q" + axis] = round(float(value), 7)
        row.update(zip(sk.JOINTS, np.rad2deg(v["q"][i]).round(4).tolist(), strict=True))
        for k, f in zip((*sk.DIGITS, "palm"), v["normal"][i], strict=True):
            row[k + "_N"] = round(float(f), 4)
        row["support_N"] = round(float(v["supported"][i]), 4)
        yield row


def bearing_rows(name, v):
    hold = v["t"] >= HOLD
    for i, key in enumerate(sk.JOINTS):
        peak = v["loads"][:, i].max(axis=0)
        yield dict(trial=name, joint=key, peak_axial_N=round(float(peak[0]), 5),
                   peak_radial_N=round(float(peak[1]), 5), peak_bending_Nm=round(float(peak[2]), 6),
                   mean_hold_bending_Nm=round(float(v["loads"][hold, i, 2].mean()), 6),
                   peak_servo_Nm=round(float(abs(v["torque"][:, i]).max()), 6))
