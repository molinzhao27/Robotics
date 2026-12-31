"""Validate the emitted, reloaded hand under gravity and at exact CAD poses."""
import mujoco as mj
import numpy as np

from handcad import skeleton as sk
from .loads import Reactions
from .mass import MM, PARAM
from .model import angles


def _validate_controls(m):
    n = len(sk.JOINTS)
    if not (m.nv == m.nq == m.nu == m.njnt == n == 20 and m.neq == 0):
        raise ValueError("Expected 20 independent revolute drives")
    ranges = np.deg2rad([j.limits for j in sk.joints()])
    cap = PARAM["output_servo"]["torque_cap_Nm"]
    for i, j in enumerate(sk.joints()):
        if not (m.joint(i).name == j.name and m.body(m.jnt_bodyid[i]).name == j.child
                and m.body(m.body_parentid[m.jnt_bodyid[i]]).name == j.parent
                and m.actuator(i).name == j.name + "_target" and m.actuator_trnid[i, 0] == i
                and m.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE
                and m.actuator_trntype[i] == mj.mjtTrn.mjTRN_JOINT):
            raise ValueError(f"{j.name}: wrong joint tree or actuator transmission")
    np.testing.assert_allclose(m.jnt_range, ranges)
    np.testing.assert_allclose(m.actuator_ctrlrange, ranges)
    np.testing.assert_allclose(m.actuator_gear[:, 0], 1)
    np.testing.assert_allclose(m.actuator_forcerange, np.tile([-cap, cap], (n, 1)))
    if not (m.jnt_limited.all() and m.actuator_ctrllimited.all() and m.actuator_forcelimited.all()):
        raise ValueError("Missing joint, command, or output limits")
    # Check actual runtime clipping at both ends without integrating the
    # mechanically infeasible all-at-limits configurations.
    d = mj.MjData(m)
    for sign, q in zip((-1, 1), ranges.T):
        d.qpos[:] = q
        d.ctrl[:] = q + sign
        mj.mj_forward(m, d)
        np.testing.assert_allclose(d.actuator_force, 0., atol=1e-9)
        d.qpos[:] = ranges.mean(axis=1)
        mj.mj_forward(m, d)
        np.testing.assert_allclose(d.actuator_force, sign * cap, atol=1e-9)


def _fk(m, d, q):
    d.qpos[:] = q
    mj.mj_forward(m, d)
    pose = dict(zip(sk.JOINTS, np.rad2deg(q), strict=True))
    frames = sk.frames(pose)
    expected = np.stack([frames[j.child] for j in sk.joints()])
    actual = d.xmat[m.jnt_bodyid].reshape(-1, 3, 3)
    error = np.linalg.norm(actual - expected[:, :3, :3], axis=(1, 2))
    angle = 2 * np.arcsin(np.minimum(1, error / np.sqrt(8)))
    axis = [frames[j.parent][:3, :3] @ j.origin[:3, :3] @ j.axis for j in sk.joints()]
    tips = sk.tips(pose)
    return [
        np.linalg.norm(d.xanchor / MM - expected[:, :3, 3], axis=1).max(),
        np.rad2deg(angle).max(),
        np.linalg.norm(d.xaxis - axis, axis=1).max(),
        max(np.linalg.norm(d.site(k + "_tip").xpos / MM - tips[k]) for k in sk.DIGITS),
    ]


def _pose_report(m, d, name):
    tips = np.stack([d.site(k + "_tip").xpos / MM for k in sk.DIGITS])
    near = min(sk.drive_gaps(name).items(), key=lambda p: p[1])
    result = dict(proxies_in_contact=int(d.ncon), drive_box_gap_mm=round(near[1], 4),
                  drive_pair=list(near[0]), warnings=list(sk.motion_warnings(name)),
                  tips_mm=tips.round(4).tolist())
    key = "straight_tips" if name == "personal" else name + "_tips"
    if key in sk.CONFIG["reference"]:
        ref = np.array([sk.CONFIG["reference"][key][k] for k in sk.DIGITS])
        result["personal_error_mm"] = np.linalg.norm(tips - ref, axis=1).round(4).tolist()
    if name == "pinch":
        a, b = [m.geom(k + "_pad").id for k in ("index_dip", "thumb_ip")]
        normals = [-d.body(k).xmat.reshape(3, 3)[:, 2] for k in ("index_dip", "thumb_ip")]
        result.update(
            tip_distance_mm=round(float(np.linalg.norm(tips[0] - tips[-1])), 4),
            pad_proxy_gap_mm=round(mj.mj_geomDistance(m, d, a, b, 0.25, None) / MM, 4),
            palmar_angle_deg=round(float(np.rad2deg(np.arccos(np.clip(normals[0] @ normals[1], -1, 1)))), 3),
        )
    return result


def _personal(m, d):
    """Approach the straight Personal target under gravity with servos on."""
    mj.mj_resetDataKeyframe(m, d, m.key("neutral").id)
    mj.mj_step(m, d, nstep=1000)
    start = d.ctrl.copy()
    target = angles("personal")
    samples, contacts = [], 0
    for t in range(1, 151):
        f = min(t / 70, 1.)
        d.ctrl[:] = start + f * f * (3 - 2 * f) * (target - start)
        mj.mj_step(m, d, nstep=10)
        samples.append(d.qpos.copy())
        contacts = max(contacts, d.ncon)
    mj.mj_forward(m, d)
    tips = np.array([d.site(k + "_tip").xpos / MM for k in sk.DIGITS])
    ref = np.array([sk.CONFIG["reference"]["straight_tips"][k] for k in sk.DIGITS])
    return dict(final_personal_error_mm=np.linalg.norm(tips - ref, axis=1).round(4).tolist(),
                max_contacts=int(contacts), **motion_screen(np.array(samples)))


def motion_screen(q):
    """Full-rate spread test and drive-box test at supplied trajectory frames."""
    best = (np.inf, ())
    degree = np.rad2deg(q)
    for row in degree:
        p = dict(zip(sk.JOINTS, row, strict=True))
        pair, mm = min(sk.drive_gaps(p).items(), key=lambda x: x[1])
        best = min(best, (mm, pair))
    spread = [sk.JOINTS.index(k + "_spread") for k in sk.FINGERS]
    convergence = max(0., float((-np.diff(degree[:, spread], axis=1)).max()))
    return dict(drive_box_min_mm=round(best[0], 4), drive_pair=list(best[1]),
                convergence_deg=round(convergence, 4),
                convergence_warning=convergence > sk.CONFIG["screening"]["convergence_warning_deg"])


def _holds(m, d):
    out = {}
    gravity = m.opt.gravity.copy()
    for direction, vector in zip(("palm_down", "palm_up", "fingers_down", "thumb_down"),
                                 ((0, 0, -1), (0, 0, 1), (0, 1, 0), (-1, 0, 0))):
        m.opt.gravity[:] = np.array(vector) * np.linalg.norm(gravity)
        mj.mj_resetDataKeyframe(m, d, m.key("rest").id)
        mj.mj_step(m, d, nstep=2000)
        before = d.qpos.copy()
        mj.mj_step(m, d, nstep=1000)
        mj.mj_forward(m, d)
        tip = sk.tips("rest")
        out[direction] = dict(
            error_deg=round(float(np.rad2deg(abs(d.qpos - d.ctrl)).max()), 5),
            drift_last_s_deg=float(np.rad2deg(abs(d.qpos - before)).max()),
            tip_error_mm=round(max(float(np.linalg.norm(d.site(k + "_tip").xpos / MM - tip[k]))
                                   for k in sk.DIGITS), 4),
            contacts=int(d.ncon),
            bending_check_Nm=Reactions(m).gravity_error(m, d),
        )
    m.opt.gravity[:] = gravity
    return out


def _exercise(m, d):
    """Individually command every axis from the settled splayed hand."""
    rows = []
    for i, j in enumerate(sk.joints()):
        mj.mj_resetDataKeyframe(m, d, m.key("spread").id)
        mj.mj_step(m, d, nstep=1000)
        start = d.qpos.copy()
        delta = {"index_spread": -4., "middle_spread": -2., "ring_spread": 2.,
                 "little_spread": 4.}.get(j.name, 12.)
        base = d.ctrl[i]
        cross, peak, violation, contacts = 0., 0., 0., 0
        for f in np.minimum(1., np.arange(1, 81) / 35):
            d.ctrl[i] = base + np.deg2rad(delta) * f * f * (3 - 2 * f)
            mj.mj_step(m, d, nstep=10)
            move = np.rad2deg(d.qpos - start)
            cross = max(cross, abs(np.delete(move, i)).max())
            peak = max(peak, abs(d.actuator_force[i]))
            violation = max(violation, (m.jnt_range[:, 0] - d.qpos).max(),
                            (d.qpos - m.jnt_range[:, 1]).max())
            contacts = max(contacts, d.ncon)
        axis = sk.frames()[j.child][:3, :3] @ j.axis
        sign = round(float(axis @ sk.drive_frame(j.name)[:3, 0]))
        rows.append(dict(joint=j.name, min_deg=j.limits[0], max_deg=j.limits[1],
                         output_sign=sign, commanded_deg=delta, moved_deg=round(float(move[i]), 5),
                         max_other_deg=round(float(cross), 5), peak_Nm=round(float(peak), 6),
                         limit_excess_deg=round(float(np.rad2deg(violation)), 6), contacts=int(contacts)))
        if np.any(d.warning.number):
            raise RuntimeError(f"{j.name}: MuJoCo warning")
    return rows


def verify(m):
    _validate_controls(m)
    d = mj.MjData(m)
    named, errors = {}, []
    for name in sk.POSES:
        errors.append(_fk(m, d, angles(name)))
        named[name] = _pose_report(m, d, name)
    rng = np.random.default_rng(20)
    for _ in range(200):
        errors.append(_fk(m, d, rng.uniform(*m.jnt_range.T)))
    fk = dict(zip(("origin_mm", "rotation_deg", "axis_vector", "tip_mm"),
                  np.max(errors, axis=0).tolist(), strict=True))
    personal = _personal(m, d)
    hold = _holds(m, d)
    rows = _exercise(m, d)
    checks = dict(
        fk=max(fk.values()) < 1e-6,
        rest=all(h["error_deg"] < 1.5 and h["drift_last_s_deg"] < 0.02 and not h["contacts"]
                 for h in hold.values()),
        bearing_transform=max(h["bending_check_Nm"] for h in hold.values()) < 1e-5,
        individual_commands=all(abs(r["moved_deg"] - r["commanded_deg"]) < 0.4
                                and r["max_other_deg"] < 0.4 and r["limit_excess_deg"] < 0.1
                                and r["output_sign"] in (-1, 1) and not r["contacts"] for r in rows),
    )
    return dict(joints=m.njnt, controls=m.nu, fk_named_and_200_random=fk, poses=named,
                powered_personal=personal, powered_rest_3s=hold, checks=checks), rows
