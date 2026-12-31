"""Prove the MJCF is the profile's hand before any grasp is believed."""
import mujoco as mj
import numpy as np

from simulation.loads import Reactions
from .rig import MM, SERVO


def controls(rig, m):
    """20 hinges, 20 capped one-to-one servos, right tree, right limits, no equality or tendon."""
    joints, limits, cap = rig.joints, rig.limits, SERVO["torque_cap_Nm"]
    if not (m.nv == m.nq == m.nu == m.njnt == len(joints) == 20 and m.neq == m.ntendon == 0):
        raise ValueError("Expected 20 independent revolute drives and no coupling")
    for i, j in enumerate(joints):
        if not (m.joint(i).name == j.name and m.body(m.jnt_bodyid[i]).name == j.child
                and m.body(m.body_parentid[m.jnt_bodyid[i]]).name == j.parent
                and m.actuator(i).name == j.name + "_target" and m.actuator_trnid[i, 0] == i
                and m.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE and m.actuator_trntype[i] == mj.mjtTrn.mjTRN_JOINT):
            raise ValueError(f"{j.name}: wrong joint tree or actuator transmission")
    np.testing.assert_allclose(m.jnt_range, limits)
    np.testing.assert_allclose(m.actuator_ctrlrange, limits)
    np.testing.assert_allclose(m.actuator_gear[:, 0], 1)
    np.testing.assert_allclose(m.actuator_forcerange, np.tile([-cap, cap], (20, 1)))
    if not (m.jnt_limited.all() and m.actuator_ctrllimited.all() and m.actuator_forcelimited.all()):
        raise ValueError("Missing joint, command or output limits")
    d = mj.MjData(m)
    for sign, q in zip((-1, 1), limits.T):
        d.qpos[:], d.ctrl[:] = q, q + sign          # Command clips at the limit.
        mj.mj_forward(m, d)
        np.testing.assert_allclose(d.actuator_force, 0., atol=1e-9)
        d.qpos[:] = limits.mean(axis=1)             # Torque clips at the cap.
        mj.mj_forward(m, d)
        np.testing.assert_allclose(d.actuator_force, sign * cap, atol=1e-9)


def kinematics(rig, m, d, q):
    """Origin mm, rotation deg, axis and tip mm error of one configuration against the profile."""
    d.qpos[:] = q
    mj.mj_forward(m, d)
    named = rig.named(np.rad2deg(q))
    frames, tips = rig.sk.frames(named), rig.sk.tips(named)
    want = np.stack([frames[j.child] for j in rig.joints])
    turn = np.linalg.norm(d.xmat[m.jnt_bodyid].reshape(-1, 3, 3) - want[:, :3, :3], axis=(1, 2))
    axes = [frames[j.parent][:3, :3] @ j.origin[:3, :3] @ j.axis for j in rig.joints]
    return [np.linalg.norm(d.xanchor / MM - want[:, :3, 3], axis=1).max(),
            np.rad2deg(2 * np.arcsin(np.minimum(1, turn / np.sqrt(8)))).max(),
            np.linalg.norm(d.xaxis - axes, axis=1).max(),
            max(np.linalg.norm(d.site(k + "_tip").xpos / MM - tips[k]) for k in rig.sk.DIGITS)]


def poses(rig, m, d):
    """Rounded-proxy contacts and the profile's own warnings at every named pose."""
    out = {}
    for name in rig.sk.POSES:
        q = rig.angles(name)
        d.qpos[:] = q
        mj.mj_forward(m, d)
        near = min(rig.sk.drive_gaps(name).items(), key=lambda p: p[1])
        out[name] = dict(proxy_contacts=int(d.ncon), drive_box_gap_mm=round(near[1], 4), drive_pair=list(near[0]),
                         warnings=list(rig.warnings(np.rad2deg(q))))
        if name.startswith("pinch"):
            digit = name.removeprefix("pinch_").replace("pinch", "index")
            a, b = m.geom(digit + "_dip_pad").id, m.geom("thumb_ip_pad").id
            na, nb = (-d.body(k).xmat.reshape(3, 3)[:, 2] for k in (digit + "_dip", "thumb_ip"))
            out[name].update(pad_proxy_gap_mm=round(mj.mj_geomDistance(m, d, a, b, 0.25, None) / MM, 4),
                             palmar_angle_deg=round(float(np.rad2deg(np.arccos(np.clip(na @ nb, -1, 1)))), 3))
    return out


def rest(rig, m, d):
    """Powered 3 s hold in four gravity directions, plus an independent bearing-load check."""
    out, gravity, tip = {}, m.opt.gravity.copy(), rig.sk.tips("rest")
    for name, g in (("palm_down", (0, 0, -1)), ("palm_up", (0, 0, 1)), ("fingers_down", (0, 1, 0)), ("thumb_down", (-1, 0, 0))):
        m.opt.gravity[:] = np.array(g) * np.linalg.norm(gravity)
        mj.mj_resetDataKeyframe(m, d, m.key("rest").id)
        mj.mj_step(m, d, nstep=2000)
        before = d.qpos.copy()
        mj.mj_step(m, d, nstep=1000)
        mj.mj_forward(m, d)
        out[name] = dict(error_deg=round(float(np.rad2deg(abs(d.qpos - d.ctrl)).max()), 5),
                         drift_last_s_deg=float(np.rad2deg(abs(d.qpos - before)).max()),
                         tip_error_mm=round(max(float(np.linalg.norm(d.site(k + "_tip").xpos / MM - tip[k])) for k in tip), 4),
                         contacts=int(d.ncon), bending_check_Nm=Reactions(m).gravity_error(m, d))
    m.opt.gravity[:] = gravity
    return out


def exercise(rig, m, d):
    """Command every axis alone from the settled spread pose."""
    rows = []
    for i, j in enumerate(rig.joints):
        mj.mj_resetDataKeyframe(m, d, m.key("spread").id)
        mj.mj_step(m, d, nstep=1000)
        start = d.qpos.copy()
        delta = {"index_spread": -4., "middle_spread": -2., "ring_spread": 2., "little_spread": 4.}.get(j.name, 12.)
        base, cross, peak, over, contacts = d.ctrl[i], 0., 0., 0., 0
        for f in np.minimum(1., np.arange(1, 81) / 35):
            d.ctrl[i] = base + np.deg2rad(delta) * f * f * (3 - 2 * f)
            mj.mj_step(m, d, nstep=10)
            move = np.rad2deg(d.qpos - start)
            cross, peak = max(cross, abs(np.delete(move, i)).max()), max(peak, abs(d.actuator_force[i]))
            over = max(over, (m.jnt_range[:, 0] - d.qpos).max(), (d.qpos - m.jnt_range[:, 1]).max())
            contacts = max(contacts, d.ncon)
        axis = rig.sk.frames()[j.child][:3, :3] @ j.axis
        rows.append(dict(joint=j.name, min_deg=j.limits[0], max_deg=j.limits[1],
                         output_sign=round(float(axis @ rig.sk.drive_frame(j.name)[:3, 0])), commanded_deg=delta,
                         moved_deg=round(float(move[i]), 5), max_other_deg=round(float(cross), 5),
                         peak_Nm=round(float(peak), 6), limit_excess_deg=round(float(np.rad2deg(over)), 6),
                         contacts=int(contacts)))
        if np.any(d.warning.number):
            raise RuntimeError(f"{j.name}: MuJoCo warning")
    return rows


def verify(rig, m, *, samples=200):
    controls(rig, m)
    d, rng = mj.MjData(m), np.random.default_rng(20)
    tested = [rig.angles(p) for p in rig.sk.POSES] + [rng.uniform(*m.jnt_range.T) for _ in range(samples)]
    worst = np.max([kinematics(rig, m, d, q) for q in tested], axis=0).tolist()
    fk = dict(zip(("origin_mm", "rotation_deg", "axis_vector", "tip_mm"), worst, strict=True))
    named, hold, rows = poses(rig, m, d), rest(rig, m, d), exercise(rig, m, d)
    checks = dict(
        fk=max(worst) < 1e-6,
        rest=all(h["error_deg"] < 1.5 and h["drift_last_s_deg"] < 0.02 and not h["contacts"] for h in hold.values()),
        bearing_transform=max(h["bending_check_Nm"] for h in hold.values()) < 1e-5,
        individual_commands=all(abs(r["moved_deg"] - r["commanded_deg"]) < 0.4 and r["max_other_deg"] < 0.4
                                and r["limit_excess_deg"] < 0.1 and r["output_sign"] in (-1, 1) and not r["contacts"]
                                for r in rows))
    return dict(joints=m.njnt, controls=m.nu, fk_samples=len(tested), fk_max_error=fk, poses=named,
                powered_rest_3s=hold, checks=checks), rows


def drive_screen(rig, q):
    """Drive boxes and the profile's own motion rules along integrated joint angles."""
    best, flags = (np.inf, ()), {}
    # A joint resting on its stop reads a hair past it. Overshoot is scored on its own.
    lo, hi = np.array([j.limits for j in rig.joints], float).T
    for row in np.rad2deg(q):
        pair, gap = min(rig.sk.drive_gaps(rig.named(row)).items(), key=lambda x: x[1])
        best = min(best, (gap, pair))
        for text in rig.warnings(np.clip(row, lo, hi)):
            key = " ".join(w for w in text.split() if not any(c.isdigit() for c in w))
            flags[key] = flags.get(key, 0) + 1
    return dict(samples=len(q), drive_box_min_mm=round(float(best[0]), 4), drive_pair=list(best[1]), profile_warnings=flags)
