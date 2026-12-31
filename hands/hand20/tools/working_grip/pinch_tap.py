"""Portable MuJoCo + exact-FCL soft-contact pinch tap and release audit on the verified 416 working hand.

Analysis-only simulation (`analysis_only_simulation: true`, `research_only: true`,
`no_certification: true`, `no_motion_authorization: true`, `no_hardware_controls: true`).
Not motor commands, not hardware authorization, and not a manufacturing or thermal claim.

Uses `tools.working_grip.manifest.load_verified_working_416` to cryptographically verify the
unified 416-part working-hand export (361 solids + 55 reference wires/taps/looms), compares
exact exported STL pad gaps against MuJoCo `slab` convex-piece gaps and default capsule proxy
gaps, and simulates strictly torque-limited (<= 0.21 N*m) bounded small closure + hold + release
across all four stored pinch poses (`pinch_index`, `pinch_middle`, `pinch_ring`, `pinch_little`).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from time import monotonic
from xml.etree import ElementTree as ET

import fcl
import mujoco as mj
import numpy as np
import trimesh

from simulation.model import vec, xml
from slim import profile as P
from slim.architecture import motion_guard
from slim.simulation import inertia, model as sim_model, rig as rigs

from .locked import CMC_RESERVE_MAX_DEG, SELF_CURL_MIN_MM
from .manifest import EXPECTED_REFERENCE_PARTS, EXPECTED_SOLID_PARTS, load_verified_working_416
from .replay import measure_trajectory_curl_gaps

SCHEMA = "hand20.working_grip.pinch_tap.v0.1"
TRAJECTORY_SCHEMA = "hand20.working_grip.pinch_tap_trajectory.v0.1"
PINCH_POSES = ("pinch_index", "pinch_middle", "pinch_ring", "pinch_little")
TORQUE_CAP_NM = float(rigs.SERVO["torque_cap_Nm"])
TORQUE_SAT_THRESHOLD_NM = TORQUE_CAP_NM - 0.001
CONSERVATIVE_FORCE_MAX_N = 2.0

# Timeline (seconds)
T_PRE_END = 0.30
T_CLOSE_END = 0.80
T_HOLD_END = 1.50
T_RELEASE_END = 2.00
T_END = 2.40

# Bounded uniform over-travel past first exact-STL contact (mm along pad-closing Jacobian)
OVER_TRAVEL_MM = 1.50
MAX_JOINT_DELTA_DEG = 4.0
DEFAULT_TRAJECTORY_FPS = 30.0

DISCLAIMER = dict(
    analysis_only_simulation=True,
    research_only=True,
    eligible_or_publishable=False,
    no_certification=True,
    no_motion_authorization=True,
    no_hardware_controls=True,
    note=(
        "Analysis-only MuJoCo + exact-FCL soft-contact pinch study on neutral CAD exports. "
        "Not a motion authority, not executable hardware commands, and not a hardware, thermal, "
        "friction, or certification guarantee."
    ),
)


def _min_jerk(s: float) -> float:
    s = float(np.clip(s, 0.0, 1.0))
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)


def _phase_at(t: float) -> str:
    if t < T_PRE_END:
        return "pre_settle"
    if t < T_CLOSE_END:
        return "close"
    if t < T_HOLD_END:
        return "hold"
    if t < T_RELEASE_END:
        return "release"
    return "post_release"


def _make_bvh(mesh: trimesh.Trimesh) -> fcl.CollisionObject:
    bvh = fcl.BVHModel()
    bvh.beginModel(len(mesh.vertices), len(mesh.faces))
    bvh.addSubModel(np.asarray(mesh.vertices, dtype=float), np.asarray(mesh.faces, dtype=np.int32))
    bvh.endModel()
    return fcl.CollisionObject(bvh, fcl.Transform())


def _signed_fcl_gap(a: fcl.CollisionObject, b: fcl.CollisionObject) -> float:
    hit = fcl.CollisionResult()
    if fcl.collide(a, b, fcl.CollisionRequest(num_max_contacts=32, enable_contact=True), hit) and hit.contacts:
        return -float(max(abs(c.penetration_depth) for c in hit.contacts))
    return float(fcl.distance(a, b, fcl.DistanceRequest(enable_nearest_points=False), fcl.DistanceResult()))


def _build_full_cad_self_contact_xml(
    rig,
    inert: dict,
    pieces: list,
    *,
    solref_tc_s: float = float(rigs.CONTACT["time_constant_s"]),
    dt_s: float = 0.001,
    unpowered: bool = False,
) -> tuple[str, dict[str, str]]:
    """Build MuJoCo XML with all solid CAD slab meshes active for self-contact (only adjacent hinge links excluded)."""
    tree = sim_model.hand(rig, inert)
    opt = tree.find("option")
    opt.set("timestep", f"{dt_s:.6f}")

    for gdef in tree.findall(".//default/geom"):
        gdef.set("solref", vec([solref_tc_s, 1.0]))

    if unpowered:
        for pos_def in tree.findall(".//default/default[@class='output']/position"):
            pos_def.set("forcerange", "0 0")
            pos_def.set("kp", "0")
            pos_def.set("kv", "0")

    world = tree.find("worldbody")
    palm = world.find(".//body[@name='palm']")
    bodies = {b.get("name"): b for b in palm.iter("body")}
    for b in bodies.values():
        for g in list(b.findall("geom")):
            b.remove(g)

    bmap = sim_model.bits(rig)
    all_links = sum(bmap.values())
    adj = {k: set() for k in bmap}
    for j in rig.joints:
        adj[j.parent].add(j.child)
        adj[j.child].add(j.parent)

    assets = ET.SubElement(tree, "asset")
    geom_to_part: dict[str, str] = {}
    for i, (part, link, soft, verts) in enumerate(pieces):
        gname = f"cad_{i}_{part}"
        geom_to_part[gname] = part
        ET.SubElement(assets, "mesh", name=gname, vertex=vec(verts * rigs.MM), inertia="convex")
        skip_mask = bmap[link]
        for nb in adj[link]:
            skip_mask |= bmap[nb]
        aff = all_links ^ skip_mask
        fric = rigs.CONTACT["elastomer_friction"] if soft else rigs.CONTACT["sliding_friction"]
        ET.SubElement(
            bodies[link],
            "geom",
            type="mesh",
            name=gname,
            mesh=gname,
            mass="0",
            contype=str(bmap[link]),
            conaffinity=str(aff),
            friction=vec([fric, 0.0, 0.0]),
            solref=vec([solref_tc_s, 1.0]),
        )

    return xml(tree), geom_to_part


def _pad_gap_exact(
    rig,
    q_deg_dict: dict[str, float],
    cup_body: str,
    cup_obj: fcl.CollisionObject,
    tpad_obj: fcl.CollisionObject,
) -> float:
    frames = rig.sk.frames(q_deg_dict)
    cup_obj.setTransform(fcl.Transform(frames[cup_body][:3, :3], frames[cup_body][:3, 3]))
    tpad_obj.setTransform(fcl.Transform(frames["thumb_ip"][:3, :3], frames["thumb_ip"][:3, 3]))
    return _signed_fcl_gap(cup_obj, tpad_obj)


def _compute_closure_plan(
    rig,
    pose: str,
    cup_body: str,
    cup_obj: fcl.CollisionObject,
    tpad_obj: fcl.CollisionObject,
) -> dict:
    """Compute exact-STL Jacobian d(gap)/dq, smallest closure, encoder resolution, and bounded q_tap / q_open."""
    digit = pose.split("_")[1]
    q0_dict = dict(P.POSES[pose])
    g0 = _pad_gap_exact(rig, q0_dict, cup_body, cup_obj, tpad_obj)

    active_joints = [
        f"{digit}_mcp", f"{digit}_pip", f"{digit}_dip",
        "thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip",
    ]
    limits = {j.name: (float(j.limits[0]), float(j.limits[1])) for j in rig.joints}
    eps_deg = 0.05

    jac_mm_per_deg: dict[str, float] = {}
    for jn in active_joints:
        lo, hi = limits[jn]
        q_p = dict(q0_dict)
        q_m = dict(q0_dict)
        dp = min(eps_deg, hi - q0_dict[jn])
        dm = min(eps_deg, q0_dict[jn] - lo)
        if dp >= 1e-4 and dm >= 1e-4:
            q_p[jn] += dp
            q_m[jn] -= dm
            gp = _pad_gap_exact(rig, q_p, cup_body, cup_obj, tpad_obj)
            gm = _pad_gap_exact(rig, q_m, cup_body, cup_obj, tpad_obj)
            jac_mm_per_deg[jn] = (gp - gm) / (dp + dm)
        elif dp >= 1e-4:
            q_p[jn] += dp
            gp = _pad_gap_exact(rig, q_p, cup_body, cup_obj, tpad_obj)
            jac_mm_per_deg[jn] = (gp - g0) / dp
        else:
            q_m[jn] -= dm
            gm = _pad_gap_exact(rig, q_m, cup_body, cup_obj, tpad_obj)
            jac_mm_per_deg[jn] = (g0 - gm) / dm

    single_joint_closures = {}
    for jn, dg in jac_mm_per_deg.items():
        if abs(dg) > 1e-4:
            dq_needed = -g0 / dg
            lo, hi = limits[jn]
            feasible = lo <= q0_dict[jn] + dq_needed <= hi
            single_joint_closures[jn] = dict(
                dgap_mm_per_deg=round(dg, 4),
                dq_to_contact_deg=round(dq_needed, 4),
                within_profile_limits=bool(feasible),
            )

    vec_j: list[float] = []
    vec_names: list[str] = []
    for jn in active_joints:
        dg = jac_mm_per_deg[jn]
        lo, hi = limits[jn]
        close_sign = -1.0 if dg > 0 else 1.0
        headroom = (hi - q0_dict[jn]) if close_sign > 0 else (q0_dict[jn] - lo)
        if abs(dg) > 0.05 and headroom >= 0.5:
            vec_names.append(jn)
            vec_j.append(dg)
    j_arr = np.asarray(vec_j, dtype=float)
    j_norm_sq = float(np.dot(j_arr, j_arr))

    dq_contact_vec = -(g0 / j_norm_sq) * j_arr
    dq_contact_l2_deg = float(np.linalg.norm(dq_contact_vec))

    q_contact_dict = dict(q0_dict)
    for jn, dv in zip(vec_names, dq_contact_vec):
        q_contact_dict[jn] = float(np.clip(q0_dict[jn] + dv, limits[jn][0], limits[jn][1]))
    g_at_linear_contact = _pad_gap_exact(rig, q_contact_dict, cup_body, cup_obj, tpad_obj)

    target_closure_mm = g0 + OVER_TRAVEL_MM
    dq_tap_vec = -(target_closure_mm / j_norm_sq) * j_arr
    dq_tap_dict: dict[str, float] = {}
    q_tap_dict = dict(q0_dict)
    for jn, dv in zip(vec_names, dq_tap_vec):
        dv_clamped = float(np.clip(dv, -MAX_JOINT_DELTA_DEG, MAX_JOINT_DELTA_DEG))
        lo, hi = limits[jn]
        q_new = float(np.clip(q0_dict[jn] + dv_clamped, lo, hi))
        dq_tap_dict[jn] = round(q_new - q0_dict[jn], 4)
        q_tap_dict[jn] = q_new

    dq_open_vec = +(OVER_TRAVEL_MM / j_norm_sq) * j_arr
    dq_open_dict: dict[str, float] = {}
    q_open_dict = dict(q0_dict)
    for jn, dv in zip(vec_names, dq_open_vec):
        dv_clamped = float(np.clip(dv, -MAX_JOINT_DELTA_DEG, MAX_JOINT_DELTA_DEG))
        lo, hi = limits[jn]
        q_new = float(np.clip(q0_dict[jn] + dv_clamped, lo, hi))
        dq_open_dict[jn] = round(q_new - q0_dict[jn], 4)
        q_open_dict[jn] = q_new

    max_sens = max(abs(v) for v in jac_mm_per_deg.values())
    deg_for_0p05mm = 0.05 / max_sens
    deg_for_0p10mm = 0.10 / max_sens
    bits_for_0p05mm = float(np.ceil(np.log2(360.0 / deg_for_0p05mm)))
    bits_for_0p10mm = float(np.ceil(np.log2(360.0 / deg_for_0p10mm)))

    return dict(
        idle_exact_stl_gap_mm=round(g0, 4),
        jacobian_mm_per_deg={k: round(v, 4) for k, v in jac_mm_per_deg.items()},
        single_joint_closures=single_joint_closures,
        coordinated_min_norm_contact=dict(
            joints={jn: round(float(dv), 4) for jn, dv in zip(vec_names, dq_contact_vec)},
            l2_norm_deg=round(dq_contact_l2_deg, 4),
            exact_stl_gap_at_linear_contact_mm=round(g_at_linear_contact, 4),
        ),
        encoder_resolution_needed=dict(
            max_joint_sensitivity_mm_per_deg=round(max_sens, 4),
            step_deg_for_0p05mm=round(deg_for_0p05mm, 4),
            min_bits_for_0p05mm=int(bits_for_0p05mm),
            step_deg_for_0p10mm=round(deg_for_0p10mm, 4),
            min_bits_for_0p10mm=int(bits_for_0p10mm),
        ),
        bounded_tap_delta_deg=dq_tap_dict,
        q_tap_deg={k: round(v, 4) for k, v in q_tap_dict.items()},
        q_tap_curl_gap_mm=round(float(min(P.curl_gaps(q_tap_dict).values())), 3),
        bounded_open_delta_deg=dq_open_dict,
        q_open_deg={k: round(v, 4) for k, v in q_open_dict.items()},
    )


def _simulate_tap_case(
    rig,
    mj_model: mj.MjModel,
    geom_to_part: dict[str, str],
    pose: str,
    q_tap_deg_dict: dict[str, float],
    *,
    q_release_deg_dict: dict[str, float] | None = None,
    hold_open: bool = False,
    unpowered: bool = False,
    record_fps: float | None = None,
    pad_local_sites_mm: tuple[np.ndarray, np.ndarray] | None = None,
) -> tuple[dict, list[dict] | None]:
    """Run one deterministic MuJoCo tap-and-release trial and return full metrics (+ optional trajectory frames)."""
    digit = pose.split("_")[1]
    cup_body = f"{digit}_dip"
    intended_pair = frozenset({f"plate_{digit}_dip_cup", "thumb_ip_pad"})
    dt = float(mj_model.opt.timestep)
    n_steps = int(round(T_END / dt))
    joint_names = [j.name for j in rig.joints]
    cmc_idx = joint_names.index("thumb_cmc")

    q_pre_rad = np.asarray(rig.angles(pose), dtype=float)
    q_rel_rad = (
        np.deg2rad(np.array([q_release_deg_dict[j.name] for j in rig.joints], dtype=float))
        if q_release_deg_dict is not None
        else q_pre_rad.copy()
    )
    q_tap_rad = np.deg2rad(np.array([q_tap_deg_dict[j.name] for j in rig.joints], dtype=float))
    if hold_open:
        q_tap_rad = q_rel_rad.copy()

    d = mj.MjData(mj_model)
    d.qpos[:] = q_rel_rad
    d.qvel[:] = 0.0
    d.ctrl[:] = q_rel_rad
    mj.mj_forward(mj_model, d)

    targets_rad = np.zeros((n_steps, mj_model.nu), dtype=float)
    q_hist = np.zeros((n_steps, mj_model.nq), dtype=float)

    pre_fn_max = 0.0
    hold_fn_samples: list[float] = []
    hold_ft_samples: list[float] = []
    peak_fn_N = 0.0
    peak_ft_N = 0.0
    peak_fn_step = -1
    post_release_fn_max = 0.0

    forbidden_contacts: dict[tuple[str, str], float] = {}
    peak_torque_Nm = 0.0
    peak_torque_joint = ""
    sat_steps = 0

    record_stride = max(1, int(round(1.0 / (record_fps * dt)))) if record_fps else 0
    traj_frames: list[dict] | None = [] if record_fps else None

    cforce = np.zeros(6, dtype=float)
    for step in range(n_steps):
        t = step * dt
        if t < T_PRE_END:
            s = 0.0
        elif t < T_CLOSE_END:
            s = _min_jerk((t - T_PRE_END) / (T_CLOSE_END - T_PRE_END))
        elif t < T_HOLD_END:
            s = 1.0
        elif t < T_RELEASE_END:
            s = 1.0 - _min_jerk((t - T_HOLD_END) / (T_RELEASE_END - T_HOLD_END))
        else:
            s = 0.0

        cmd = q_rel_rad + s * (q_tap_rad - q_rel_rad)
        targets_rad[step] = cmd
        d.ctrl[:] = cmd
        mj.mj_step(mj_model, d)
        q_hist[step] = d.qpos[:]

        # Always measure actuator torques directly (even when unpowered, to prove 0.0 N*m)
        abs_tau = np.abs(d.actuator_force)
        j_idx = int(np.argmax(abs_tau))
        step_peak_tau = float(abs_tau[j_idx])
        if step_peak_tau > peak_torque_Nm:
            peak_torque_Nm = step_peak_tau
            peak_torque_joint = joint_names[j_idx] if step_peak_tau > 0.0 else ""
        if not unpowered and step_peak_tau >= TORQUE_SAT_THRESHOLD_NM:
            sat_steps += 1

        # Tally all MuJoCo contacts (zero forbidden exclusions)
        step_intended_fn = 0.0
        step_intended_ft = 0.0
        step_forb_count = 0
        for k in range(d.ncon):
            con = d.contact[k]
            g1 = mj.mj_id2name(mj_model, mj.mjtObj.mjOBJ_GEOM, con.geom1)
            g2 = mj.mj_id2name(mj_model, mj.mjtObj.mjOBJ_GEOM, con.geom2)
            p1 = geom_to_part[g1]
            p2 = geom_to_part[g2]
            mj.mj_contactForce(mj_model, d, k, cforce)
            fn = float(max(0.0, cforce[0]))
            ft = float(np.hypot(cforce[1], cforce[2]))
            if frozenset({p1, p2}) == intended_pair:
                step_intended_fn += fn
                step_intended_ft += ft
            else:
                step_forb_count += 1
                pair_key = tuple(sorted((p1, p2)))
                if fn > forbidden_contacts.get(pair_key, -1.0):
                    forbidden_contacts[pair_key] = fn

        if t < T_PRE_END:
            pre_fn_max = max(pre_fn_max, step_intended_fn)
        elif T_CLOSE_END <= t < T_HOLD_END:
            hold_fn_samples.append(step_intended_fn)
            hold_ft_samples.append(step_intended_ft)
        elif t >= T_RELEASE_END + 0.05:
            post_release_fn_max = max(post_release_fn_max, step_intended_fn)

        if step_intended_fn > peak_fn_N:
            peak_fn_N = step_intended_fn
            peak_ft_N = step_intended_ft
            peak_fn_step = step

        if traj_frames is not None and (step % record_stride == 0 or step == n_steps - 1):
            q_step_deg = np.rad2deg(d.qpos[:])
            q_step_map = {jn: float(q_step_deg[i]) for i, jn in enumerate(joint_names)}
            frame_entry: dict = dict(
                t_s=round(t, 4),
                phase=_phase_at(t),
                q_deg=[round(float(v), 4) for v in q_step_deg],
                intended_fn_N=round(step_intended_fn, 4),
                intended_ft_N=round(step_intended_ft, 4),
                peak_torque_Nm=round(step_peak_tau, 5),
                forbidden_contact_count=step_forb_count,
            )
            if pad_local_sites_mm is not None:
                c_cup_loc, c_tpad_loc = pad_local_sites_mm
                fr = rig.sk.frames(q_step_map)
                p_cup = fr[cup_body][:3, :3] @ c_cup_loc + fr[cup_body][:3, 3]
                p_tpad = fr["thumb_ip"][:3, :3] @ c_tpad_loc + fr["thumb_ip"][:3, 3]
                frame_entry["finger_pad_site_mm"] = [round(float(x), 3) for x in p_cup]
                frame_entry["thumb_pad_site_mm"] = [round(float(x), 3) for x in p_tpad]
                frame_entry["site_distance_mm"] = round(float(np.linalg.norm(p_cup - p_tpad)), 3)
            traj_frames.append(frame_entry)

    n_steady = max(1, int(round(0.40 / dt)))
    steady_fn_N = float(np.mean(hold_fn_samples[-n_steady:])) if hold_fn_samples else 0.0
    steady_ft_N = float(np.mean(hold_ft_samples[-n_steady:])) if hold_ft_samples else 0.0

    idx_hold = min(n_steps - 1, int(round(1.30 / dt)))
    q_hold_deg = np.rad2deg(q_hist[idx_hold])
    q_end_deg = np.rad2deg(q_hist[-1])
    q_pre_deg = np.rad2deg(q_rel_rad)
    q_tap_deg = np.rad2deg(q_tap_rad)
    thumb_cmc_max_deg = float(np.max(np.rad2deg(q_hist[:, cmc_idx])))

    max_limit_violation_deg = 0.0
    for i, j in enumerate(rig.joints):
        lo, hi = float(j.limits[0]), float(j.limits[1])
        q_j = np.rad2deg(q_hist[:, i])
        v = max(float(lo - q_j.min()), float(q_j.max() - hi), 0.0)
        if v > max_limit_violation_deg:
            max_limit_violation_deg = v

    curl_stats = measure_trajectory_curl_gaps(
        rig, q_pre_deg, q_tap_deg, targets_rad, q_hist, q_hist[-1], dt
    )

    metrics = dict(
        dt_s=dt,
        pre_settle_max_fn_N=round(pre_fn_max, 5),
        peak_intended_fn_N=round(peak_fn_N, 4),
        peak_intended_ft_N=round(peak_ft_N, 4),
        peak_fn_time_s=round(peak_fn_step * dt, 4) if peak_fn_step >= 0 else None,
        steady_hold_fn_N=round(steady_fn_N, 4),
        steady_hold_ft_N=round(steady_ft_N, 4),
        post_release_max_fn_N=round(post_release_fn_max, 5),
        clean_release_ok=bool(post_release_fn_max <= 1e-4),
        within_2N_target=bool(peak_fn_N <= CONSERVATIVE_FORCE_MAX_N),
        peak_torque_Nm=round(peak_torque_Nm, 5),
        peak_torque_joint=peak_torque_joint,
        torque_cap_Nm=TORQUE_CAP_NM,
        torque_sat_s=round(sat_steps * dt, 4),
        thumb_cmc_max_deg=round(thumb_cmc_max_deg, 4),
        thumb_cmc_reserve_ok=bool(thumb_cmc_max_deg <= CMC_RESERVE_MAX_DEG),
        forbidden_contact_count=len(forbidden_contacts),
        forbidden_contacts={f"{a}<->{b}": round(f, 5) for (a, b), f in sorted(forbidden_contacts.items())},
        pad_vs_pad_only_ok=bool(len(forbidden_contacts) == 0),
        max_profile_limit_violation_deg=round(max_limit_violation_deg, 5),
        curl_stats=curl_stats,
        max_end_return_err_deg=round(float(np.max(np.abs(q_end_deg - q_pre_deg))), 4),
        q_hold_deg={j.name: round(float(q_hold_deg[i]), 4) for i, j in enumerate(rig.joints)},
        q_end_deg={j.name: round(float(q_end_deg[i]), 4) for i, j in enumerate(rig.joints)},
    )
    return metrics, traj_frames


def _audit_all_solids_and_refs_fcl(
    rig,
    solid_bvhs: dict[str, tuple[str, fcl.CollisionObject, np.ndarray, float]],
    ref_bvhs: dict[str, tuple[str, fcl.CollisionObject, np.ndarray, float]],
    q_deg_dict: dict[str, float],
    intended_pair: frozenset[str],
) -> dict:
    """Exact STL FCL check at achieved q: intended pad pair + all non-adjacent solids + 55 reference wires."""
    if len(solid_bvhs) != EXPECTED_SOLID_PARTS:
        raise ValueError(f"Expected {EXPECTED_SOLID_PARTS} solid BVHs, got {len(solid_bvhs)}")
    if len(ref_bvhs) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(f"Expected {EXPECTED_REFERENCE_PARTS} reference BVHs, got {len(ref_bvhs)}")

    frames = rig.sk.frames(q_deg_dict)
    adj = {k: {k} for k in rig.sk.LINKS}
    for j in rig.joints:
        adj[j.parent].add(j.child)
        adj[j.child].add(j.parent)

    solid_names = list(solid_bvhs.keys())
    s_centers = {}
    s_radii = {}
    s_bodies = {}
    for nm, (body, obj, c_loc, r_loc) in solid_bvhs.items():
        tf = frames[body]
        obj.setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
        s_centers[nm] = tf[:3, :3] @ c_loc + tf[:3, 3]
        s_radii[nm] = r_loc
        s_bodies[nm] = body

    pa, pb = sorted(intended_pair)
    intended_exact_gap_mm = _signed_fcl_gap(solid_bvhs[pa][1], solid_bvhs[pb][1])

    tightest_forb_gap = float("inf")
    tightest_forb_pair = None
    forb_hits: list[dict] = []
    n_s = len(solid_names)
    for i in range(n_s):
        na = solid_names[i]
        ba = s_bodies[na]
        ca, ra = s_centers[na], s_radii[na]
        for j in range(i + 1, n_s):
            nb = solid_names[j]
            bb = s_bodies[nb]
            if bb in adj[ba]:
                continue
            if frozenset({na, nb}) == intended_pair:
                continue
            lb = float(np.linalg.norm(ca - s_centers[nb])) - ra - s_radii[nb]
            if lb >= min(tightest_forb_gap, 2.0):
                continue
            g = _signed_fcl_gap(solid_bvhs[na][1], solid_bvhs[nb][1])
            if g < tightest_forb_gap:
                tightest_forb_gap = g
                tightest_forb_pair = (na, nb)
            if g <= 0.0:
                forb_hits.append(dict(pair=[na, nb], gap_mm=round(g, 4)))

    # Cross-digit reference wires/taps/looms vs non-adjacent solids (same-digit wire routing shares its own link chain)
    tightest_ref_gap = float("inf")
    tightest_ref_pair = None
    for rnm, (rb, robj, rc_loc, rr_loc) in ref_bvhs.items():
        tf = frames[rb]
        robj.setTransform(fcl.Transform(tf[:3, :3], tf[:3, 3]))
        rc = tf[:3, :3] @ rc_loc + tf[:3, 3]
        for snm in solid_names:
            sb = s_bodies[snm]
            if sb in adj[rb]:
                continue
            if rb.split("_")[0] == sb.split("_")[0]:
                continue
            lb = float(np.linalg.norm(rc - s_centers[snm])) - rr_loc - s_radii[snm]
            if lb >= min(tightest_ref_gap, 3.0):
                continue
            g = _signed_fcl_gap(robj, solid_bvhs[snm][1])
            if g < tightest_ref_gap:
                tightest_ref_gap = g
                tightest_ref_pair = (rnm, snm)

    return dict(
        solid_parts_checked=len(solid_bvhs),
        reference_parts_checked=len(ref_bvhs),
        intended_exact_stl_gap_mm=round(intended_exact_gap_mm, 4),
        tightest_non_adjacent_forbidden_solid_mm=round(tightest_forb_gap, 4),
        tightest_non_adjacent_forbidden_solid_pair=list(tightest_forb_pair) if tightest_forb_pair else None,
        forbidden_solid_interferences=forb_hits,
        tightest_cross_digit_ref_wire_mm=round(tightest_ref_gap, 4) if tightest_ref_pair else None,
        tightest_cross_digit_ref_wire_pair=list(tightest_ref_pair) if tightest_ref_pair else None,
        ref_wire_scope_note="Cross-digit rigid neutral reference wire/tap/loom bodies vs non-adjacent solids; same-digit routing pairs excluded.",
    )


def run_pinch_tap_audit(
    manifest_path: Path,
    *,
    expected_manifest_sha256: str,
    expected_skeleton_sha256: str | None = None,
    expected_wire_stamp: str | None = None,
    bare_parent: Path | None = None,
    bare_sha256: str | None = None,
    plate_parent: Path | None = None,
    plate_sha256: str | None = None,
    trajectories_dir: Path | None = None,
    trajectory_fps: float = DEFAULT_TRAJECTORY_FPS,
) -> dict:
    """Run the complete 4-digit soft-contact pinch tap/release audit on a verified 416 working-hand export."""
    t0 = monotonic()
    rig = rigs.load("slim")
    data, pieces, cov, proof = load_verified_working_416(
        rig,
        manifest_path,
        expected_manifest_sha256=expected_manifest_sha256,
        expected_skeleton_sha256=expected_skeleton_sha256,
        expected_wire_stamp=expected_wire_stamp,
        bare_parent=bare_parent,
        bare_sha256=bare_sha256,
        plate_parent=plate_parent,
        plate_sha256=plate_sha256,
    )
    inert = inertia.resolve(rig, data)

    solid_bvhs: dict[str, tuple[str, fcl.CollisionObject, np.ndarray, float]] = {}
    ref_bvhs: dict[str, tuple[str, fcl.CollisionObject, np.ndarray, float]] = {}
    slab_pad_bvhs: dict[str, list[fcl.CollisionObject]] = {}
    pad_set = {f"plate_{d}_dip_cup" for d in ("index", "middle", "ring", "little")} | {"thumb_ip_pad"}

    for p in data["parts"]:
        m = trimesh.load_mesh(p["stl"], force="mesh")
        m.apply_transform(np.asarray(p["body_from_stl"]))
        verts = np.asarray(m.vertices, dtype=float)
        c = 0.5 * (verts.min(axis=0) + verts.max(axis=0))
        r = float(np.linalg.norm(verts - c, axis=1).max())
        entry = (p["body"], _make_bvh(m), c, r)
        if p["process"] != "reference" or p["group"] == "drive":
            solid_bvhs[p["name"]] = entry
        else:
            ref_bvhs[p["name"]] = entry

    if len(solid_bvhs) != EXPECTED_SOLID_PARTS or len(ref_bvhs) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(
            f"Part split mismatch: got {len(solid_bvhs)} solids / {len(ref_bvhs)} references, "
            f"expected {EXPECTED_SOLID_PARTS} / {EXPECTED_REFERENCE_PARTS}"
        )

    for pname, _link, _soft, verts in pieces:
        if pname in pad_set:
            slab_pad_bvhs.setdefault(pname, []).append(_make_bvh(trimesh.convex.convex_hull(verts)))

    mj_proxy = mj.MjModel.from_xml_string(xml(sim_model.hand(rig, inert)))
    mj_proxy_data = mj.MjData(mj_proxy)

    xml_nom, gmap = _build_full_cad_self_contact_xml(
        rig, inert, pieces, solref_tc_s=float(rigs.CONTACT["time_constant_s"]), dt_s=0.001
    )
    if len(set(gmap.values())) != EXPECTED_SOLID_PARTS:
        raise ValueError(
            f"MuJoCo CAD self-contact model covers {len(set(gmap.values()))} solids, expected {EXPECTED_SOLID_PARTS}"
        )
    mj_nom = mj.MjModel.from_xml_string(xml_nom)

    xml_stiff, _ = _build_full_cad_self_contact_xml(rig, inert, pieces, solref_tc_s=0.003, dt_s=0.001)
    mj_stiff = mj.MjModel.from_xml_string(xml_stiff)

    xml_soft, _ = _build_full_cad_self_contact_xml(rig, inert, pieces, solref_tc_s=0.012, dt_s=0.001)
    mj_soft = mj.MjModel.from_xml_string(xml_soft)

    xml_half, _ = _build_full_cad_self_contact_xml(
        rig, inert, pieces, solref_tc_s=float(rigs.CONTACT["time_constant_s"]), dt_s=0.0005
    )
    mj_half = mj.MjModel.from_xml_string(xml_half)

    xml_limp, _ = _build_full_cad_self_contact_xml(
        rig, inert, pieces, solref_tc_s=float(rigs.CONTACT["time_constant_s"]), dt_s=0.001, unpowered=True
    )
    mj_limp = mj.MjModel.from_xml_string(xml_limp)

    d_nom_check = mj.MjData(mj_nom)
    joint_names = [j.name for j in rig.joints]
    active_skel = proof.get("parents", {}).get("skeleton_sha256") or motion_guard.profile_sha()
    active_wire = proof.get("parents", {}).get("wire_stamp")

    if trajectories_dir is not None:
        trajectories_dir.mkdir(parents=True, exist_ok=True)
    emitted_trajectories: dict[str, str] = {}

    per_pinch: dict[str, dict] = {}
    for pose in PINCH_POSES:
        digit = pose.split("_")[1]
        cup = f"plate_{digit}_dip_cup"
        cup_body = f"{digit}_dip"
        intended_pair = frozenset({cup, "thumb_ip_pad"})

        q_pre_dict = dict(P.POSES[pose])
        frames = rig.sk.frames(q_pre_dict)
        d_exact = _pad_gap_exact(rig, q_pre_dict, cup_body, solid_bvhs[cup][1], solid_bvhs["thumb_ip_pad"][1])

        for sa in slab_pad_bvhs[cup]:
            sa.setTransform(fcl.Transform(frames[cup_body][:3, :3], frames[cup_body][:3, 3]))
        for sb in slab_pad_bvhs["thumb_ip_pad"]:
            sb.setTransform(fcl.Transform(frames["thumb_ip"][:3, :3], frames["thumb_ip"][:3, 3]))
        d_slab = min(_signed_fcl_gap(sa, sb) for sa in slab_pad_bvhs[cup] for sb in slab_pad_bvhs["thumb_ip_pad"])

        mj_proxy_data.qpos[:] = rig.angles(pose)
        mj.mj_forward(mj_proxy, mj_proxy_data)
        g1 = mj.mj_name2id(mj_proxy, mj.mjtObj.mjOBJ_GEOM, f"{digit}_dip_pad")
        g2 = mj.mj_name2id(mj_proxy, mj.mjtObj.mjOBJ_GEOM, "thumb_ip_pad")
        d_proxy = float(mj.mj_geomDistance(mj_proxy, mj_proxy_data, g1, g2, 0.05, np.zeros(6)) * 1000.0)

        d_nom_check.qpos[:] = rig.angles(pose)
        mj.mj_forward(mj_nom, d_nom_check)
        ncon_cad_pre = int(d_nom_check.ncon)

        plan = _compute_closure_plan(rig, pose, cup_body, solid_bvhs[cup][1], solid_bvhs["thumb_ip_pad"][1])
        pad_sites_loc = (solid_bvhs[cup][2], solid_bvhs["thumb_ip_pad"][2])

        sim_nom, _ = _simulate_tap_case(rig, mj_nom, gmap, pose, plan["q_tap_deg"])
        sim_open_rel, traj_frames = _simulate_tap_case(
            rig,
            mj_nom,
            gmap,
            pose,
            plan["q_tap_deg"],
            q_release_deg_dict=plan["q_open_deg"],
            record_fps=trajectory_fps if trajectories_dir is not None else None,
            pad_local_sites_mm=pad_sites_loc,
        )
        sim_stiff, _ = _simulate_tap_case(
            rig, mj_stiff, gmap, pose, plan["q_tap_deg"], q_release_deg_dict=plan["q_open_deg"]
        )
        sim_soft, _ = _simulate_tap_case(
            rig, mj_soft, gmap, pose, plan["q_tap_deg"], q_release_deg_dict=plan["q_open_deg"]
        )
        sim_half, _ = _simulate_tap_case(
            rig, mj_half, gmap, pose, plan["q_tap_deg"], q_release_deg_dict=plan["q_open_deg"]
        )
        sim_open, _ = _simulate_tap_case(rig, mj_nom, gmap, pose, plan["q_tap_deg"], hold_open=True)
        sim_open_backed, _ = _simulate_tap_case(
            rig, mj_nom, gmap, pose, plan["q_tap_deg"], q_release_deg_dict=plan["q_open_deg"], hold_open=True
        )
        sim_limp, _ = _simulate_tap_case(rig, mj_limp, gmap, pose, plan["q_tap_deg"], unpowered=True)

        fcl_hold = _audit_all_solids_and_refs_fcl(rig, solid_bvhs, ref_bvhs, sim_open_rel["q_hold_deg"], intended_pair)
        fcl_release_qpre = _audit_all_solids_and_refs_fcl(rig, solid_bvhs, ref_bvhs, sim_nom["q_end_deg"], intended_pair)
        fcl_release_open = _audit_all_solids_and_refs_fcl(
            rig, solid_bvhs, ref_bvhs, sim_open_rel["q_end_deg"], intended_pair
        )

        if trajectories_dir is not None and traj_frames is not None:
            tname = f"tap_{digit}.trajectory.json"
            tpath = trajectories_dir / tname
            traj_payload = dict(
                schema=TRAJECTORY_SCHEMA,
                disclaimer=DISCLAIMER,
                pose=pose,
                digit=digit,
                intended_pad_pair=[cup, "thumb_ip_pad"],
                provenance=dict(
                    working_manifest_sha256=expected_manifest_sha256,
                    bare_parent_sha256=bare_sha256,
                    plate_parent_sha256=plate_sha256,
                    skeleton_sha256=active_skel,
                    wire_stamp=active_wire,
                ),
                sampling=dict(
                    fps=trajectory_fps,
                    sim_dt_s=sim_open_rel["dt_s"],
                    duration_s=T_END,
                    frame_count=len(traj_frames),
                    timeline_s=dict(
                        pre_end=T_PRE_END,
                        close_end=T_CLOSE_END,
                        hold_end=T_HOLD_END,
                        release_end=T_RELEASE_END,
                        end=T_END,
                    ),
                ),
                joint_names=joint_names,
                sites=dict(
                    finger_pad_site_mm=f"AABB center of {cup} in palm/world mm frame",
                    thumb_pad_site_mm="AABB center of thumb_ip_pad in palm/world mm frame",
                ),
                clean_release_comparison=dict(
                    open_release_1p5mm=dict(
                        post_release_max_fn_N=sim_open_rel["post_release_max_fn_N"],
                        exact_stl_gap_mm=fcl_release_open["intended_exact_stl_gap_mm"],
                        clean_release_ok=sim_open_rel["clean_release_ok"],
                    ),
                    release_to_qpre_gravity_sag=dict(
                        post_release_max_fn_N=sim_nom["post_release_max_fn_N"],
                        exact_stl_gap_mm=fcl_release_qpre["intended_exact_stl_gap_mm"],
                        clean_release_ok=sim_nom["clean_release_ok"],
                    ),
                ),
                frames=traj_frames,
            )
            tpath.write_text(json.dumps(traj_payload, indent=2) + "\n", encoding="utf-8")
            emitted_trajectories[pose] = tname

        per_pinch[pose] = dict(
            intended_pad_pair=[cup, "thumb_ip_pad"],
            precontact_gap_comparison=dict(
                exact_stl_gap_mm=round(d_exact, 4),
                mj_slab_hull_gap_mm=round(d_slab, 4),
                mj_slab_err_mm=round(d_slab - d_exact, 4),
                mj_default_proxy_gap_mm=round(d_proxy, 4),
                mj_default_proxy_err_mm=round(d_proxy - d_exact, 4),
                mj_default_proxy_ncon=int(mj_proxy_data.ncon),
                mj_cad361_ncon=ncon_cad_pre,
            ),
            closure_kinematics=plan,
            sim_release_to_qpre=sim_nom,
            sim_with_open_release=sim_open_rel,
            fcl_cutpoint_hold=fcl_hold,
            fcl_cutpoint_release_to_qpre=fcl_release_qpre,
            fcl_cutpoint_open_release=fcl_release_open,
            sensitivity=dict(
                spring_stiff_tc0p003s=dict(
                    steady_hold_fn_N=sim_stiff["steady_hold_fn_N"],
                    peak_intended_fn_N=sim_stiff["peak_intended_fn_N"],
                    peak_torque_Nm=sim_stiff["peak_torque_Nm"],
                    pad_vs_pad_only_ok=sim_stiff["pad_vs_pad_only_ok"],
                    clean_release_ok=sim_stiff["clean_release_ok"],
                ),
                spring_soft_tc0p012s=dict(
                    steady_hold_fn_N=sim_soft["steady_hold_fn_N"],
                    peak_intended_fn_N=sim_soft["peak_intended_fn_N"],
                    peak_torque_Nm=sim_soft["peak_torque_Nm"],
                    pad_vs_pad_only_ok=sim_soft["pad_vs_pad_only_ok"],
                    clean_release_ok=sim_soft["clean_release_ok"],
                ),
                half_step_dt0p0005s=dict(
                    steady_hold_fn_N=sim_half["steady_hold_fn_N"],
                    peak_intended_fn_N=sim_half["peak_intended_fn_N"],
                    peak_torque_Nm=sim_half["peak_torque_Nm"],
                    pad_vs_pad_only_ok=sim_half["pad_vs_pad_only_ok"],
                    clean_release_ok=sim_half["clean_release_ok"],
                ),
            ),
            negative_controls=dict(
                held_open_at_qpre=dict(
                    peak_intended_fn_N=sim_open["peak_intended_fn_N"],
                    steady_hold_fn_N=sim_open["steady_hold_fn_N"],
                    forbidden_contact_count=sim_open["forbidden_contact_count"],
                ),
                held_open_backed_off=dict(
                    peak_intended_fn_N=sim_open_backed["peak_intended_fn_N"],
                    steady_hold_fn_N=sim_open_backed["steady_hold_fn_N"],
                    forbidden_contact_count=sim_open_backed["forbidden_contact_count"],
                ),
                unpowered_limp=dict(
                    peak_intended_fn_N=sim_limp["peak_intended_fn_N"],
                    steady_hold_fn_N=sim_limp["steady_hold_fn_N"],
                    peak_torque_Nm=sim_limp["peak_torque_Nm"],
                    max_end_return_err_deg=sim_limp["max_end_return_err_deg"],
                ),
            ),
        )

    return dict(
        schema=SCHEMA,
        disclaimer=DISCLAIMER,
        research_only=True,
        no_certification=True,
        no_motion_authorization=True,
        no_hardware_controls=True,
        pinch_poses_status="provisional_kinematic_precontact_poses_from_active_profile",
        verified_inputs=dict(
            working_manifest_sha256=expected_manifest_sha256,
            bare_parent_sha256=bare_sha256,
            plate_parent_sha256=plate_sha256,
            skeleton_sha256=active_skel,
            wire_stamp=active_wire,
            total_parts=cov["total_manifest_parts"],
            solid_parts=cov["solid_part_count"],
            reference_parts=cov["omitted_reference_count"],
            cad_convex_pieces=cov["total_convex_pieces"],
        ),
        physics_parameters=dict(
            servo=rigs.SERVO,
            contact=rigs.CONTACT,
            over_travel_mm=OVER_TRAVEL_MM,
            max_joint_delta_deg=MAX_JOINT_DELTA_DEG,
            self_curl_min_mm=SELF_CURL_MIN_MM,
            cmc_reserve_max_deg=CMC_RESERVE_MAX_DEG,
            conservative_force_max_N=CONSERVATIVE_FORCE_MAX_N,
        ),
        trajectories=emitted_trajectories,
        per_pinch=per_pinch,
        wall_s=round(monotonic() - t0, 2),
    )


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--manifest", type=Path, required=True, help="Path to verified 416 working manifest.json")
    ap.add_argument("--expected-manifest-sha256", type=str, required=True, help="Full 64-hex SHA-256 of manifest.json")
    ap.add_argument("--expected-skeleton-sha256", type=str, default=None, help="Optional expected skeleton SHA-256")
    ap.add_argument("--expected-wire-stamp", type=str, default=None, help="Optional expected wire bank stamp")
    ap.add_argument("--bare-parent", type=Path, default=None, help="Optional bare 412 parent directory for full verify")
    ap.add_argument("--bare-sha256", type=str, default=None, help="Optional bare 412 manifest SHA-256")
    ap.add_argument("--plate-parent", type=Path, default=None, help="Optional Plate 443 parent directory for full verify")
    ap.add_argument("--plate-sha256", type=str, default=None, help="Optional Plate 443 manifest SHA-256")
    ap.add_argument("--out-json", type=Path, required=True, help="Output JSON report path")
    ap.add_argument("--trajectories-dir", type=Path, default=None, help="Optional dir for 4 compact 30 fps trajectory JSONs")
    ap.add_argument("--trajectory-fps", type=float, default=DEFAULT_TRAJECTORY_FPS, help="Trajectory export FPS (default 30)")
    return ap


def main(argv: list[str] | None = None) -> None:
    args = build_arg_parser().parse_args(argv)
    out = run_pinch_tap_audit(
        args.manifest,
        expected_manifest_sha256=args.expected_manifest_sha256,
        expected_skeleton_sha256=args.expected_skeleton_sha256,
        expected_wire_stamp=args.expected_wire_stamp,
        bare_parent=args.bare_parent,
        bare_sha256=args.bare_sha256,
        plate_parent=args.plate_parent,
        plate_sha256=args.plate_sha256,
        trajectories_dir=args.trajectories_dir,
        trajectory_fps=args.trajectory_fps,
    )
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {args.out_json.name} in {out['wall_s']} s")


if __name__ == "__main__":
    main()
