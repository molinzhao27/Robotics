"""Deterministic Contour kinetics analysis, torque-cap bounds, and real 3D index-pinch audit.

    python -m contour.kinetics.analyze \
        --config-dir hand20/contour/layout/config \
        --glb-dir <path/to/5-posed-glbs> \
        --out out/
"""
from __future__ import annotations

import argparse
import csv
from hashlib import sha256
import json
from math import degrees, exp
from pathlib import Path

import numpy as np
import trimesh

from .model import ContourModel, DIGITS, FINGERS, JOINTS, POSES_5, SUFFIX

TORQUE_CAPS_NM = (0.10, 0.15, 0.21, 0.277, 0.35)
# Elastic tendon loop stiffness from contour/cable/results/differential_audit.json (ss045)
K_LOOP_SS045_N_PER_MM = {"index": 18.91, "middle": 16.90, "ring": 17.60, "little": 23.00}


def _csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _sha256_short(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()[:16]


def _mesh_from_scene(scene: trimesh.Scene, geom_name: str) -> trimesh.Trimesh:
    """Extract a single named geometry transformed into world mm from a GLB scene."""
    nodes = [n for n in scene.graph.nodes_geometry if scene.graph[n][1] == geom_name]
    if not nodes:
        raise KeyError(f"Geometry {geom_name!r} not found in GLB")
    t_mat, _ = scene.graph[nodes[0]]
    mesh = scene.geometry[geom_name].copy()
    mesh.apply_transform(t_mat)
    # GLB exports from trimesh/CadQuery are in mm if extents > 1, or metres if extents < 1
    if float(np.max(scene.extents)) < 1.0:
        mesh.apply_scale(1000.0)
    return mesh


def _min_surface_distance(mesh_a: trimesh.Trimesh, mesh_b: trimesh.Trimesh, n_samples: int = 800) -> dict:
    """Exact 3D surface-to-surface closest points, gap (mm), normals, and opposition angle (deg)."""
    rng = np.random.default_rng(65)
    pts_a, fid_a = trimesh.sample.sample_surface(mesh_a, n_samples, seed=rng)
    # Refine around the closest candidates using exact vertex+sample set
    all_a = np.vstack([mesh_a.vertices, pts_a])
    closest_b, dists, fid_b = trimesh.proximity.closest_point(mesh_b, all_a)
    idx = int(np.argmin(dists))
    p_a = all_a[idx]
    p_b = closest_b[idx]
    # Re-project p_b back onto mesh_a for exact symmetric closest point
    closest_a, d_sym, fid_a_exact = trimesh.proximity.closest_point(mesh_a, p_b[None, :])
    p_a = closest_a[0]
    gap = float(d_sym[0])
    # Check for penetration (inside check)
    signed_b = trimesh.proximity.signed_distance(mesh_b, p_a[None, :])[0]
    if signed_b > 0:  # trimesh signed_distance is positive INSIDE
        gap = -float(signed_b)
    n_a = mesh_a.face_normals[int(fid_a_exact[0])]
    n_b = mesh_b.face_normals[int(fid_b[idx])]
    opp_deg = degrees(float(np.arccos(np.clip(np.dot(n_a, n_b), -1.0, 1.0))))
    vec = p_b - p_a
    vec_norm = float(np.linalg.norm(vec))
    u_ab = (vec / vec_norm).tolist() if vec_norm > 1e-9 else [0.0, 0.0, 0.0]
    return dict(
        gap_mm=round(gap, 3),
        point_a_mm=[round(float(x), 3) for x in p_a],
        point_b_mm=[round(float(x), 3) for x in p_b],
        normal_a=[round(float(x), 4) for x in n_a],
        normal_b=[round(float(x), 4) for x in n_b],
        normal_opposition_deg=round(opp_deg, 2),
        line_of_action_a_to_b=[round(float(x), 4) for x in u_ab],
    )


def audit_pinch_3d(model: ContourModel, glb_dir: Path | None) -> dict:
    """Audit real 3D surface closure & alignment on contour_v42_pinch_index.glb (+ trajectory)."""
    # Kinematic tip-to-tip distance along rest -> pinch_index trajectory
    q_rest = model.pose_dict("rest")
    q_pinch = model.pose_dict("pinch_index")
    traj = []
    for alpha in (0.0, 0.25, 0.50, 0.75, 1.0):
        q_a = {k: (1.0 - alpha) * q_rest[k] + alpha * q_pinch[k] for k in JOINTS}
        tips_a = model.tips(q_a)
        dist = float(np.linalg.norm(tips_a["index"] - tips_a["thumb"]))
        traj.append(dict(
            alpha=alpha,
            index_tip_mm=[round(float(x), 2) for x in tips_a["index"]],
            thumb_tip_mm=[round(float(x), 2) for x in tips_a["thumb"]],
            kinematic_tip_dist_mm=round(dist, 2),
            index_drum_deg=round(model.drum_angle_deg("index", q_a), 2),
        ))

    out = dict(
        kinematic_rest_to_pinch=traj,
        real_3d_glb_verified=False,
        glb_sha256_16=None,
        pairs={},
    )
    if glb_dir is None:
        return out
    glb_path = Path(glb_dir) / "contour_v42_pinch_index.glb"
    if not glb_path.is_file():
        return out
    out["glb_sha256_16"] = _sha256_short(glb_path)
    out["real_3d_glb_verified"] = True
    scene = trimesh.load(glb_path)
    m_idx_tip = _mesh_from_scene(scene, "metal_index_distal_tip")
    m_idx_fork = _mesh_from_scene(scene, "metal_index_distal_fork")
    m_idx_screw = _mesh_from_scene(scene, "metal_index_tip_screw")
    m_th_pad = _mesh_from_scene(scene, "thumb_ip_pad")
    m_th_tip = _mesh_from_scene(scene, "thumb_ip_tip")
    m_th_blade = _mesh_from_scene(scene, "thumb_ip_blade")

    pairs = {
        "index_tip_vs_thumb_pad": _min_surface_distance(m_idx_tip, m_th_pad),
        "index_tip_vs_thumb_tip": _min_surface_distance(m_idx_tip, m_th_tip),
        "index_tip_vs_thumb_blade": _min_surface_distance(m_idx_tip, m_th_blade),
        "index_fork_vs_thumb_pad": _min_surface_distance(m_idx_fork, m_th_pad),
        "index_screw_vs_thumb_pad": _min_surface_distance(m_idx_screw, m_th_pad),
    }
    out["pairs"] = pairs
    p_main = pairs["index_tip_vs_thumb_pad"]
    # Check lateral misalignment in index_dip local frame
    f_pinch = model.frames("pinch_index")
    t_inv = np.linalg.inv(f_pinch["index_dip"])
    p_idx_loc = t_inv[:3, :3] @ np.array(p_main["point_a_mm"]) + t_inv[:3, 3]
    p_th_loc = t_inv[:3, :3] @ np.array(p_main["point_b_mm"]) + t_inv[:3, 3]
    out["index_dip_local_alignment_mm"] = dict(
        index_closest_local_mm=[round(float(x), 2) for x in p_idx_loc],
        thumb_closest_local_mm=[round(float(x), 2) for x in p_th_loc],
        lateral_x_offset_mm=round(float(p_th_loc[0] - p_idx_loc[0]), 2),
        distal_y_offset_mm=round(float(p_th_loc[1] - p_idx_loc[1]), 2),
        palmar_z_gap_mm=round(float(p_th_loc[2] - p_idx_loc[2]), 2),
    )
    out["closes_in_real_3d"] = bool(p_main["gap_mm"] <= 0.5)
    return out


def max_tip_force(
    model: ContourModel,
    digit: str,
    unit_dir: np.ndarray,
    pose_name: str,
    cap_dip_Nm: float,
    cap_other_Nm: float,
    *,
    coupled: bool = True,
    mu_tendon: float = 0.0,
    eta_bevel: float = 1.0,
    pretension_N: float = 25.0,
) -> dict:
    """Exact max static tip force (N) along unit_dir before any actuator hits its cap."""
    u = np.asarray(unit_dir, dtype=float)
    u = u / np.linalg.norm(u)
    # Linear response per 1 N (at mu_tendon=0, exact; with pretension drag, subtract drag from DIP headroom)
    t_per_N = model.required_motor_torques(
        digit, u, pose_name, coupled=coupled, mu_tendon=0.0, eta_bevel=eta_bevel, pretension_N=0.0
    )
    active = [JOINTS.index(f"{digit}_{s}") for s in SUFFIX[digit]]
    f_lim = float("inf")
    bottleneck = ""
    dip_drag_Nm = 0.0
    dip_eta = 1.0
    for idx in active:
        jname = JOINTS[idx]
        is_dip = jname.endswith("_dip")
        cap = cap_dip_Nm if is_dip else cap_other_Nm
        slope = abs(float(t_per_N[idx]))
        if is_dip and mu_tendon > 0.0:
            dip_eta = exp(-mu_tendon * model.wrap_angle_rad(digit, pose_name))
            dip_drag_Nm = 2.0 * pretension_N * (model.drum_radius_mm * 1e-3) * (1.0 - dip_eta)
            headroom = max(0.0, cap - dip_drag_Nm)
            slope = slope / dip_eta
        else:
            headroom = cap
        if slope > 1e-9:
            f_i = headroom / slope
            if f_i < f_lim:
                f_lim = f_i
                bottleneck = jname
    # Elastic DIP droop at f_lim (for fingers only)
    droop_deg = 0.0
    if digit in FINGERS:
        tau_dip_q = abs(float((model.tip_jacobian_m(digit, pose_name).T @ (f_lim * u))[JOINTS.index(f"{digit}_dip")]))
        r2_mm = model.profile["digits"][digit]["r_wire"][2]
        dt_N = (tau_dip_q * 1e3) / r2_mm
        droop_deg = degrees(dt_N / (K_LOOP_SS045_N_PER_MM[digit] * r2_mm))
    return dict(
        max_force_N=round(f_lim, 3) if np.isfinite(f_lim) else 0.0,
        bottleneck_joint=bottleneck,
        dip_eta=round(dip_eta, 4),
        dip_preload_drag_Nm=round(dip_drag_Nm, 4),
        dip_elastic_droop_deg=round(droop_deg, 2),
        torques_at_limit_Nm={JOINTS[i]: round(float(t_per_N[i] * f_lim), 4) for i in active},
    )


def run(args):
    model = ContourModel(args.config_dir)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    # 1. Verification & negative controls
    ver = model.verify_finite_differences()
    if not ver["all_passed"]:
        raise SystemExit(f"Verification failed: {ver}")
    (out / "verification_controls.json").write_text(json.dumps(ver, indent=2) + "\n")

    # 2. All 20 J1506 world actuator axes across 5 actual Contour poses
    axis_rows = []
    for pname in POSES_5:
        for row in model.motor_world_axes(pname):
            axis_rows.append(dict(pose=pname, **{k: (json.dumps(v) if isinstance(v, list) else v) for k, v in row.items()}))
    _csv(out / "j1506_axes_5poses.csv", axis_rows)

    # 3. Real 3D index pinch alignment audit
    pinch_3d = audit_pinch_3d(model, args.glb_dir)
    (out / "pinch_3d_alignment.json").write_text(json.dumps(pinch_3d, indent=2) + "\n")

    # 4. Palmar tip pressing force limits across 5 digits x 5 poses x torque caps + friction/coupling sweeps
    press_rows = []
    for pname in POSES_5:
        f_pose = model.frames(pname)
        for d in DIGITS:
            tip_link = f"{d}_{SUFFIX[d][3]}"
            # Outward palmar pressing direction = -Z of distal link
            u_palmar = -f_pose[tip_link][:3, 2]
            # Nominal torque caps (uniform weaker continuous caps + split 0.277 DIP / 0.35 bevel design caps)
            scenarios = [
                ("cap_0.10_unif", 0.10, 0.10, True, 0.0, 1.0),
                ("cap_0.15_unif", 0.15, 0.15, True, 0.0, 1.0),
                ("cap_0.21_unif", 0.21, 0.21, True, 0.0, 1.0),
                ("cap_0.277dip_0.35bev_ideal", 0.277, 0.35, True, 0.0, 1.0),
                ("cap_0.277dip_0.35bev_uncoupled", 0.277, 0.35, False, 0.0, 1.0),
                ("cap_0.277dip_0.35bev_mu0.10_eta0.92", 0.277, 0.35, True, 0.10, 0.92),
                ("cap_0.277dip_0.35bev_mu0.15_eta0.85", 0.277, 0.35, True, 0.15, 0.85),
                ("cap_0.277dip_0.35bev_mu0.20_eta0.85", 0.277, 0.35, True, 0.20, 0.85),
            ]
            for sname, c_dip, c_oth, cpl, mu_t, eta_b in scenarios:
                res = max_tip_force(model, d, u_palmar, pname, c_dip, c_oth,
                                    coupled=cpl, mu_tendon=mu_t, eta_bevel=eta_b)
                press_rows.append(dict(
                    pose=pname, digit=d, scenario=sname,
                    cap_dip_Nm=c_dip, cap_other_Nm=c_oth, coupled=cpl,
                    mu_tendon=mu_t, eta_bevel=eta_b,
                    max_force_N=res["max_force_N"],
                    bottleneck_joint=res["bottleneck_joint"],
                    dip_eta=res["dip_eta"],
                    dip_preload_drag_Nm=res["dip_preload_drag_Nm"],
                    dip_elastic_droop_deg=res["dip_elastic_droop_deg"],
                ))
    _csv(out / "tip_pressing_limits.csv", press_rows)

    # 5. Index pinch opposing force balance along real 3D line of action
    if pinch_3d["real_3d_glb_verified"]:
        u_i2t = np.array(pinch_3d["pairs"]["index_tip_vs_thumb_pad"]["line_of_action_a_to_b"], dtype=float)
    else:
        tips_p = model.tips("pinch_index")
        v_it = tips_p["thumb"] - tips_p["index"]
        u_i2t = v_it / np.linalg.norm(v_it)

    pinch_rows = []
    for sname, c_dip, c_oth, cpl, mu_t, eta_b in (
        ("cap_0.10_unif", 0.10, 0.10, True, 0.0, 1.0),
        ("cap_0.15_unif", 0.15, 0.15, True, 0.0, 1.0),
        ("cap_0.21_unif", 0.21, 0.21, True, 0.0, 1.0),
        ("cap_0.277dip_0.35bev_ideal", 0.277, 0.35, True, 0.0, 1.0),
        ("cap_0.277dip_0.35bev_mu0.10_eta0.92", 0.277, 0.35, True, 0.10, 0.92),
        ("cap_0.277dip_0.35bev_mu0.15_eta0.85", 0.277, 0.35, True, 0.15, 0.85),
    ):
        ri = max_tip_force(model, "index", u_i2t, "pinch_index", c_dip, c_oth, coupled=cpl, mu_tendon=mu_t, eta_bevel=eta_b)
        rt = max_tip_force(model, "thumb", -u_i2t, "pinch_index", c_dip, c_oth, coupled=cpl, mu_tendon=mu_t, eta_bevel=eta_b)
        f_pair = min(ri["max_force_N"], rt["max_force_N"])
        limiter = ri["bottleneck_joint"] if ri["max_force_N"] <= rt["max_force_N"] else rt["bottleneck_joint"]
        pinch_rows.append(dict(
            scenario=sname, cap_dip_Nm=c_dip, cap_other_Nm=c_oth, mu_tendon=mu_t, eta_bevel=eta_b,
            index_max_N=ri["max_force_N"], index_bottleneck=ri["bottleneck_joint"],
            thumb_max_N=rt["max_force_N"], thumb_bottleneck=rt["bottleneck_joint"],
            pinch_pair_max_N=round(f_pair, 3), pair_bottleneck=limiter,
            index_dip_droop_deg=ri["dip_elastic_droop_deg"],
        ))
    _csv(out / "index_pinch_limits.csv", pinch_rows)

    # 6. Gravity holding torque audit across 4 orientations at rest & pinch_index
    grav_rows = []
    for pname in ("neutral", "rest", "pinch_index"):
        for gname, gvec in (("palm_down", (0, 0, -9.81)), ("palm_up", (0, 0, 9.81)),
                            ("fingers_down", (0, 9.81, 0)), ("thumb_down", (-9.81, 0, 0))):
            tg = model.gravity_joint_torques(pname, gvec)
            c_mat = model.coupling_matrix(pname)
            tm = np.linalg.solve(c_mat.T, tg)
            i_max = int(np.argmax(np.abs(tm)))
            grav_rows.append(dict(
                pose=pname, gravity_dir=gname,
                peak_motor_gravity_Nm=round(float(abs(tm[i_max])), 5),
                peak_joint=JOINTS[i_max],
                pct_of_0p10Nm_cap=round(100.0 * float(abs(tm[i_max])) / 0.10, 2),
                pct_of_0p277Nm_cap=round(100.0 * float(abs(tm[i_max])) / 0.277, 2),
            ))
    _csv(out / "gravity_audit.csv", grav_rows)

    # 7. Summary JSON (basenames only, ZERO absolute paths!)
    hashes = {
        "profile.json": _sha256_short(args.config_dir / "profile.json"),
        "layout.json": _sha256_short(args.config_dir / "layout.json"),
        "poses.json": _sha256_short(args.config_dir / "poses.json"),
    }
    if pinch_3d["glb_sha256_16"]:
        hashes["contour_v42_pinch_index.glb"] = pinch_3d["glb_sha256_16"]
    summary = dict(
        schema="contour.kinetics.v0.1",
        anti_claims=[
            "Static geometric Jacobian and linear-elastic tendon bounds only; no J1506 continuous torque, thermal, gear fatigue, or wire friction sample has been measured.",
            "0.277 N*m (DIP cable) and 0.35 N*m (bevel/MR106) are hypothetical design caps, NOT verified operating ratings; weaker continuous torque bounds (0.10, 0.15, 0.21 N*m) are shown alongside.",
            "No purchasing, payload, or hardware operating claim is made.",
        ],
        units=dict(length="mm", force="N", torque="N*m", angle="deg", stiffness="N/mm"),
        input_sha256_16=hashes,
        verification=ver,
        pinch_3d_alignment=pinch_3d,
        index_pinch_limits=pinch_rows,
        gravity_peak_Nm=max(r["peak_motor_gravity_Nm"] for r in grav_rows),
    )
    (out / "kinetics_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print("CONTOUR KINETICS ANALYSIS COMPLETE.", flush=True)
    print("Verification:", ver["all_passed"], "max_J_err:", ver["max_tip_jacobian_fd_err_m_per_rad"],
          "max_C_err:", ver["max_coupling_fd_err"], flush=True)
    if pinch_3d["real_3d_glb_verified"]:
        p = pinch_3d["pairs"]["index_tip_vs_thumb_pad"]
        print(f"Real 3D pinch_index (index_tip vs thumb_pad): gap={p['gap_mm']} mm, opp={p['normal_opposition_deg']} deg, closes={pinch_3d['closes_in_real_3d']}", flush=True)
    for r in pinch_rows:
        print(f"  PINCH {r['scenario']:35}: pair={r['pinch_pair_max_N']:5.2f} N ({r['pair_bottleneck']}) | idx={r['index_max_N']:5.2f} N ({r['index_bottleneck']}) | th={r['thumb_max_N']:5.2f} N ({r['thumb_bottleneck']})", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config-dir", type=Path, required=True, help="Directory with profile.json, layout.json, poses.json")
    parser.add_argument("--glb-dir", type=Path, default=None, help="Optional directory containing contour_v42_pinch_index.glb")
    parser.add_argument("--out", type=Path, required=True, help="Output directory for CSV/JSON evidence")
    run(parser.parse_args())


if __name__ == "__main__":
    main()
