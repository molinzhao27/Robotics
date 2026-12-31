"""Independent coupled normal + tangential + gravity Jacobian static payload calculator (`payload245`).

Uses ONLY `slim.profile` FK, `config/actuator-evidence.json`, `slim/simulation/assumptions.json`,
and `final-work226` `manifest.json` pad center metadata (no MuJoCo solves, no STL meshes, <200 MiB RAM).

Static equilibrium at each pad contact `p_pad` (on `plate_index_dip_cup` and `thumb_ip_pad`):
  - Normal squeeze force `F_n` along pad normal `n_hat`, paired with tangential payload shear
    `F_t = mu * F_n` along the unit gravity projection `t_hat` in the contact tangent plane.
  - Exact joint torque requirement on joint `j` (axis `a_j`, origin `p_j`):
        tau_j(F_n) = tau_grav_j(g_hat) + F_n * (J_n_j + mu * J_t_j(t_hat))
    where:
        J_n_j = a_j . ((p_pad - p_j) x (-n_hat))   [m]
        J_t_j = a_j . ((p_pad - p_j) x (+t_hat))   [m]
  - Exact coupled limit solves `|tau_j(F_n)| <= tau_lim` across all joints of index and thumb,
    compared side-by-side against the normal-only upper estimate (`J_t_j = 0`).
  - Ideal static two-pad friction mass estimate:
        m_ideal_g = (2 * mu * F_n) / (g * SF) * 1000
    Explicitly marked as an IDEAL ESTIMATE; real-world grasp capacity is typically substantially lower.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

import numpy as np

from slim.simulation import rig as rigs

G_STD = 9.80665  # m/s^2
MM_TO_M = 1e-3
PAD_SCREEN_OTHER_N = 5.0

# Loaded grasp poses from verified 416-part trials (distinct from unloaded nominal `pinch_index`)
BALL232_SPHERE_32G_POSE_DEG: dict[str, float] = {
    "index_spread": -4.464, "index_mcp": 57.709, "index_pip": 34.711, "index_dip": 9.677,
    "middle_spread": -4.503, "middle_mcp": 54.164, "middle_pip": 52.254, "middle_dip": 1.964,
    "ring_spread": -1.460, "ring_mcp": 5.102, "ring_pip": 5.976, "ring_dip": 7.772,
    "little_spread": 0.032, "little_mcp": 6.567, "little_pip": 16.273, "little_dip": 0.0,
    "thumb_opposition": 18.498, "thumb_cmc": 54.228, "thumb_mcp": 50.487, "thumb_ip": 4.248,
}

# Verified local pad centroids in neutral body frame (from final-work226 manifest.json)
DEFAULT_PAD_LOCAL_MM: dict[str, tuple[str, np.ndarray]] = {
    "index": ("plate_index_dip_cup", np.array([-0.357, 17.334, -1.203])),
    "thumb": ("thumb_ip_pad", np.array([3.873, 18.387, -2.078])),
}


@dataclass(frozen=True)
class TorqueTier:
    name: str
    torque_Nm: float
    continuous_holding_allowed: bool
    is_measured_hardware_limit: bool
    basis: str


def static_friction_mass_g(
    pad_force_N: float,
    mu: float,
    *,
    safety_factor: float = 1.0,
    n_opposing_pads: int = 2,
    g_m_s2: float = G_STD,
) -> float:
    """Ideal static two-pad friction mass estimate in grams: (2 * mu * F_n) / (g * SF) * 1000."""
    if pad_force_N <= 0.0 or mu <= 0.0 or safety_factor <= 0.0:
        return 0.0
    return round(((float(n_opposing_pads) * float(mu) * float(pad_force_N)) / (float(g_m_s2) * float(safety_factor))) * 1000.0, 1)


def _load_pad_locals(rig: rigs.Rig, manifest_path: Path | None) -> dict[str, dict[str, Any]]:
    """Read actual elastomer pad contact surface labels & neutral-frame centroids from manifest.json."""
    out: dict[str, dict[str, Any]] = {}
    if manifest_path is not None and manifest_path.exists():
        m = json.loads(manifest_path.read_text(encoding="utf-8"))
        parts = {p["name"]: p for p in m["parts"]}
        fn = rig.sk.frames()
        for digit, pname in (("index", "plate_index_dip_cup"), ("thumb", "thumb_ip_pad")):
            p = parts[pname]
            T0 = fn[p["body"]]
            c_loc = np.linalg.solve(T0[:3, :3], np.asarray(p["center_mm"], dtype=float) - T0[:3, 3])
            out[digit] = dict(
                part_name=pname,
                body=p["body"],
                material=p.get("material", ""),
                local_center_mm=[round(float(x), 3) for x in c_loc],
                source="final-work226/manifest.json",
            )
        return out

    for digit, (pname, c_loc) in DEFAULT_PAD_LOCAL_MM.items():
        out[digit] = dict(
            part_name=pname,
            body=("index_dip" if digit == "index" else "thumb_ip"),
            material="Shore A 40 elastomer",
            local_center_mm=[round(float(x), 3) for x in c_loc],
            source="default_option_c_pad_center",
        )
    return out


def _body_masses_kg(rig: rigs.Rig, assumptions: dict[str, Any], actuator: dict[str, Any]) -> dict[str, float]:
    stage_g = assumptions["fallback_structure"]["moving_g_by_stage"]
    drive_g = float(actuator["mass_g"])
    masses: dict[str, float] = {}
    by_digit: dict[str, list[Any]] = {}
    for j in rig.joints:
        by_digit.setdefault(j.digit, []).append(j)
    for jlist in by_digit.values():
        for idx, j in enumerate(jlist):
            m_g = float(stage_g[min(idx, len(stage_g) - 1)]) + (drive_g if idx < len(jlist) - 1 else 0.0)
            masses[j.child] = m_g / 1000.0
    return masses


def solve_coupled_two_pad_limit(
    joint_rows: list[dict[str, float]],
    tau_lim_Nm: float,
    mu: float,
) -> dict[str, Any]:
    """Solve max F_n >= 0 satisfying |tau_grav + F_n * (J_n + mu * J_t)| <= tau_lim for every joint.

    Also returns the normal-only upper estimate (setting J_t = 0) for direct comparison.
    """
    f_coupled = float("inf")
    lim_coupled_joint = ""
    f_normal_only = float("inf")
    lim_normal_joint = ""

    def _max_fn_for_linear(tg: float, coeff: float) -> float:
        if abs(tg) >= tau_lim_Nm:
            return 0.0
        if abs(coeff) < 1e-9:
            return float("inf")
        # Solve -tau_lim <= tg + coeff * F_n <= +tau_lim for F_n >= 0
        if coeff > 0.0:
            return max(0.0, (tau_lim_Nm - tg) / coeff)
        return max(0.0, (-tau_lim_Nm - tg) / coeff)

    for jr in joint_rows:
        tg = float(jr["tau_grav_Nm"])
        jn = float(jr["J_n_m"])
        jt = float(jr["J_t_m"])

        fc = _max_fn_for_linear(tg, jn + float(mu) * jt)
        if fc < f_coupled:
            f_coupled = fc
            lim_coupled_joint = str(jr["joint"])

        fn_only = _max_fn_for_linear(tg, jn)
        if fn_only < f_normal_only:
            f_normal_only = fn_only
            lim_normal_joint = str(jr["joint"])

    return dict(
        f_coupled_max_N=round(f_coupled, 2),
        limiting_coupled_joint=lim_coupled_joint,
        f_normal_only_upper_N=round(f_normal_only, 2),
        limiting_normal_only_joint=lim_normal_joint,
    )


def _digit_jacobian_rows(
    rig: rigs.Rig,
    pose_deg: dict[str, float],
    digit: str,
    pad_local_mm: np.ndarray,
    n_hat_palm: np.ndarray,
    g_hat_palm: np.ndarray,
    body_masses_kg: dict[str, float],
) -> tuple[np.ndarray, list[dict[str, Any]]]:
    """Compute signed J_n (normal), J_t (tangential gravity-aligned), and exact gravity torque per joint."""
    frames = rig.sk.frames(rig.sk.pose(pose_deg))
    d_joints = [j for j in rig.joints if j.digit == digit]
    tip_j = d_joints[-1]
    T_tip = frames[tip_j.child]
    p_pad_mm = T_tip[:3, :3] @ pad_local_mm + T_tip[:3, 3]

    n_hat = n_hat_palm / np.linalg.norm(n_hat_palm)
    g_hat = g_hat_palm / np.linalg.norm(g_hat_palm)
    # Unit tangential direction in the contact plane aligned with gravity (payload weight shear on digit)
    g_tang = g_hat - np.dot(g_hat, n_hat) * n_hat
    t_norm = float(np.linalg.norm(g_tang))
    t_hat = (g_tang / t_norm) if t_norm > 1e-6 else np.zeros(3)

    # Link COMs in palm frame
    body_com_mm: dict[str, np.ndarray] = {}
    for j in d_joints:
        T_c = frames[j.child]
        body_com_mm[j.child] = T_c[:3, :3] @ (0.5 * rig.endpoint(j)) + T_c[:3, 3]

    rows = []
    for idx, j in enumerate(d_joints):
        T_c = frames[j.child]
        p_j_mm = T_c[:3, 3]
        a_j = T_c[:3, :3] @ np.asarray(j.axis, dtype=float)
        a_j = a_j / np.linalg.norm(a_j)

        r_pad_m = (p_pad_mm - p_j_mm) * MM_TO_M
        # Reaction on finger from object: -F_n * n_hat + F_t * t_hat; actuator must oppose it:
        # tau_act = a_j . (r_pad x (F_n * n_hat - F_t * t_hat)) - tau_grav_ext
        # Using sign convention tau_req = tau_grav_hold + F_n * (J_n + mu * J_t):
        J_n_m = float(np.dot(a_j, np.cross(r_pad_m, n_hat)))
        J_t_m = float(np.dot(a_j, np.cross(r_pad_m, -t_hat)))

        tau_grav_Nm = 0.0
        for sub_j in d_joints[idx:]:
            m_kg = body_masses_kg.get(sub_j.child, 0.0)
            r_com_m = (body_com_mm[sub_j.child] - p_j_mm) * MM_TO_M
            # Actuator torque to hold link weight m*g*g_hat: -a_j . (r_com x (m*g*g_hat))
            tau_grav_Nm += -float(np.dot(a_j, np.cross(r_com_m, m_kg * G_STD * g_hat)))

        rows.append(dict(
            joint=j.name,
            angle_deg=round(float(pose_deg[j.name]), 2),
            J_n_mm=round(J_n_m * 1000.0, 2),
            J_t_mm=round(J_t_m * 1000.0, 2),
            J_n_m=J_n_m,
            J_t_m=J_t_m,
            tau_grav_Nm=round(tau_grav_Nm, 5),
        ))
    return p_pad_mm, rows


def _evaluate_pose_with_orientations(
    rig: rigs.Rig,
    pose_name: str,
    pose_status: str,
    pose_deg: dict[str, float],
    pad_info: dict[str, dict[str, Any]],
    tiers: list[TorqueTier],
    body_masses_kg: dict[str, float],
) -> dict[str, Any]:
    frames = rig.sk.frames(rig.sk.pose(pose_deg))
    c_idx = np.asarray(pad_info["index"]["local_center_mm"], dtype=float)
    c_thm = np.asarray(pad_info["thumb"]["local_center_mm"], dtype=float)

    p_idx = frames["index_dip"][:3, :3] @ c_idx + frames["index_dip"][:3, 3]
    p_thm = frames["thumb_ip"][:3, :3] @ c_thm + frames["thumb_ip"][:3, 3]
    vec = p_thm - p_idx
    sep_mm = float(np.linalg.norm(vec))
    u = vec / sep_mm
    # Pad normal pushed BY each digit onto the object: index pushes +u, thumb pushes -u
    n_idx = u
    n_thm = -u

    # Check alignment with each digit's local palmar -Z normal
    idx_palmar_dot = float(np.dot(n_idx, frames["index_dip"][:3, :3] @ np.array([0.0, 0.0, -1.0])))
    thm_palmar_dot = float(np.dot(n_thm, frames["thumb_ip"][:3, :3] @ np.array([0.0, 0.0, -1.0])))

    # Construct orthogonal basis (e1, e2) in the contact tangent plane (pure vertical friction pinch: g perp n)
    ref = np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(u, ref)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(u, e1)
    e2 /= np.linalg.norm(e2)

    orientations = [
        ("across_neg_X", np.array([-1.0, 0.0, 0.0])),
        ("palm_down_neg_Z", np.array([0.0, 0.0, -1.0])),
        ("fingers_down_pos_Y", np.array([0.0, 1.0, 0.0])),
        ("pure_tangential_e1", e1),
        ("pure_tangential_neg_e1", -e1),
        ("pure_tangential_e2", e2),
        ("pure_tangential_neg_e2", -e2),
    ]

    orient_results: dict[str, Any] = {}
    for oname, g_vec in orientations:
        _, idx_rows = _digit_jacobian_rows(rig, pose_deg, "index", c_idx, n_idx, g_vec, body_masses_kg)
        _, thm_rows = _digit_jacobian_rows(rig, pose_deg, "thumb", c_thm, n_thm, g_vec, body_masses_kg)
        all_rows = idx_rows + thm_rows

        tier_out = {}
        for tier in tiers:
            mu_out = {}
            for mu in (0.25, 0.50):
                sol = solve_coupled_two_pad_limit(all_rows, tier.torque_Nm, mu)
                fc = sol["f_coupled_max_N"]
                fn = sol["f_normal_only_upper_N"]
                fc_pad5 = min(fc, PAD_SCREEN_OTHER_N)
                mu_out[f"mu_{mu:.2f}"] = dict(
                    limiting_coupled_joint=sol["limiting_coupled_joint"],
                    f_coupled_N=fc,
                    f_normal_only_upper_N=fn,
                    f_coupled_pad5_capped_N=round(fc_pad5, 2),
                    ideal_mass_g_coupled_sf1p0=static_friction_mass_g(fc, mu, safety_factor=1.0),
                    ideal_mass_g_coupled_sf1p5=static_friction_mass_g(fc, mu, safety_factor=1.5),
                    ideal_mass_g_normal_only_sf1p0=static_friction_mass_g(fn, mu, safety_factor=1.0),
                    ideal_mass_g_pad5_capped_sf1p5=static_friction_mass_g(fc_pad5, mu, safety_factor=1.5),
                )
            tier_out[tier.name] = mu_out

        orient_results[oname] = dict(
            g_hat_palm=[round(float(x), 3) for x in (g_vec / np.linalg.norm(g_vec))],
            index_joints=[{k: v for k, v in r.items() if k not in ("J_n_m", "J_t_m")} for r in idx_rows],
            thumb_joints=[{k: v for k, v in r.items() if k not in ("J_n_m", "J_t_m")} for r in thm_rows],
            tiers=tier_out,
        )

    # Summarize wrist-orientation sensitivity envelope across all tested orientations
    envelope = {}
    for tier in tiers:
        env_t = {}
        for mu_k in ("mu_0.25", "mu_0.50"):
            vals = [(oname, orient_results[oname]["tiers"][tier.name][mu_k]) for oname, _ in orientations]
            worst_o, worst_v = min(vals, key=lambda kv: kv[1]["f_coupled_N"])
            best_o, best_v = max(vals, key=lambda kv: kv[1]["f_coupled_N"])
            env_t[mu_k] = dict(
                worst_orientation=worst_o,
                worst_limiting_joint=worst_v["limiting_coupled_joint"],
                worst_f_coupled_N=worst_v["f_coupled_N"],
                worst_ideal_mass_g_sf1p5=worst_v["ideal_mass_g_coupled_sf1p5"],
                worst_ideal_mass_g_sf1p0=worst_v["ideal_mass_g_coupled_sf1p0"],
                worst_pad5_mass_g_sf1p5=worst_v["ideal_mass_g_pad5_capped_sf1p5"],
                best_orientation=best_o,
                best_f_coupled_N=best_v["f_coupled_N"],
                best_ideal_mass_g_sf1p5=best_v["ideal_mass_g_coupled_sf1p5"],
                normal_only_upper_f_N=worst_v["f_normal_only_upper_N"],
                normal_only_upper_mass_g_sf1p0=worst_v["ideal_mass_g_normal_only_sf1p0"],
            )
        envelope[tier.name] = env_t

    return dict(
        pose=pose_name,
        pose_status=pose_status,
        pad_contact_surfaces=dict(
            index=pad_info["index"]["part_name"],
            thumb=pad_info["thumb"]["part_name"],
            index_material=pad_info["index"]["material"],
            thumb_material=pad_info["thumb"]["material"],
        ),
        pad_center_separation_mm=round(sep_mm, 2),
        pad_normal_idx_to_thm_palm=[round(float(x), 3) for x in u],
        palmar_alignment_dot=dict(index=round(idx_palmar_dot, 3), thumb=round(thm_palmar_dot, 3)),
        orientation_sensitivity_envelope=envelope,
        orientations=orient_results,
    )


def compute_payload245_report(hand20_root: Path, manifest_path: Path | None = None) -> dict[str, Any]:
    actuator = json.loads((hand20_root / "config/actuator-evidence.json").read_text(encoding="utf-8"))
    assumptions = json.loads((hand20_root / "slim/simulation/assumptions.json").read_text(encoding="utf-8"))
    rig = rigs.load("slim")
    pad_info = _load_pad_locals(rig, manifest_path)
    body_masses = _body_masses_kg(rig, assumptions, actuator)

    tiers = [
        TorqueTier(
            name="modeled_sim_cap_0p21Nm",
            torque_Nm=float(assumptions["output_servo"]["torque_cap_Nm"]),
            continuous_holding_allowed=True,
            is_measured_hardware_limit=False,
            basis="Modeled simulation cap (slim/simulation/assumptions.json); NOT a measured continuous hardware rating.",
        ),
        TorqueTier(
            name="j1506_published_rated_0p35Nm",
            torque_Nm=float(actuator["rated_torque_Nm"]),
            continuous_holding_allowed=True,
            is_measured_hardware_limit=False,
            basis="Mosrac J1506 published rated torque (24 V, 1.5 A, 150 rpm); enclosed thermal duty unverified on hardware.",
        ),
        TorqueTier(
            name="j1506_published_peak_0p90Nm_NEVER_HOLD",
            torque_Nm=float(actuator["max_torque_Nm"]),
            continuous_holding_allowed=False,
            is_measured_hardware_limit=False,
            basis="Mosrac J1506 published max/peak torque — TRANSIENT PEAK ONLY, NEVER FOR CONTINUOUS HOLDING (independent of 200 rpm max speed).",
        ),
    ]

    poses = {
        "pinch_index_nominal_unloaded": _evaluate_pose_with_orientations(
            rig,
            "pinch_index",
            "Nominal unloaded named pose (slim.profile.POSES['pinch_index']; pre-contact geometry only, NOT a loaded grasp)",
            dict(rig.sk.POSES["pinch_index"]),
            pad_info,
            tiers,
            body_masses,
        ),
        "ball232_loaded_sphere_32g": _evaluate_pose_with_orientations(
            rig,
            "ball232_eq_sqA",
            "Loaded grasp pose from verified 416-part ball232 sphere trial (40 mm, 32 g; two-pad thumb-index slice)",
            BALL232_SPHERE_32G_POSE_DEG,
            pad_info,
            tiers,
            body_masses,
        ),
    }

    return dict(
        schema="hand20.payload245.coupled_static_supplement.v0.1",
        estimate_disclaimer=(
            "All static mass numbers are IDEAL FRICTION ESTIMATES from coupled normal+tangential+gravity "
            "Jacobian equilibrium. Real-world grasp capacity is typically substantially lower due to "
            "pad shear/peel/roll, off-center COM overturning moment, dynamic lift acceleration, uneven "
            "load sharing, backlash/compliance, and unverified enclosed thermal derating."
        ),
        actuator=dict(
            candidate=actuator["candidate"],
            manufacturer="Mosrac",
            voltage_V=actuator["voltage_V"],
            ratio=actuator["ratio"],
            bus=actuator["bus"],
            rated_torque_Nm=actuator["rated_torque_Nm"],
            rated_speed_rpm=actuator["rated_speed_rpm"],
            rated_current_A=actuator["rated_current_A"],
            max_peak_torque_Nm=actuator["max_torque_Nm"],
            max_speed_rpm=actuator["max_speed_rpm"],
            peak_and_max_speed_independent=True,
            max_peak_holding_allowed=False,
            modeled_sim_cap_Nm=assumptions["output_servo"]["torque_cap_Nm"],
            modeled_sim_cap_is_measured_continuous=False,
            official_product_url=actuator["sources"]["product"],
            official_urls=dict(
                en_product=actuator["sources"]["product"],
                en_drawing_pdf=actuator["sources"]["drawing"],
                en_catalogue_pdf=actuator["sources"]["catalogue"],
                cn_product=actuator["sources"]["cn"],
            ),
        ),
        pad_locations_verified=pad_info,
        poses=poses,
        verified_simulation_evidence_separate=[
            dict(
                study="cyl236",
                object="40x72 mm cylinder, 95 g (10 deg tilt, 5-finger bare-palm wrap)",
                assembly="Verified 416-part final-work226 (manifest 479a0e51, wire d2f6a8dfe4da8a88)",
                result="19/19 safe-retained (1 nominal + 2 check2 + 16 holdout16), 0 saturations, controls PASS",
                max_peak_torque_Nm=0.1468,
                contact_note="Structural finger wrap (nominal_pad_only_clean=False); NOT a pure two-pad friction lift.",
            ),
            dict(
                study="ball232",
                object="40 mm sphere, 32 g (18 deg tilt, 95 mm stand, mu=0.25)",
                assembly="Verified 416-part final-work226",
                result="30/32 wide +-2.2 mm, 32/32 BLIND32, 24/24 +-1.2 mm, 0 safety fails, 64/64 2N/5N pad screen PASS",
                peak_torque_Nm="0.1625 nominal / 0.1782 max",
                contact_note="100% soft-elastomer pad impulse (3-digit: index, middle, thumb).",
            ),
            dict(
                study="grip225_real230",
                object="10x24x90 mm standing block, 32 g (flat table, mu=0.25)",
                assembly="Verified 416-part final-work226",
                result="17/17 clean (nominal + 16/16 blind), 0 safety fails",
                peak_torque_Nm="0.1300 nominal / 0.1309 max",
                contact_note="2-pad precision pinch (plate_index_dip_cup + thumb_ip_pad).",
            ),
        ],
    )


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--hand20", type=Path, required=True, help="Read-only hand20 repo root")
    p.add_argument("--manifest", type=Path, default=None, help="Optional final-work226 manifest.json for pad centroids")
    p.add_argument("--out", type=Path, required=True, help="Output JSON path")
    args = p.parse_args()

    rep = compute_payload245_report(args.hand20, args.manifest)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(rep, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {args.out.name} ({len(rep['poses'])} poses, {len(rep['verified_simulation_evidence_separate'])} studies)")


if __name__ == "__main__":
    main()
