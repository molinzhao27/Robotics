"""Exact 20-axis Contour kinematics, J1506 world axes, Jacobians, and tendon/gear coupling.

All lengths in mm (converted to m for N*m <-> N statics), angles in degrees at API boundary
and radians internally. Zero hardcoded host paths.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
from math import cos, exp, radians, sin
from pathlib import Path
import numpy as np

FINGERS = ("index", "middle", "ring", "little")
DIGITS = (*FINGERS, "thumb")
SUFFIX = {d: ("spread", "mcp", "pip", "dip") for d in FINGERS} | {"thumb": ("opposition", "cmc", "mcp", "ip")}
JOINTS = tuple(f"{d}_{s}" for d in DIGITS for s in SUFFIX[d])
LINKS = ("palm", *JOINTS)
POSES_5 = ("neutral", "rest", "graceful", "fist", "pinch_index")

# Conservative lumped link masses (g) for gravity torque sensitivity only (from 399-part BOM envelope;
# excludes palm-mounted motors which do not ride moving phalanges; MCP/PIP J1506 motors = 26 g each
# ride spread/mcp links; thumb motors = 26 g each ride parent links).
MOTOR_MASS_G = 26.0
LINK_STRUCT_G = {
    "spread": 6.0, "mcp": 10.0, "pip": 6.0, "dip": 4.0,
    "opposition": 8.0, "cmc": 10.0, "ip": 5.0,
}


def _rot_t(offset=(0.0, 0.0, 0.0), axis=(1.0, 0.0, 0.0), angle_deg=0.0) -> np.ndarray:
    m = np.eye(4)
    a = radians(angle_deg)
    x, y, z = axis
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    m[:3, :3] += sin(a) * k + (1.0 - cos(a)) * (k @ k)
    m[:3, 3] = offset
    return m


@dataclass(frozen=True)
class Joint:
    name: str
    digit: str
    parent: str
    origin: np.ndarray
    axis: tuple[float, float, float]
    limits: tuple[float, float]


class ContourModel:
    """Self-contained Contour v4.2 kinematic + transmission coupling model."""

    def __init__(self, config_dir: Path):
        self.config_dir = Path(config_dir)
        self.profile = json.loads((self.config_dir / "profile.json").read_text())
        self.layout = json.loads((self.config_dir / "layout.json").read_text())
        self.poses_doc = json.loads((self.config_dir / "poses.json").read_text())
        self.joints = tuple(self._build_joints())
        self.by_name = {j.name: j for j in self.joints}
        self.drum_radius_mm = float(self.profile["drum_radius"])

    def _build_joints(self):
        p_loc, lims = self.profile["spread_pivot_local"], self.profile["limits"]
        for d in DIGITS:
            c = self.profile["digits"][d]
            a, b, _ = c["lengths"]
            if d == "thumb":
                org = [
                    _rot_t(c["opposition"], (0, 0, 1), c["yaw"]) @ _rot_t(axis=(0, 1, 0), angle_deg=c["tilt"]),
                    _rot_t(c["cmc_offset"]),
                    _rot_t((0, a, 0), (0, 1, 0), c["roll"]),
                    _rot_t((0, b, 0)),
                ]
                lim = [lims["thumb"][s] for s in SUFFIX[d]]
            else:
                x, y = c["side"] * p_loc["x"], p_loc["y"]
                org = [_rot_t((c["mcp"][0] + x, c["mcp"][1] + y, c["mcp"][2])),
                       _rot_t((-x, -y, 0)), _rot_t((0, a, 0)), _rot_t((0, b, 0))]
                lim = [lims["spread"][d], lims["mcp"][d], lims["pip"], lims["dip"]]
            parent = "palm"
            for i, s in enumerate(SUFFIX[d]):
                yield Joint(f"{d}_{s}", d, parent, org[i], (0.0, 0.0, -1.0) if i == 0 else (-1.0, 0.0, 0.0), tuple(lim[i]))
                parent = f"{d}_{s}"

    def lengths(self, digit: str) -> tuple[float, float, float]:
        return tuple(float(v) for v in self.profile["digits"][digit]["lengths"])

    def pose_dict(self, p=None) -> dict[str, float]:
        q = {n: 0.0 for n in JOINTS}
        if isinstance(p, str):
            p = self.poses_doc["poses"][p]
        for k, v in (p or {}).items():
            if k in DIGITS:
                q.update(zip((f"{k}_{s}" for s in SUFFIX[k]), map(float, v)))
            elif k in q:
                q[k] = float(v)
            else:
                raise KeyError(k)
        return q

    def q_vec(self, p=None) -> np.ndarray:
        q = self.pose_dict(p)
        return np.array([q[n] for n in JOINTS], dtype=float)

    def frames(self, p=None) -> dict[str, np.ndarray]:
        q = self.pose_dict(p)
        f = {"palm": np.eye(4)}
        for j in self.joints:
            f[j.name] = f[j.parent] @ j.origin @ _rot_t(axis=j.axis, angle_deg=q[j.name])
        return f

    def tips(self, p=None) -> dict[str, np.ndarray]:
        f = self.frames(p)
        return {d: (f[f"{d}_{SUFFIX[d][3]}"] @ np.array([0.0, self.lengths(d)[2], 0.0, 1.0]))[:3] for d in DIGITS}

    def motor_mount(self, joint_name: str) -> tuple[str, np.ndarray]:
        d, s = joint_name.split("_")
        x2y = _rot_t(axis=(0, 0, 1), angle_deg=90.0)
        if d == "thumb":
            j = self.by_name[joint_name]
            return j.parent, j.origin @ _rot_t(axis=(0, 1, 0), angle_deg=90.0 if s == "opposition" else 0.0)
        c = self.profile["digits"][d]
        p_loc = self.profile["spread_pivot_local"]
        if s == "mcp":
            return f"{d}_spread", _rot_t((-c["side"] * p_loc["x"], -p_loc["y"] - c["d_mcp"] - 9.55, 0.0)) @ x2y
        if s == "pip":
            return f"{d}_mcp", _rot_t((0.0, c["lengths"][0] - c["d_pip"] - 9.55, 0.0)) @ x2y
        return "palm", np.array(self.layout["motors"][joint_name]["T_palm_motor"], dtype=float)

    def motor_world_axes(self, p=None) -> list[dict]:
        """World-frame origin (mm) and output axis (+X of motor frame) for all 20 J1506 actuators."""
        f = self.frames(p)
        rows = []
        for j in self.joints:
            link, t_lm = self.motor_mount(j.name)
            t_wm = f[link] @ t_lm
            j_origin = (f[j.parent] @ j.origin)[:3, 3]
            j_axis = (f[j.parent] @ j.origin)[:3, :3] @ np.array(j.axis)
            rows.append(dict(
                joint=j.name,
                digit=j.digit,
                carrying_link=link,
                motor_origin_mm=t_wm[:3, 3].round(4).tolist(),
                motor_axis=t_wm[:3, 0].round(6).tolist(),
                joint_origin_mm=j_origin.round(4).tolist(),
                joint_axis=j_axis.round(6).tolist(),
                transmission=("direct" if j.digit == "thumb" else
                              "4bar_1to1" if j.name.endswith("_spread") else
                              "miter_bevel_1to1" if j.name.endswith(("_mcp", "_pip")) else
                              "capstan_tendon"),
            ))
        return rows

    def drum_angle_deg(self, digit: str, q_dict: dict[str, float]) -> float:
        r = self.profile["digits"][digit]["r_wire"]
        s = float(self.profile["digits"][digit]["side"])
        return (
            r[0] * q_dict[f"{digit}_mcp"]
            + r[1] * q_dict[f"{digit}_pip"]
            + r[2] * q_dict[f"{digit}_dip"]
            - s * 0.3 * np.degrees(sin(radians(q_dict[f"{digit}_spread"])))
        ) / self.drum_radius_mm

    def tip_jacobian_m(self, digit: str, p=None) -> np.ndarray:
        """Exact 3x20 translational tip Jacobian in m/rad (world frame)."""
        f = self.frames(p)
        p_tip = self.tips(p)[digit] * 1e-3
        jac = np.zeros((3, len(JOINTS)), dtype=float)
        # Collect ancestor joints of this digit's tip
        chain = [f"{digit}_{s}" for s in SUFFIX[digit]]
        for name in chain:
            idx = JOINTS.index(name)
            j = self.by_name[name]
            t_j = f[j.parent] @ j.origin
            o_j = t_j[:3, 3] * 1e-3
            a_j = t_j[:3, :3] @ np.array(j.axis, dtype=float)
            jac[:, idx] = np.cross(a_j, p_tip - o_j)
        return jac

    def coupling_matrix(self, p=None) -> np.ndarray:
        """Exact 20x20 transmission Jacobian C = d(q_motor)/d(q_joint).

        Virtual work: tau_q = C^T tau_m  =>  tau_m = C^{-T} tau_q.
        """
        q = self.pose_dict(p)
        c_mat = np.eye(len(JOINTS), dtype=float)
        rd = self.drum_radius_mm
        for d in FINGERS:
            r0, r1, r2 = self.profile["digits"][d]["r_wire"]
            side = float(self.profile["digits"][d]["side"])
            i_sp, i_mcp, i_pip, i_dip = (JOINTS.index(f"{d}_{s}") for s in SUFFIX[d])
            c_mat[i_dip, i_sp] = -side * 0.3 * cos(radians(q[f"{d}_spread"])) / rd
            c_mat[i_dip, i_mcp] = r0 / rd
            c_mat[i_dip, i_pip] = r1 / rd
            c_mat[i_dip, i_dip] = r2 / rd
        return c_mat

    def wrap_angle_rad(self, digit: str, p=None, *, lip_wrap_deg: float = 15.0) -> float:
        """Cumulative tendon wrap angle (rad) over rollers + dorsal lip for capstan loss bound."""
        q = self.pose_dict(p)
        total_deg = abs(q[f"{digit}_mcp"]) + abs(q[f"{digit}_pip"]) + abs(q[f"{digit}_dip"]) + lip_wrap_deg
        return radians(total_deg)

    def gravity_joint_torques(self, p=None, g_world=(0.0, 0.0, -9.81)) -> np.ndarray:
        """Approximate joint torques (N*m) required to hold lumped moving link + motor masses against gravity."""
        f = self.frames(p)
        g = np.asarray(g_world, dtype=float)
        # Build lumped (link, local_pos_mm, mass_kg) list
        lumps = []
        for j in self.joints:
            s = j.name.split("_")[1]
            # Structural link mass at mid-span along +Y
            if s == "spread" or s == "opposition":
                pos = np.array([0.0, 0.0, 0.0])
            else:
                idx = {"mcp": 0, "pip": 1, "dip": 2, "cmc": 0, "ip": 2}[s]
                if j.digit == "thumb":
                    idx = {"cmc": 0, "mcp": 1, "ip": 2}[s]
                pos = np.array([0.0, 0.5 * self.lengths(j.digit)[idx], 0.0])
            lumps.append((j.name, pos, LINK_STRUCT_G[s] * 1e-3))
            # Moving J1506 motors (skip palm-mounted spread/dip/thumb_opposition)
            m_link, t_lm = self.motor_mount(j.name)
            if m_link != "palm":
                lumps.append((m_link, t_lm[:3, 3], MOTOR_MASS_G * 1e-3))

        # Ancestor map
        ancestors = {"palm": []}
        for j in self.joints:
            ancestors[j.name] = ancestors[j.parent] + [j.name]

        tau_g = np.zeros(len(JOINTS), dtype=float)
        for link, pos_mm, mass_kg in lumps:
            p_w = (f[link] @ np.append(pos_mm, 1.0))[:3] * 1e-3
            f_grav = mass_kg * g
            for anc in ancestors[link]:
                idx = JOINTS.index(anc)
                j = self.by_name[anc]
                t_j = f[j.parent] @ j.origin
                o_j = t_j[:3, 3] * 1e-3
                a_j = t_j[:3, :3] @ np.array(j.axis, dtype=float)
                # Torque needed to oppose gravity = - (r x F_g) . a
                tau_g[idx] -= float(np.dot(np.cross(p_w - o_j, f_grav), a_j))
        return tau_g

    def required_motor_torques(
        self,
        digit: str,
        f_tip_world_N: np.ndarray,
        p=None,
        *,
        coupled: bool = True,
        mu_tendon: float = 0.0,
        eta_bevel: float = 1.0,
        pretension_N: float = 25.0,
        include_gravity: bool = False,
        g_world=(0.0, 0.0, -9.81),
    ) -> np.ndarray:
        """Motor torques (N*m, length 20) needed to exert f_tip_world_N at `digit` tip.

        `coupled=True` uses exact virtual-work C^{-T}; `coupled=False` zeroes DIP tendon
        assistance on MCP/PIP (upper bound when DIP motor is idle or slacked).
        Capstan friction (mu_tendon) reduces transmitted DIP tension by exp(-mu*theta) and adds
        preload drag 2*T0*r_drum*(1 - exp(-mu*theta)) opposing DIP motion.
        """
        j_tip = self.tip_jacobian_m(digit, p)
        tau_q = j_tip.T @ np.asarray(f_tip_world_N, dtype=float)
        if include_gravity:
            tau_q = tau_q + self.gravity_joint_torques(p, g_world)

        if coupled:
            c_mat = self.coupling_matrix(p)
            tau_m = np.linalg.solve(c_mat.T, tau_q)
        else:
            tau_m = tau_q.copy()
            for d in FINGERS:
                i_dip = JOINTS.index(f"{d}_dip")
                r2 = self.profile["digits"][d]["r_wire"][2]
                tau_m[i_dip] = tau_q[i_dip] * (self.drum_radius_mm / r2)

        # Apply transmission friction/efficiency losses (unmeasured bounds)
        for d in FINGERS:
            i_mcp = JOINTS.index(f"{d}_mcp")
            i_pip = JOINTS.index(f"{d}_pip")
            i_dip = JOINTS.index(f"{d}_dip")
            if eta_bevel < 1.0:
                tau_m[i_mcp] /= eta_bevel
                tau_m[i_pip] /= eta_bevel
            if mu_tendon > 0.0:
                eta_t = exp(-mu_tendon * self.wrap_angle_rad(d, p))
                drag = 2.0 * pretension_N * (self.drum_radius_mm * 1e-3) * (1.0 - eta_t)
                if abs(tau_m[i_dip]) > 1e-12:
                    tau_m[i_dip] = tau_m[i_dip] / eta_t + np.sign(tau_m[i_dip]) * drag
        return tau_m

    def verify_finite_differences(self, poses=POSES_5, eps_rad: float = 1e-5) -> dict:
        """Verify analytical J_tip and C(q) against central finite differences + sign/scale controls."""
        max_j_err = 0.0
        max_c_err = 0.0
        spread_signs = {}
        for pname in poses:
            q0 = self.pose_dict(pname)
            # 1. Tip Jacobian FD check
            for d in DIGITS:
                j_ana = self.tip_jacobian_m(d, q0)
                j_fd = np.zeros_like(j_ana)
                for idx, jname in enumerate(JOINTS):
                    qp, qm = dict(q0), dict(q0)
                    qp[jname] += np.degrees(eps_rad)
                    qm[jname] -= np.degrees(eps_rad)
                    j_fd[:, idx] = (self.tips(qp)[d] - self.tips(qm)[d]) * 1e-3 / (2.0 * eps_rad)
                max_j_err = max(max_j_err, float(np.max(np.abs(j_ana - j_fd))))
            # 2. Coupling Jacobian FD check
            c_ana = self.coupling_matrix(q0)
            for d in FINGERS:
                i_dip = JOINTS.index(f"{d}_dip")
                for jname in (f"{d}_spread", f"{d}_mcp", f"{d}_pip", f"{d}_dip"):
                    idx = JOINTS.index(jname)
                    qp, qm = dict(q0), dict(q0)
                    qp[jname] += np.degrees(eps_rad)
                    qm[jname] -= np.degrees(eps_rad)
                    fd = (self.drum_angle_deg(d, qp) - self.drum_angle_deg(d, qm)) / (2.0 * np.degrees(eps_rad))
                    max_c_err = max(max_c_err, abs(float(c_ana[i_dip, idx] - fd)))
                if pname == "neutral":
                    spread_signs[d] = round(float(c_ana[i_dip, JOINTS.index(f"{d}_spread")]), 6)

        # 3. Sign & scale controls at rest
        f_test = np.array([0.0, 0.0, -5.0])
        t_pos = self.required_motor_torques("index", f_test, "rest")
        t_neg = self.required_motor_torques("index", -f_test, "rest")
        t_2x = self.required_motor_torques("index", 2.0 * f_test, "rest")
        t_zero = self.required_motor_torques("index", np.zeros(3), "rest")
        sign_err = float(np.max(np.abs(t_pos + t_neg)))
        scale_err = float(np.max(np.abs(t_2x - 2.0 * t_pos)))
        zero_err = float(np.max(np.abs(t_zero)))
        # Mirrored spread sign check: IMR side=-1 => +0.3/9.5 > 0; little side=+1 => -0.3/9.5 < 0
        mirror_ok = (spread_signs["index"] > 0 and spread_signs["middle"] > 0
                     and spread_signs["ring"] > 0 and spread_signs["little"] < 0)
        return dict(
            max_tip_jacobian_fd_err_m_per_rad=max_j_err,
            max_coupling_fd_err=max_c_err,
            sign_reversal_max_err_Nm=sign_err,
            scale_2x_max_err_Nm=scale_err,
            zero_load_max_err_Nm=zero_err,
            neutral_spread_coupling=spread_signs,
            mirrored_spread_sign_ok=mirror_ok,
            all_passed=bool(max_j_err < 1e-7 and max_c_err < 1e-9 and sign_err < 1e-12
                            and scale_err < 1e-12 and zero_err < 1e-12 and mirror_ok),
        )
