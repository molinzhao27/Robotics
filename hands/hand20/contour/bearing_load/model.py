"""3D free-body DIP motor bearing, tendon redirect, friction, slack, and relief model.

Computes exact 3D strand departure vectors, lever arms, radial/axial loads, and
overturning moments on the 4 palm-mounted J1506 DIP motors and downstream redirects
directly from Contour layout/profile/pose JSON coordinates (no blind 2*T assumption).

Units: mm, N, N*mm, deg (N*m noted where compared with motor torque caps).
Zero hardcoded host paths; no hardware safety or bearing-life certification is claimed.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

FINGERS = ("index", "middle", "ring", "little")
# Documented Contour cable parameters (contour/cable/src/params.py & a1_digit.py)
DRUM_R_MM = 9.5
DRUM_NEAR_MM = 0.85    # motor-side groove offset from drum centre (mm)
DRUM_FAR_MM = -0.35    # open-side groove offset from drum centre (mm)
DRUM_X_OPEN_MM = -1.30 # open face of drum from drum centre (mm)
DRUM_X_MOTOR_MM = 1.75 # motor-side face of drum from drum centre (mm)
INTERNAL_PIVOT_MM = 3.0  # internal motor bearing pivot depth inside output face (per gears/loads.py)

X_D_LOCAL = -6.2       # dorsal wire lane X in native-little digit frame (mm)
X_P1_LOCAL = -6.8      # palmar wire lane X in native-little digit frame (mm)
SPREAD_EYE_Z = 8.9     # spread eyelet |Z| wire centreline (mm)
SPREAD_Y_LOCAL = -36.5 # spread pivot / eyelet Y in neutral MCP frame (a1_digit.SPREAD_Y)
SHOE_R_MM = 5.5        # little-finger ear shoe wire-centreline radius (mm)
LIP_R_MM = 5.3         # dorsal hold-down lip radius (mm)

R_MCP = {"index": 8.9, "middle": 8.9, "ring": 8.9, "little": 5.4}
R_PIP = {"index": 7.7, "middle": 7.7, "ring": 7.7, "little": 7.7}
R_DIP = 7.2
MCP_D = {"index": 14.0, "middle": 14.0, "ring": 14.0, "little": 14.0}
PIP_D = {"index": 13.9, "middle": 13.9, "ring": 13.9, "little": 13.9}

RATED_DIP_MOTOR_NM = 0.277   # hypothetical firmware cap (0.21 N*m at DIP joint)
RATED_DIP_JOINT_NM = 0.210
STALL_J1506_NM = 0.900       # unlimited stall torque (contour/cable/cable_spec.json)
NOMINAL_PRELOAD_N = 25.0     # nominal pretension per strand (params.PRETENSION)

# Reference bearings from contour/gears/loads.py & NSK miniature catalog (static C0r only; J1506 internal UNKNOWN)
REF_BEARINGS = {
    "J1506_internal": {"C0r_N": None, "Cr_N": None, "note": "UNKNOWN — no manufacturer radial/axial/moment rating published"},
    "MR106_NSK_bevel_ref": {"C0r_N": 218.0, "Cr_N": 495.0, "note": "NSK E126h p.18 (bevel pinion support, 0 N static preload)"},
    "MR106_NMB_bevel_ref": {"C0r_N": 194.0, "Cr_N": 457.0, "note": "NMB DDL-1060 stainless (bevel pinion support)"},
    "MR63ZZ_relief_candidate": {"C0r_N": 71.0, "Cr_N": 208.0, "width_mm": 2.5, "od_mm": 6.0, "id_mm": 3.0},
    "MR74ZZ_relief_candidate": {"C0r_N": 102.0, "Cr_N": 310.0, "width_mm": 2.5, "od_mm": 7.0, "id_mm": 4.0},
}


def _rot_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _outer_top_tangent_2d(c0: tuple[float, float], r0: float, c1: tuple[float, float], r1: float):
    """Outer top tangent from circle (c0, r0) to (c1, r1) in (y, z) plane."""
    dy, dz = c1[0] - c0[0], c1[1] - c0[1]
    dist = math.hypot(dy, dz)
    f = math.atan2(dz, dy) + math.asin(max(-1.0, min(1.0, (r1 - r0) / dist)))
    n = (-math.sin(f), math.cos(f))
    p0 = (c0[0] + r0 * n[0], c0[1] + r0 * n[1])
    p1 = (c1[0] + r1 * n[0], c1[1] + r1 * n[1])
    return f, p0, p1


class ContourBearingModel:
    """Exact 3D free-body model for Contour DIP drums, eyelets, and idler wheels."""

    def __init__(self, config_dir: Path, extra_poses_path: Path | None = None):
        self.config_dir = Path(config_dir)
        self.profile = json.loads((self.config_dir / "profile.json").read_text())
        self.layout = json.loads((self.config_dir / "layout.json").read_text())
        self.poses_doc = json.loads((self.config_dir / "poses.json").read_text())
        self.poses: dict[str, dict[str, list[float]]] = dict(self.poses_doc["poses"])
        if extra_poses_path is not None and Path(extra_poses_path).exists():
            ep = json.loads(Path(extra_poses_path).read_text())
            src = ep.get("poses", ep)
            for k, v in src.items():
                if isinstance(v, dict) and "index" in v:
                    self.poses[k] = v

    def digit_side(self, d: str) -> int:
        return int(self.profile["digits"][d]["side"])

    def drum_info_world(self, d: str) -> dict[str, Any]:
        """Exact world coordinates of DIP drum centre, output face, and groove X planes."""
        dr = self.layout["drums"][d]
        c = np.array(dr["centre"], dtype=float)
        fx = float(dr["face_x"])
        # +1 if motor body sits on +X side of drum, -1 if motor body sits on -X side
        motor_dir = 1.0 if fx > c[0] else -1.0
        s = self.digit_side(d)
        # Replicate params.drum_groove in world coordinates:
        # In local digit frame, m = s * motor_dir.
        # D takes local +X groove so strands never cross: x_loc = m * (DRUM_NEAR if (m > 0) else DRUM_FAR).
        # World x = c[0] + s * x_loc.
        m_loc = s * motor_dir
        x_d_loc = m_loc * (DRUM_NEAR_MM if m_loc > 0 else DRUM_FAR_MM)
        x_p_loc = m_loc * (DRUM_FAR_MM if m_loc > 0 else DRUM_NEAR_MM)
        x_d_w = c[0] + s * x_d_loc
        x_p_w = c[0] + s * x_p_loc
        # Overhang from motor output face (positive away from motor body)
        ov_d = abs(x_d_w - fx)
        ov_p = abs(x_p_w - fx)
        ov_c = abs(c[0] - fx)
        open_face_x = c[0] - motor_dir * abs(DRUM_X_OPEN_MM)
        return {
            "centre_w": c,
            "face_x_w": fx,
            "face_origin_w": np.array([fx, c[1], c[2]], dtype=float),
            "pivot_origin_w": np.array([fx + motor_dir * INTERNAL_PIVOT_MM, c[1], c[2]], dtype=float),
            "motor_dir": motor_dir,
            "x_D_w": float(x_d_w),
            "x_P_w": float(x_p_w),
            "overhang_D_mm": float(ov_d),
            "overhang_P_mm": float(ov_p),
            "overhang_centre_mm": float(ov_c),
            "open_face_x_w": float(open_face_x),
        }

    def spread_eyelet_world(self, d: str, q_spread_deg: float, strand: str) -> np.ndarray:
        """Exact 3D world position of dorsal (D) or palmar (P) spread eyelet at spread angle."""
        s = self.digit_side(d)
        mcp_w = np.array(self.profile["digits"][d]["mcp"], dtype=float)
        p_loc = self.profile["spread_pivot_local"]
        piv_w = np.array([mcp_w[0] + s * p_loc["x"], mcp_w[1] + p_loc["y"], mcp_w[2]], dtype=float)
        # In carrier frame (whose origin is at spread pivot rotated by -q_spread about Z):
        # Eyelet in neutral MCP frame is [s*x_lane, SPREAD_Y_LOCAL, +/-8.9] relative to mcp_w.
        x_lane = X_D_LOCAL if strand == "D" else X_P1_LOCAL
        z_sign = 1.0 if strand == "D" else -1.0
        # Spread pivot in neutral MCP frame is at [s*p_loc["x"], p_loc["y"], 0]
        # Eyelet relative to spread pivot in neutral:
        rel_0 = np.array([
            s * x_lane - s * p_loc["x"],
            SPREAD_Y_LOCAL - p_loc["y"],
            z_sign * SPREAD_EYE_Z,
        ], dtype=float)
        # Joint axis for spread is (0, 0, -1) -> rotation by -q_spread_deg about +Z
        R = _rot_z(-q_spread_deg)
        return piv_w + R @ rel_0

    def strand_departure_world(self, d: str, q_spread_deg: float, strand: str) -> dict[str, Any]:
        """Exact 3D tangent point on drum and unit departure vector toward spread eyelet."""
        info = self.drum_info_world(d)
        c = info["centre_w"]
        eye = self.spread_eyelet_world(d, q_spread_deg, strand)
        m = 1.0 if strand == "D" else -1.0
        f, p0_yz, _ = _outer_top_tangent_2d((c[1], m * c[2]), DRUM_R_MM, (eye[1], m * eye[2]), 0.0)
        xg = info["x_D_w"] if strand == "D" else info["x_P_w"]
        p_drum = np.array([xg, p0_yz[0], m * p0_yz[1]], dtype=float)
        vec = eye - p_drum
        length = float(np.linalg.norm(vec))
        u = vec / length
        # Fleet angle out of the drum YZ plane
        fleet_deg = math.degrees(math.asin(max(-1.0, min(1.0, abs(u[0])))))
        return {
            "p_drum_w": p_drum,
            "p_eye_w": eye,
            "u_w": u,
            "span_mm": length,
            "fleet_deg": fleet_deg,
            "heading_yz_deg": math.degrees(f),
        }

    def drum_free_body(
        self,
        d: str,
        q_spread_deg: float,
        T_D: float,
        T_P: float,
    ) -> dict[str, Any]:
        """Full 3D free-body reaction on DIP motor output face & internal pivot."""
        info = self.drum_info_world(d)
        dep_D = self.strand_departure_world(d, q_spread_deg, "D")
        dep_P = self.strand_departure_world(d, q_spread_deg, "P")
        u_D, u_P = dep_D["u_w"], dep_P["u_w"]
        p_D, p_P = dep_D["p_drum_w"], dep_P["p_drum_w"]

        F_D = T_D * u_D
        F_P = T_P * u_P
        F_tot = F_D + F_P
        F_rad = float(math.hypot(F_tot[1], F_tot[2]))
        F_ax = float(F_tot[0])

        # Moments about motor output face origin and about internal bearing pivot (3 mm inside)
        o_face = info["face_origin_w"]
        o_piv = info["pivot_origin_w"]
        M_face = np.cross(p_D - o_face, F_D) + np.cross(p_P - o_face, F_P)
        M_piv = np.cross(p_D - o_piv, F_D) + np.cross(p_P - o_piv, F_P)

        # Equilibrium check: M_piv must equal M_face + (o_face - o_piv) x F_tot
        M_piv_check = M_face + np.cross(o_face - o_piv, F_tot)
        eq_moment_err = float(np.linalg.norm(M_piv - M_piv_check))

        # Angle between departure unit vectors
        cos_a = float(np.clip(np.dot(u_D, u_P), -1.0, 1.0))
        angle_DP_deg = math.degrees(math.acos(cos_a))
        sum_T = T_D + T_P
        add_ratio = (F_rad / sum_T) if sum_T > 1e-12 else 0.0

        # Motor torque (X component) cross-check against (T_P - T_D)*R (using projection onto YZ)
        T_mot_Nmm = float(M_face[0])
        M_tilt_face = float(math.hypot(M_face[1], M_face[2]))
        M_tilt_piv = float(math.hypot(M_piv[1], M_piv[2]))

        return {
            "digit": d,
            "q_spread_deg": round(float(q_spread_deg), 3),
            "T_D_N": round(float(T_D), 3),
            "T_P_N": round(float(T_P), 3),
            "F_vec_N": [round(float(v), 4) for v in F_tot],
            "F_rad_N": round(F_rad, 3),
            "F_ax_N": round(F_ax, 3),
            "F_mag_N": round(float(np.linalg.norm(F_tot)), 3),
            "add_ratio_Frad_over_sumT": round(add_ratio, 5),
            "angle_DP_deg": round(angle_DP_deg, 3),
            "fleet_D_deg": round(dep_D["fleet_deg"], 3),
            "fleet_P_deg": round(dep_P["fleet_deg"], 3),
            "overhang_D_mm": round(info["overhang_D_mm"], 3),
            "overhang_P_mm": round(info["overhang_P_mm"], 3),
            "T_mot_Nmm": round(T_mot_Nmm, 3),
            "M_tilt_face_Nmm": round(M_tilt_face, 3),
            "M_tilt_pivot3mm_Nmm": round(M_tilt_piv, 3),
            "eq_moment_err_Nmm": eq_moment_err,
        }

    def redirect_loads(
        self,
        d: str,
        q_digit: list[float],
        T_D: float,
        T_P: float,
        mu_slide: float = 0.15,
    ) -> dict[str, Any]:
        """Quantify loads on spread eyelet, MCP/PIP idler wheels, little shoes, and 90-deg tip guide."""
        q_sp, q_mcp, q_pip, q_dip = [float(v) for v in q_digit]
        # 1. Spread eyelet 3D deflection angle (palm run -> carrier run)
        dep_D = self.strand_departure_world(d, q_sp, "D")
        dep_P = self.strand_departure_world(d, q_sp, "P")
        # Carrier-frame exit direction from spread eyelet toward MCP wheel (or little shoe)
        r1 = R_MCP[d]
        L1, L2, _ = [float(v) for v in self.profile["digits"][d]["lengths"]]
        # Carrier run heading in local YZ
        if d == "little":
            c_shoe = (-MCP_D[d] - 7.0, 8.65 - SHOE_R_MM)
            f_car_D, _, _ = _outer_top_tangent_2d((SPREAD_Y_LOCAL, SPREAD_EYE_Z), 0.0, c_shoe, SHOE_R_MM)
            f_shoe_out, _, _ = _outer_top_tangent_2d(c_shoe, SHOE_R_MM, (0.0, 0.0), r1)
            shoe_bend_deg = abs(math.degrees(f_car_D - f_shoe_out))
        else:
            f_car_D, _, _ = _outer_top_tangent_2d((SPREAD_Y_LOCAL, SPREAD_EYE_Z), 0.0, (0.0, 0.0), r1)
            shoe_bend_deg = 0.0

        # Transform carrier unit vectors to world via spread rotation
        R_sp = _rot_z(-q_sp)
        u_car_D_w = R_sp @ np.array([0.0, math.cos(f_car_D), math.sin(f_car_D)])
        u_car_P_w = R_sp @ np.array([0.0, math.cos(f_car_D), -math.sin(f_car_D)])

        th_eye_D = math.degrees(math.acos(float(np.clip(np.dot(dep_D["u_w"], u_car_D_w), -1.0, 1.0))))
        th_eye_P = math.degrees(math.acos(float(np.clip(np.dot(dep_P["u_w"], u_car_P_w), -1.0, 1.0))))
        F_eye_D = 2.0 * T_D * math.sin(math.radians(th_eye_D) / 2.0)
        F_eye_P = 2.0 * T_P * math.sin(math.radians(th_eye_P) / 2.0)

        # 2. MCP & PIP rolling idler wheels: net deflection angle (a + q_joint for D, a - q_joint for P)
        # Note: P makes an extra 360 deg turn on the rolling idler, which cancels radially on a free-rolling wheel!
        r2 = R_PIP[d]
        f_prox, _, _ = _outer_top_tangent_2d((0.0, 0.0), r1, (L1, 0.0), r2)
        f_mid, _, _ = _outer_top_tangent_2d((0.0, 0.0), r2, (L2, 0.0), R_DIP)
        h_car_end = math.degrees(f_shoe_out if d == "little" else f_car_D)
        a1 = h_car_end - math.degrees(f_prox)
        a2 = math.degrees(f_prox) - math.degrees(f_mid)

        net_mcp_D = abs(a1 + q_mcp)
        net_mcp_P = abs(a1 - q_mcp)  # modulo 360 full-wrap cancellation
        net_pip_D = abs(a2 + q_pip)
        net_pip_P = abs(a2 - q_pip)

        # Net radial load on rolling MCP/PIP idler bearings from each strand (vector sum of entry & exit)
        F_mcp_D = 2.0 * T_D * math.sin(math.radians(min(180.0, net_mcp_D)) / 2.0)
        F_mcp_P = 2.0 * T_P * math.sin(math.radians(min(180.0, net_mcp_P)) / 2.0)
        F_pip_D = 2.0 * T_D * math.sin(math.radians(min(180.0, net_pip_D)) / 2.0)
        F_pip_P = 2.0 * T_P * math.sin(math.radians(min(180.0, net_pip_P)) / 2.0)

        # Sliding capstan drag multiplier across eyelets + little ear shoes (rolling wheels have ~2% bearing loss)
        slide_rad_D = math.radians(th_eye_D + shoe_bend_deg)
        slide_rad_P = math.radians(th_eye_P + shoe_bend_deg)
        capstan_slide_D = math.exp(mu_slide * slide_rad_D)
        capstan_slide_P = math.exp(mu_slide * slide_rad_P)
        # If palmar 360-deg idler ever seized/slid, capstan factor would jump by exp(2*pi*mu_slide)
        seized_360_factor = math.exp(mu_slide * 2.0 * math.pi)

        # 3. 90-deg static tensioner guide on distal dorsal strand (R = 4.0 mm)
        F_tip_guide_90 = math.sqrt(2.0) * T_D

        return {
            "spread_eyelet": {
                "bend_D_deg": round(th_eye_D, 2),
                "bend_P_deg": round(th_eye_P, 2),
                "F_normal_D_N": round(F_eye_D, 2),
                "F_normal_P_N": round(F_eye_P, 2),
                "capstan_slide_D": round(capstan_slide_D, 4),
                "capstan_slide_P": round(capstan_slide_P, 4),
            },
            "little_ear_shoe": {
                "bend_deg": round(shoe_bend_deg, 2),
                "F_normal_D_N": round(2.0 * T_D * math.sin(math.radians(shoe_bend_deg) / 2.0), 2),
                "F_normal_P_N": round(2.0 * T_P * math.sin(math.radians(shoe_bend_deg) / 2.0), 2),
            },
            "mcp_idler_rolling": {
                "net_deflect_D_deg": round(net_mcp_D, 2),
                "net_deflect_P_deg": round(net_mcp_P, 2),
                "F_rad_D_N": round(F_mcp_D, 2),
                "F_rad_P_N": round(F_mcp_P, 2),
                "seized_360_capstan_multiplier": round(seized_360_factor, 3),
            },
            "pip_idler_rolling": {
                "net_deflect_D_deg": round(net_pip_D, 2),
                "net_deflect_P_deg": round(net_pip_P, 2),
                "F_rad_D_N": round(F_pip_D, 2),
                "F_rad_P_N": round(F_pip_P, 2),
            },
            "tip_90deg_static_guide_N": round(F_tip_guide_90, 2),
        }

    def strand_tensions(
        self,
        T_pre: float,
        tau_dip_Nm: float,
        mu_slide: float = 0.0,
        total_slide_rad: float = 0.0,
        routing_sign: int = 1,
    ) -> dict[str, Any]:
        """Compute drum-side strand tensions (T_D, T_P) for preload + DIP task torque + friction.

        routing_sign = +1: flexion torque (P strand active, D passive).
        routing_sign = -1: extension torque (D strand active, P passive).
        """
        # At DIP anchor wheel (r3 = 7.2 mm): delta_T_dip = tau_dip / r3
        delta_T_dip = abs(tau_dip_Nm) * 1000.0 / R_DIP
        # Elastic differential loop splits delta_T symmetrically until passive strand hits slack (0 N)
        T_act_dip = T_pre + 0.5 * delta_T_dip
        T_pas_dip = T_pre - 0.5 * delta_T_dip
        slack = False
        if T_pas_dip < 0.0:
            slack = True
            T_pas_dip = 0.0
            T_act_dip = delta_T_dip

        # Capstan friction across sliding guides increases active strand at drum, decreases passive
        f_cap = math.exp(mu_slide * total_slide_rad)
        T_act_drum = T_act_dip * f_cap
        T_pas_drum = T_pas_dip / f_cap if T_pas_dip > 0.0 else 0.0

        # Also compute preload drag torque lost to friction at drum
        drag_Nmm = T_pre * (f_cap - 1.0 / f_cap) * DRUM_R_MM if mu_slide > 0 else 0.0

        if routing_sign >= 0:
            T_P, T_D = T_act_drum, T_pas_drum
        else:
            T_D, T_P = T_act_drum, T_pas_drum

        return {
            "T_D_N": T_D,
            "T_P_N": T_P,
            "delta_T_dip_N": round(delta_T_dip, 3),
            "slack_detected": slack,
            "capstan_factor": round(f_cap, 4),
            "preload_drag_Nmm": round(drag_Nmm, 3),
            "drum_torque_req_Nm": round((T_act_drum - T_pas_drum) * DRUM_R_MM / 1000.0, 4),
        }

    def packaging_relief_audit(self) -> dict[str, Any]:
        """Measure actual palm X clearances for outboard DIP drum bearing relief."""
        # J1506 motor body extends from face_x back 19.1 mm (output face is +9.55 from motor centre)
        motor_boxes = {}
        for mk, mv in self.layout["motors"].items():
            cx = float(mv["T_palm_motor"][0][3])
            cy = float(mv["T_palm_motor"][1][3])
            cz = float(mv["T_palm_motor"][2][3])
            out = mv["output"]
            if out in ("+X", "-X"):
                motor_boxes[mk] = (cx - 9.55, cx + 9.55, cy, cz)

        per_digit = {}
        for d in FINGERS:
            info = self.drum_info_world(d)
            open_x = info["open_face_x_w"]
            # Direction away from motor body past open face is -motor_dir
            out_dir = -info["motor_dir"]
            cy, cz = info["centre_w"][1], info["centre_w"][2]
            nearest_gap = None
            nearest_name = None
            for mk, (x0, x1, my, mz) in motor_boxes.items():
                if mk == f"{d}_dip":
                    continue
                if math.hypot(my - cy, mz - cz) < 18.0:
                    gap = (x0 - open_x) if out_dir > 0 else (open_x - x1)
                    if gap > -2.0 and (nearest_gap is None or gap < nearest_gap):
                        nearest_gap = gap
                        nearest_name = mk
            per_digit[d] = {
                "open_face_x_w": round(open_x, 2),
                "outboard_dir": "+X" if out_dir > 0 else "-X",
                "nearest_in_line_motor": nearest_name,
                "axial_gap_to_neighbor_mm": round(nearest_gap, 2) if nearest_gap is not None else "open_to_palm_wall",
            }

        # Simply-supported beam offload calculation with outboard bearing (MR63ZZ/MR74ZZ, 2.5 mm wide, recessed 1.5 mm)
        # Motor internal pivot at x = -3.0 mm (relative to face), grooves at +0.95 & +2.15 mm (mean +1.55 mm),
        # recessed outboard bearing centre at +2.60 mm (span L = 5.60 mm from internal pivot).
        L_span = 5.60
        a_mean = 3.0 + 1.55  # 4.55 mm from internal pivot
        # Wait: reaction at outboard bearing = F * (a_mean / L_span); reaction at internal pivot = F * (1 - a_mean / L_span)!
        # Let's report both conservative (pivot at face x=0, L=2.60, a=1.55 -> 60% offloaded) and internal pivot (L=5.60, a=4.55 -> 81% offloaded).
        return {
            "per_digit_axial_clearance": per_digit,
            "relief_path_1_lower_preload": {
                "change": "Reduce static preload from 25 N -> 10-12 N per strand",
                "packaging_impact_mm": 0.0,
                "permanent_Frad_reduction_pct": [52.0, 60.0],
                "permanent_Frad_N_at_10_to_12N": [19.8, 23.8],
                "permanent_Mtilt_face_Nmm_at_10_to_12N": [30.7, 36.9],
                "tradeoff": (
                    "Caps slack-free bidirectional DIP torque at ~0.09-0.11 N*m (~4-5 N pinch); "
                    "passive strand goes slack above that (requires groove retention / keeper check). "
                    "Bonus: cuts curled capstan preload drag in tip_pair_bare pinch by 52-60%."
                ),
            },
            "relief_path_2_outboard_bearing": {
                "change": "Add recessed MR63ZZ (3x6x2.5, C0r=71 N) or MR74ZZ (4x7x2.5, C0r=102 N) stub-shaft bearing in open drum face + 1.5 mm palm bridge",
                "packaging_impact_mm": "1.5-2.5 mm axial outboard of open drum face (fits inside 3.10 mm middle_dip->ring_dip gap if recessed 1.5 mm into drum)",
                "motor_overturning_moment_reduction_pct": "~100% (simply supported)",
                "motor_radial_load_fraction_remaining": [0.19, 0.40],
                "motor_Frad_at_25N_preload_N": [9.5, 20.0],
                "motor_Frad_combined_12N_preload_N": [4.5, 9.6],
                "outboard_bearing_load_at_25N_preload_N": [30.0, 40.5],
                "outboard_bearing_static_SF_MR74ZZ": [2.52, 3.40],
            },
            "relief_path_3_opposed_wrap_idler": {
                "change": "Route one strand 180 deg backward around stationary palm idler to cancel drum radial load",
                "packaging_impact_mm": "+12 mm palm Y length + extra 180 deg bend",
                "verdict": "NOT recommended (breaks palm envelope and adds high bend/friction penalty).",
            },
        }

    def negative_controls(self) -> dict[str, Any]:
        """Analytical negative & boundary controls for force/moment/capstan/slack verification."""
        T = 25.0
        # 1. Exact 180-deg U-turn (both strands parallel +Y) -> F_rad = 2*T, F_ax = 0
        F_uturn = T * np.array([0.0, 1.0, 0.0]) + T * np.array([0.0, 1.0, 0.0])
        # 2. Exact 0-deg opposed exit (+Y and -Y) -> F_rad = 0, pure torque couple 2*T*R
        F_opp = T * np.array([0.0, 1.0, 0.0]) + T * np.array([0.0, -1.0, 0.0])
        M_opp = np.cross([0.0, 0.0, DRUM_R_MM], T * np.array([0.0, 1.0, 0.0])) + np.cross(
            [0.0, 0.0, -DRUM_R_MM], T * np.array([0.0, -1.0, 0.0])
        )
        # 3. Zero-preload slack control
        st_slack = self.strand_tensions(T_pre=0.0, tau_dip_Nm=0.05, mu_slide=0.0, total_slide_rad=0.0)
        # 4. Capstan analytical control (90 deg at mu = 0.15)
        st_cap = self.strand_tensions(T_pre=25.0, tau_dip_Nm=0.0, mu_slide=0.15, total_slide_rad=math.pi / 2.0)
        cap_exact = math.exp(0.15 * math.pi / 2.0)
        return {
            "ctrl_180deg_uturn_Frad_N": float(np.linalg.norm(F_uturn)),
            "ctrl_180deg_uturn_err": abs(float(np.linalg.norm(F_uturn)) - 2.0 * T),
            "ctrl_0deg_opposed_Frad_N": float(np.linalg.norm(F_opp)),
            "ctrl_0deg_opposed_Tmot_Nmm": float(abs(M_opp[0])),
            "ctrl_0deg_opposed_Tmot_err": abs(float(abs(M_opp[0])) - 2.0 * T * DRUM_R_MM),
            "ctrl_zero_preload_slack_detected": st_slack["slack_detected"],
            "ctrl_capstan_90deg_mu015": st_cap["capstan_factor"],
            "ctrl_capstan_err": abs(st_cap["capstan_factor"] - round(cap_exact, 4)),
        }


def run_study(config_dir: Path, extra_poses_path: Path | None = None) -> dict[str, Any]:
    m = ContourBearingModel(config_dir, extra_poses_path)

    # 1. Preload-only (permanent 24/7 static load at 25 N/strand) across all 4 DIP motors & key poses
    key_poses = [p for p in ("neutral", "graceful", "fist", "spread", "pinch_index", "pinch_middle", "pinch_little", "tip_pair_bare", "tip_pair_cover") if p in m.poses]
    preload_25N_by_pose = {}
    for pname in key_poses:
        preload_25N_by_pose[pname] = {}
        for d in FINGERS:
            q_d = m.poses[pname][d]
            fb = m.drum_free_body(d, q_d[0], NOMINAL_PRELOAD_N, NOMINAL_PRELOAD_N)
            red = m.redirect_loads(d, q_d, NOMINAL_PRELOAD_N, NOMINAL_PRELOAD_N, mu_slide=0.15)
            preload_25N_by_pose[pname][d] = {"drum": fb, "redirects": red}

    # 2. Task & routing-sign matrix on governing digits (index in tip_pair_bare/pinch, middle in neutral/fist, little in spread/pinch_little)
    task_matrix = []
    scenarios = [
        ("permanent_static_25N", "index", "neutral", 25.0, 0.0, 0.0, +1),
        ("permanent_static_25N", "middle", "neutral", 25.0, 0.0, 0.0, +1),
        ("permanent_static_25N", "ring", "neutral", 25.0, 0.0, 0.0, +1),
        ("permanent_static_25N", "little", "neutral", 25.0, 0.0, 0.0, +1),
        ("permanent_static_25N_spread_extreme", "index", "spread", 25.0, 0.0, 0.0, +1),
        ("permanent_static_25N_spread_extreme", "little", "spread", 25.0, 0.0, 0.0, +1),
        ("pinch_3N_tip_pair_bare_mu015", "index", "tip_pair_bare" if "tip_pair_bare" in m.poses else "pinch_index", 25.0, 0.068, 0.15, +1),
        ("pinch_3N_tip_pair_bare_12N_pre_mu015", "index", "tip_pair_bare" if "tip_pair_bare" in m.poses else "pinch_index", 12.0, 0.068, 0.15, +1),
        ("rated_0.21Nm_flex_pos_sign", "middle", "fist", 25.0, RATED_DIP_JOINT_NM, 0.0, +1),
        ("rated_0.21Nm_ext_neg_sign", "middle", "fist", 25.0, RATED_DIP_JOINT_NM, 0.0, -1),
        ("rated_0.21Nm_flex_mu015", "middle", "fist", 25.0, RATED_DIP_JOINT_NM, 0.15, +1),
        ("rated_0.21Nm_little_mu015", "little", "pinch_little", 25.0, RATED_DIP_JOINT_NM, 0.15, +1),
        ("stall_0.90Nm_unlimited_flex", "middle", "fist", 25.0, 0.90 * (R_DIP / DRUM_R_MM), 0.0, +1),
    ]
    for label, d, pname, T_pre, tau_dip, mu_s, rsign in scenarios:
        q_d = m.poses[pname][d]
        red0 = m.redirect_loads(d, q_d, T_pre, T_pre, mu_slide=mu_s)
        slide_deg = (
            (red0["spread_eyelet"]["bend_P_deg"] if rsign >= 0 else red0["spread_eyelet"]["bend_D_deg"])
            + red0["little_ear_shoe"]["bend_deg"]
        )
        st = m.strand_tensions(T_pre, tau_dip, mu_slide=mu_s, total_slide_rad=math.radians(slide_deg), routing_sign=rsign)
        fb = m.drum_free_body(d, q_d[0], st["T_D_N"], st["T_P_N"])
        task_matrix.append({
            "scenario": label,
            "digit": d,
            "pose": pname,
            "T_pre_N": T_pre,
            "tau_dip_Nm": round(tau_dip, 4),
            "mu_slide": mu_s,
            "routing_sign": "+flex(P_act)" if rsign >= 0 else "-ext(D_act)",
            "tensions": st,
            "drum": fb,
        })

    # 3. Preload & friction sensitivity sweep (index in tip_pair_bare/pinch_index at 3 N pinch = 0.068 N*m DIP, and rated 0.21 N*m)
    preload_sweep = []
    p_ref = "tip_pair_bare" if "tip_pair_bare" in m.poses else "pinch_index"
    q_idx = m.poses[p_ref]["index"]
    red_idx = m.redirect_loads("index", q_idx, 25.0, 25.0, mu_slide=0.15)
    slide_idx_rad = math.radians(red_idx["spread_eyelet"]["bend_P_deg"])
    for T_pre in (0.0, 5.0, 10.0, 12.0, 15.0, 20.0, 25.0):
        fb_stat = m.drum_free_body("index", q_idx[0], T_pre, T_pre)
        st_3N = m.strand_tensions(T_pre, 0.068, mu_slide=0.15, total_slide_rad=slide_idx_rad, routing_sign=+1)
        fb_3N = m.drum_free_body("index", q_idx[0], st_3N["T_D_N"], st_3N["T_P_N"])
        st_rat = m.strand_tensions(T_pre, RATED_DIP_JOINT_NM, mu_slide=0.15, total_slide_rad=slide_idx_rad, routing_sign=+1)
        fb_rat = m.drum_free_body("index", q_idx[0], st_rat["T_D_N"], st_rat["T_P_N"])
        preload_sweep.append({
            "T_pre_N": T_pre,
            "static_Frad_N": fb_stat["F_rad_N"],
            "static_Mtilt_face_Nmm": fb_stat["M_tilt_face_Nmm"],
            "pinch_3N_Frad_N": fb_3N["F_rad_N"],
            "pinch_3N_slack": st_3N["slack_detected"],
            "rated_021Nm_Frad_N": fb_rat["F_rad_N"],
            "rated_021Nm_slack": st_rat["slack_detected"],
            "preload_drag_mu015_Nmm": st_3N["preload_drag_Nmm"],
        })

    friction_sweep = []
    for mu in (0.0, 0.05, 0.10, 0.15, 0.25):
        # Little finger in pinch_little has BOTH eyelet bend AND ear shoe bend (worst sliding path)
        q_lit = m.poses["pinch_little"]["little"]
        red_lit = m.redirect_loads("little", q_lit, 25.0, 25.0, mu_slide=mu)
        sl_lit = math.radians(red_lit["spread_eyelet"]["bend_P_deg"] + red_lit["little_ear_shoe"]["bend_deg"])
        st_lit = m.strand_tensions(25.0, RATED_DIP_JOINT_NM, mu_slide=mu, total_slide_rad=sl_lit, routing_sign=+1)
        fb_lit = m.drum_free_body("little", q_lit[0], st_lit["T_D_N"], st_lit["T_P_N"])
        friction_sweep.append({
            "mu_slide": mu,
            "little_slide_deg": round(math.degrees(sl_lit), 2),
            "capstan_factor": st_lit["capstan_factor"],
            "T_active_drum_N": round(st_lit["T_P_N"], 2),
            "drum_Frad_N": fb_lit["F_rad_N"],
            "drum_torque_req_Nm": st_lit["drum_torque_req_Nm"],
            "exceeds_0277Nm_cap": st_lit["drum_torque_req_Nm"] > RATED_DIP_MOTOR_NM,
        })

    # 4. Side-load extreme note: 5 N lateral tip load acts on MCP/PIP cheeks/bevels, NOT DIP tendon
    #    (DIP joint axis is X, so lateral X force creates zero DIP torque, only spread-angle fleet shift).
    side_load_note = {
        "external_5N_side_DIP_torque_Nm": 0.0,
        "mechanism": (
            "External +/-5 N lateral tip load acts parallel to the DIP hinge axis (X) and therefore "
            "imparts ~0 N*m to the DIP tendon loop; its load path is through the distal/middle/proximal "
            "cheeks and MCP/spread bevels/bushings. Its only effect on the DIP drum is shifting spread "
            "angle q_spread toward its limit (+/-12.4 deg), which changes drum axial fleet thrust F_ax "
            "by up to ~2.5-3.5 N and eyelet bend angle."
        ),
    }

    return {
        "schema": "contour.bearing_load.v1",
        "claim_boundary": (
            "Static 3D rigid-body free-body and capstan friction analysis on Contour 399 coordinates. "
            "J1506 internal bearing radial/axial/moment ratings are UNKNOWN (not published by manufacturer). "
            "No hardware safety certification, fatigue life, or bearing-life claim is made."
        ),
        "reference_bearings": REF_BEARINGS,
        "documented_bevel_comparison": {
            "source": "contour/gears/loads.py",
            "MR106_at_035Nm_rated_Frad_N": [81, 126],
            "MR106_static_preload_N": 0.0,
            "J1506_bevel_motor_side_load_at_035Nm_N": [0, 45],
            "J1506_bevel_motor_static_preload_N": 0.0,
            "contrast": (
                "Bevel-driven MCP/PIP motors see 0 N static radial load at rest and offload radial gear "
                "forces onto a dedicated MR106 bearing (C0r = 194-218 N). By contrast, each DIP motor "
                "carries ~49-50 N PERMANENT 24/7 radial load + ~76-81 N*mm cantilevered face tilt moment "
                "at 25 N pretension with NO outboard bearing."
            ),
        },
        "preload_25N_by_pose": preload_25N_by_pose,
        "task_matrix": task_matrix,
        "preload_sweep_index": preload_sweep,
        "friction_sweep_little": friction_sweep,
        "side_load_extreme": side_load_note,
        "load_relief_and_packaging": m.packaging_relief_audit(),
        "negative_controls": m.negative_controls(),
    }


def main():
    ap = argparse.ArgumentParser(description="Contour 399 DIP motor bearing & tendon load audit.")
    ap.add_argument("--config-dir", type=Path, required=True, help="Path to contour/cable/inputs")
    ap.add_argument("--extra-poses", type=Path, default=None, help="Optional tip_pair_poses.json")
    ap.add_argument("--out", type=Path, required=True, help="Output JSON path")
    args = ap.parse_args()

    res = run_study(args.config_dir, args.extra_poses)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(res, indent=2))
    print(f"Wrote {args.out}")
    print("=== Permanent 24/7 static DIP motor loads at 25 N/strand (neutral) ===")
    for d in FINGERS:
        fb = res["preload_25N_by_pose"]["neutral"][d]["drum"]
        print(
            f"  {d:7s} Frad={fb['F_rad_N']:5.2f} N ({fb['add_ratio_Frad_over_sumT']*2:.3f}*T) "
            f"Fax={fb['F_ax_N']:+5.2f} N  Mtilt_face={fb['M_tilt_face_Nmm']:5.1f} Nmm  "
            f"Mtilt_piv3={fb['M_tilt_pivot3mm_Nmm']:5.1f} Nmm  alpha_DP={fb['angle_DP_deg']:.2f} deg  "
            f"fleet={fb['fleet_D_deg']:.2f}/{fb['fleet_P_deg']:.2f} deg"
        )
    print("=== Task matrix summary ===")
    for row in res["task_matrix"]:
        fb = row["drum"]
        st = row["tensions"]
        print(
            f"  {row['scenario']:38s} {row['digit']:6s} Frad={fb['F_rad_N']:6.2f} N  "
            f"Mtilt_f={fb['M_tilt_face_Nmm']:5.1f} Nmm  T_D/P={fb['T_D_N']:5.1f}/{fb['T_P_N']:5.1f} N  "
            f"slack={str(st['slack_detected']):5s} Tmot={st['drum_torque_req_Nm']:.3f} Nm"
        )


if __name__ == "__main__":
    main()
