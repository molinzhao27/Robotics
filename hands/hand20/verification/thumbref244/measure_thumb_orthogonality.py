#!/usr/bin/env python3
"""Authoritative palm-frame thumb orthogonality measurement: Wuji Hand 2.3 vs HAND20 base243.

Defines a matching anatomical palm frame from index/little base knuckles and neutral finger
direction (never unaligned raw world axes), verifies palmar normal sign from actual index
flexion, and measures:
  - Angle OUT OF THE PALM plane (signed +palmar / -dorsal, and unsigned 0-90 deg) for:
      * initial root -> second joint (mount offset)
      * CMC -> MCP
      * MCP -> IP
  - Unoriented orientation angle (0-90 deg) between thumb flexion hinge axes and index
    flexion hinge axis (explicitly distinguishing hinge axes vs segment vectors).
  - Thumb-base first axis (and second axis) angle to palm normal (0-90 deg unoriented + signed).
  - Absolute depth (signed mm along +palmar normal) of thumb root and thumb MCP relative to
    the finger-base plane, plus relative joint order.
  - Wuji 2.3 opposition/abduction sweep and IK pinch_index pose vs HAND20 q=0 and pinch_index.

Zero host paths are written into output JSON/CSV.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from slim.profile import CONFIG, POSES, frames as hand20_frames, joints as hand20_joints, pose as hand20_pose


def unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        raise ValueError("Zero-length vector")
    return np.asarray(v, dtype=float) / n


def unoriented_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    c = float(np.clip(abs(np.dot(unit(a), unit(b))), 0.0, 1.0))
    return float(np.degrees(np.arccos(c)))


def signed_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    c = float(np.clip(np.dot(unit(a), unit(b)), -1.0, 1.0))
    return float(np.degrees(np.arccos(c)))


def out_of_plane_deg(seg: np.ndarray, n_palmar: np.ndarray) -> tuple[float, float]:
    """Return (signed_deg [+palmar / -dorsal], abs_deg [0..90])."""
    s = float(np.clip(np.dot(unit(seg), unit(n_palmar)), -1.0, 1.0))
    ang = float(np.degrees(np.arcsin(s)))
    return ang, abs(ang)


def build_palm_frame(
    p_idx: np.ndarray,
    p_lit: np.ndarray,
    finger_dirs_zero: list[np.ndarray],
    p_wrist: np.ndarray,
    idx_flex_disp: np.ndarray,
) -> dict:
    """Build right-handed anatomical palm frame from index/little knuckles & neutral finger direction.

    Axes:
      - u_ulnar: unit(P_lit - P_idx)  (index knuckle -> little knuckle, in finger-base plane)
      - u_dist:  mean neutral finger direction orthogonalized to u_ulnar (in palm plane)
      - u_palmar: unit(cross(u_dist, u_ulnar)) oriented so dot(idx_flex_disp, u_palmar) > 0
                  (i.e. +u_palmar ALWAYS points out of the palm toward the grasping side)
    Origin of finger-base plane: midpoint 0.5 * (P_idx + P_lit).
    """
    u_ulnar = unit(p_lit - p_idx)
    mean_dir = unit(np.mean([unit(d) for d in finger_dirs_zero], axis=0))
    u_dist = unit(mean_dir - np.dot(mean_dir, u_ulnar) * u_ulnar)
    u_palmar = unit(np.cross(u_dist, u_ulnar))
    if float(np.dot(idx_flex_disp, u_palmar)) < 0.0:
        u_palmar = -u_palmar
    # Verify wrist-to-knuckle-midpoint direction agreement
    p_mid = 0.5 * (p_idx + p_lit)
    w_to_k = unit(p_mid - p_wrist)
    w_to_k_orth = unit(w_to_k - np.dot(w_to_k, u_ulnar) * u_ulnar)
    wrist_vs_finger_deg = signed_angle_deg(w_to_k_orth, u_dist)
    return {
        "origin": p_mid,
        "u_ulnar": u_ulnar,
        "u_dist": u_dist,
        "u_palmar": u_palmar,
        "wrist_to_knuckle_vs_finger_dir_deg": round(wrist_vs_finger_deg, 3),
        "idx_flex_dot_palmar": round(float(np.dot(unit(idx_flex_disp), u_palmar)), 4),
    }


def measure_pose_metrics(
    palm: dict,
    p_j0: np.ndarray,
    p_j1: np.ndarray,
    p_j2: np.ndarray,
    p_j3: np.ndarray,
    a_j0: np.ndarray,
    a_j1: np.ndarray,
    a_j2: np.ndarray,
    a_j3: np.ndarray,
    a_idx_flex: np.ndarray,
    cmc_flex_axis: np.ndarray,
) -> dict:
    """Compute all requested angles & depths in the canonical palm frame."""
    n = palm["u_palmar"]
    o = palm["origin"]

    seg_mount = p_j1 - p_j0
    seg_cmc_mcp = p_j2 - p_j1
    seg_mcp_ip = p_j3 - p_j2

    oop_mount_s, oop_mount_a = out_of_plane_deg(seg_mount, n)
    oop_cmc_s, oop_cmc_a = out_of_plane_deg(seg_cmc_mcp, n)
    oop_mcp_s, oop_mcp_a = out_of_plane_deg(seg_mcp_ip, n)

    return {
        "segments_mm": {
            "mount_j0_to_j1_len_mm": round(float(np.linalg.norm(seg_mount)), 3),
            "cmc_to_mcp_len_mm": round(float(np.linalg.norm(seg_cmc_mcp)), 3),
            "mcp_to_ip_len_mm": round(float(np.linalg.norm(seg_mcp_ip)), 3),
        },
        "out_of_palm_plane_deg": {
            "mount_j0_to_j1_signed": round(oop_mount_s, 2),
            "mount_j0_to_j1_abs": round(oop_mount_a, 2),
            "cmc_to_mcp_signed": round(oop_cmc_s, 2),
            "cmc_to_mcp_abs": round(oop_cmc_a, 2),
            "mcp_to_ip_signed": round(oop_mcp_s, 2),
            "mcp_to_ip_abs": round(oop_mcp_a, 2),
        },
        "flexion_hinge_vs_index_flex_unoriented_deg": {
            "thumb_cmc_flex_vs_index_mcp_flex": round(unoriented_angle_deg(cmc_flex_axis, a_idx_flex), 2),
            "thumb_mcp_flex_vs_index_mcp_flex": round(unoriented_angle_deg(a_j2, a_idx_flex), 2),
            "thumb_ip_flex_vs_index_mcp_flex": round(unoriented_angle_deg(a_j3, a_idx_flex), 2),
        },
        "thumb_base_axes_vs_palm_normal_deg": {
            "axis0_to_palm_normal_unoriented": round(unoriented_angle_deg(a_j0, n), 2),
            "axis0_to_palmar_signed": round(signed_angle_deg(a_j0, n), 2),
            "axis1_to_palm_normal_unoriented": round(unoriented_angle_deg(a_j1, n), 2),
            "axis1_to_palmar_signed": round(signed_angle_deg(a_j1, n), 2),
        },
        "depth_from_finger_base_plane_mm": {
            "thumb_root_j0_palmar_mm": round(float(np.dot(p_j0 - o, n)), 3),
            "thumb_j1_palmar_mm": round(float(np.dot(p_j1 - o, n)), 3),
            "thumb_mcp_j2_palmar_mm": round(float(np.dot(p_j2 - o, n)), 3),
            "thumb_ip_j3_palmar_mm": round(float(np.dot(p_j3 - o, n)), 3),
        },
    }


def analyze_wuji(mjcf_path: Path, wujiref_json: Path | None) -> dict:
    m = mujoco.MjModel.from_xml_path(str(mjcf_path))
    d = mujoco.MjData(m)

    def j_id(name: str) -> int:
        return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)

    def j_pos_axis(name: str) -> tuple[np.ndarray, np.ndarray]:
        jid = j_id(name)
        return np.array(d.xanchor[jid], float) * 1000.0, unit(np.array(d.xaxis[jid], float))

    def set_q_deg(q_deg: dict[str, float]):
        d.qpos[:] = 0.0
        for jn, deg in q_deg.items():
            jid = j_id(jn)
            d.qpos[m.jnt_qposadr[jid]] = math.radians(deg)
        mujoco.mj_forward(m, d)

    # Zero pose for palm frame
    set_q_deg({})
    p_idx, a_idx_flex = j_pos_axis("r_index_finger_mcp_flex")
    p_mid, _ = j_pos_axis("r_middle_finger_mcp_flex")
    p_rng, _ = j_pos_axis("r_ring_finger_mcp_flex")
    p_lit, _ = j_pos_axis("r_pinky_mcp_flex")
    p_idx_pip, _ = j_pos_axis("r_index_finger_pip")
    p_mid_pip, _ = j_pos_axis("r_middle_finger_pip")
    p_rng_pip, _ = j_pos_axis("r_ring_finger_pip")
    bid_wrist = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "r_wrist")
    p_wrist = np.array(d.xpos[bid_wrist], float) * 1000.0

    # Verify palmar sign by flexing index MCP +45 deg and checking PIP displacement
    p_idx_pip_0 = p_idx_pip.copy()
    set_q_deg({"r_index_finger_mcp_flex": 45.0})
    p_idx_pip_45, _ = j_pos_axis("r_index_finger_pip")
    idx_flex_disp = p_idx_pip_45 - p_idx_pip_0
    set_q_deg({})

    palm = build_palm_frame(
        p_idx=p_idx,
        p_lit=p_lit,
        finger_dirs_zero=[p_idx_pip - p_idx, p_mid_pip - p_mid, p_rng_pip - p_rng],
        p_wrist=p_wrist,
        idx_flex_disp=idx_flex_disp,
    )
    # 4-knuckle planarity check
    knuckle_depths = {
        k: round(float(np.dot(p - palm["origin"], palm["u_palmar"])), 3)
        for k, p in (("index", p_idx), ("middle", p_mid), ("ring", p_rng), ("little", p_lit))
    }

    def eval_wuji_pose(q_deg: dict[str, float]) -> dict:
        set_q_deg(q_deg)
        p0, a0 = j_pos_axis("r_thumb_cmc_flex")
        p1, a1 = j_pos_axis("r_thumb_cmc_abd")
        p2, a2 = j_pos_axis("r_thumb_mcp")
        p3, a3 = j_pos_axis("r_thumb_ip")
        _, a_if = j_pos_axis("r_index_finger_mcp_flex")
        res = measure_pose_metrics(palm, p0, p1, p2, p3, a0, a1, a2, a3, a_if, cmc_flex_axis=a0)
        res["q_deg"] = q_deg
        return res

    poses = {"zero_q0": eval_wuji_pose({})}

    # Extract Wuji IK pinch_index pose from wujiref223_comparison.json if present
    if wujiref_json and wujiref_json.is_file():
        wref = json.loads(wujiref_json.read_text())
        pinches = wref.get("task_space_comparison", {}).get("thumb_opposition_pinch", {})
        w_pi = pinches.get("wuji_2_3_right_bare", {}).get("index", {})
        if "q_deg" in w_pi:
            poses["ik_pinch_index_wujiref223"] = eval_wuji_pose({k: round(float(v), 2) for k, v in w_pi["q_deg"].items()})

    # Sweep Wuji opposition/abduction (r_thumb_cmc_flex and r_thumb_cmc_abd) to separate fixed mount vs active sweep
    sweep_cmc_flex = []
    for deg in (-60.0, -30.0, 0.0, 30.0, 45.0, 60.0, 73.0):
        r = eval_wuji_pose({"r_thumb_cmc_flex": deg})
        sweep_cmc_flex.append({
            "r_thumb_cmc_flex_deg": deg,
            "cmc_to_mcp_oop_signed": r["out_of_palm_plane_deg"]["cmc_to_mcp_signed"],
            "mcp_to_ip_oop_signed": r["out_of_palm_plane_deg"]["mcp_to_ip_signed"],
            "thumb_mcp_vs_idx_flex_deg": r["flexion_hinge_vs_index_flex_unoriented_deg"]["thumb_mcp_flex_vs_index_mcp_flex"],
            "thumb_mcp_depth_mm": r["depth_from_finger_base_plane_mm"]["thumb_mcp_j2_palmar_mm"],
        })
    sweep_cmc_abd = []
    for deg in (-80.0, -60.0, -45.0, -30.0, -15.0, 0.0, 20.0, 39.0):
        r = eval_wuji_pose({"r_thumb_cmc_abd": deg})
        sweep_cmc_abd.append({
            "r_thumb_cmc_abd_deg": deg,
            "cmc_to_mcp_oop_signed": r["out_of_palm_plane_deg"]["cmc_to_mcp_signed"],
            "mcp_to_ip_oop_signed": r["out_of_palm_plane_deg"]["mcp_to_ip_signed"],
            "thumb_mcp_vs_idx_flex_deg": r["flexion_hinge_vs_index_flex_unoriented_deg"]["thumb_mcp_flex_vs_index_mcp_flex"],
            "thumb_mcp_depth_mm": r["depth_from_finger_base_plane_mm"]["thumb_mcp_j2_palmar_mm"],
        })
    # Combined natural opposition (e.g. cmc_flex=+45, cmc_abd=-45)
    poses["opposed_flex45_abd_m45"] = eval_wuji_pose({"r_thumb_cmc_flex": 45.0, "r_thumb_cmc_abd": -45.0})
    poses["opposed_flex60_abd_m60"] = eval_wuji_pose({"r_thumb_cmc_flex": 60.0, "r_thumb_cmc_abd": -60.0})

    return {
        "model": "wuji_2_3_right_bare",
        "mjcf_sha256": hashlib.sha256(mjcf_path.read_bytes()).hexdigest(),
        "joint_order": ["r_thumb_cmc_flex (X, [-68.0, +74.0])", "r_thumb_cmc_abd (Y, [-85.0, +40.0])", "r_thumb_mcp (X, [-60.0, +90.0])", "r_thumb_ip (X, [-60.0, +90.0])"],
        "palm_frame_checks": {
            "wrist_to_knuckle_vs_finger_dir_deg": palm["wrist_to_knuckle_vs_finger_dir_deg"],
            "idx_flex_dot_palmar": palm["idx_flex_dot_palmar"],
            "knuckle_depths_mm": knuckle_depths,
        },
        "poses": poses,
        "sweeps": {
            "r_thumb_cmc_flex_only": sweep_cmc_flex,
            "r_thumb_cmc_abd_only": sweep_cmc_abd,
        },
    }


def analyze_hand20() -> dict:
    jmap = {j.name: j for j in hand20_joints()}

    def j_pos_axis(fr: dict, name: str) -> tuple[np.ndarray, np.ndarray]:
        T = fr[name]
        p = np.asarray(T[:3, 3], float)
        ax_local = np.asarray(jmap[name].axis, float)
        a = unit(np.asarray(T[:3, :3], float) @ ax_local)
        return p, a

    fr0 = hand20_frames("neutral")
    p_idx, _ = j_pos_axis(fr0, "index_mcp")
    p_mid, _ = j_pos_axis(fr0, "middle_mcp")
    p_rng, _ = j_pos_axis(fr0, "ring_mcp")
    p_lit, _ = j_pos_axis(fr0, "little_mcp")
    p_idx_pip, _ = j_pos_axis(fr0, "index_pip")
    p_mid_pip, _ = j_pos_axis(fr0, "middle_pip")
    p_rng_pip, _ = j_pos_axis(fr0, "ring_pip")
    p_wrist = np.zeros(3, float)

    # Verify palmar sign by flexing index_mcp +45 deg
    q_flex = hand20_pose("neutral")
    q_flex["index_mcp"] = 45.0
    fr_f = hand20_frames(q_flex)
    p_idx_pip_45, _ = j_pos_axis(fr_f, "index_pip")
    idx_flex_disp = p_idx_pip_45 - p_idx_pip

    palm = build_palm_frame(
        p_idx=p_idx,
        p_lit=p_lit,
        finger_dirs_zero=[p_idx_pip - p_idx, p_mid_pip - p_mid, p_rng_pip - p_rng],
        p_wrist=p_wrist,
        idx_flex_disp=idx_flex_disp,
    )
    knuckle_depths = {
        k: round(float(np.dot(p - palm["origin"], palm["u_palmar"])), 3)
        for k, p in (("index", p_idx), ("middle", p_mid), ("ring", p_rng), ("little", p_lit))
    }

    def eval_h20_pose(pose_spec) -> dict:
        q = hand20_pose(pose_spec)
        fr = hand20_frames(q)
        p0, a0 = j_pos_axis(fr, "thumb_opposition")
        p1, a1 = j_pos_axis(fr, "thumb_cmc")
        p2, a2 = j_pos_axis(fr, "thumb_mcp")
        p3, a3 = j_pos_axis(fr, "thumb_ip")
        _, a_if = j_pos_axis(fr, "index_mcp")
        res = measure_pose_metrics(palm, p0, p1, p2, p3, a0, a1, a2, a3, a_if, cmc_flex_axis=a1)
        res["thumb_q_deg"] = {k: round(float(q[k]), 2) for k in ("thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip")}
        return res

    poses = {}
    for pname in ("neutral", "open", "rest", "hero", "pinch_index", "pinch_middle", "pinch_ring", "pinch_little"):
        if pname in POSES:
            poses[pname] = eval_h20_pose(pname)

    # Sweep HAND20 thumb_opposition across [-20..85] at thumb_cmc=0 and thumb_cmc=25
    sweep_opp = []
    for deg in (-20.0, 0.0, 20.0, 40.0, 60.0, 75.0, 85.0):
        q = hand20_pose("neutral")
        q["thumb_opposition"] = deg
        r = eval_h20_pose(q)
        sweep_opp.append({
            "thumb_opposition_deg": deg,
            "cmc_to_mcp_oop_signed": r["out_of_palm_plane_deg"]["cmc_to_mcp_signed"],
            "mcp_to_ip_oop_signed": r["out_of_palm_plane_deg"]["mcp_to_ip_signed"],
            "thumb_mcp_vs_idx_flex_deg": r["flexion_hinge_vs_index_flex_unoriented_deg"]["thumb_mcp_flex_vs_index_mcp_flex"],
            "thumb_mcp_depth_mm": r["depth_from_finger_base_plane_mm"]["thumb_mcp_j2_palmar_mm"],
        })

    return {
        "model": "hand20_base243_option_c",
        "skeleton_sha256": hashlib.sha256(json.dumps(CONFIG, sort_keys=True).encode()).hexdigest(),
        "joint_order": [
            "thumb_opposition (Z, [-20.0, +85.0])",
            "thumb_cmc (X, [-15.0, +65.0])",
            "thumb_mcp (X after fixed -70 deg Y-roll, [0.0, +75.0])",
            "thumb_ip (X, [0.0, +80.0])",
        ],
        "palm_frame_checks": {
            "wrist_to_knuckle_vs_finger_dir_deg": palm["wrist_to_knuckle_vs_finger_dir_deg"],
            "idx_flex_dot_palmar": palm["idx_flex_dot_palmar"],
            "knuckle_depths_mm": knuckle_depths,
        },
        "poses": poses,
        "sweeps": {"thumb_opposition_only": sweep_opp},
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--wuji-mjcf", type=Path, required=True)
    ap.add_argument("--wujiref-json", type=Path, default=None)
    ap.add_argument("--out-json", type=Path, required=True)
    ap.add_argument("--out-csv", type=Path, required=True)
    args = ap.parse_args()

    wuji = analyze_wuji(args.wuji_mjcf, args.wujiref_json)
    h20 = analyze_hand20()

    payload = {
        "schema": "hand20.thumbref244.orthogonality.v1",
        "palm_frame_convention": {
            "u_ulnar": "index_knuckle -> little_knuckle",
            "u_dist": "mean neutral index/middle/ring proximal->PIP direction orthogonalized to u_ulnar",
            "u_palmar": "normal to (u_ulnar, u_dist) oriented so +index_mcp flexion moves PIP toward +u_palmar",
            "plane_origin": "midpoint(index_knuckle, little_knuckle)",
            "sign_rule": "positive angle/depth = palmar (grasping side); negative = dorsal (back of hand)",
        },
        "wuji_2_3": wuji,
        "hand20_base243": h20,
    }
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    # Write flat CSV summary table
    rows = []
    for mkey, mdata in (("wuji_2_3", wuji), ("hand20_base243", h20)):
        for pname, pdata in mdata["poses"].items():
            oop = pdata["out_of_palm_plane_deg"]
            flx = pdata["flexion_hinge_vs_index_flex_unoriented_deg"]
            ax = pdata["thumb_base_axes_vs_palm_normal_deg"]
            dep = pdata["depth_from_finger_base_plane_mm"]
            rows.append({
                "model": mkey,
                "pose": pname,
                "mount_oop_signed_deg": oop["mount_j0_to_j1_signed"],
                "cmc_mcp_oop_signed_deg": oop["cmc_to_mcp_signed"],
                "mcp_ip_oop_signed_deg": oop["mcp_to_ip_signed"],
                "cmc_flex_vs_idx_deg": flx["thumb_cmc_flex_vs_index_mcp_flex"],
                "mcp_flex_vs_idx_deg": flx["thumb_mcp_flex_vs_index_mcp_flex"],
                "ip_flex_vs_idx_deg": flx["thumb_ip_flex_vs_index_mcp_flex"],
                "axis0_to_palm_normal_deg": ax["axis0_to_palm_normal_unoriented"],
                "axis1_to_palm_normal_deg": ax["axis1_to_palm_normal_unoriented"],
                "root_depth_palmar_mm": dep["thumb_root_j0_palmar_mm"],
                "mcp_depth_palmar_mm": dep["thumb_mcp_j2_palmar_mm"],
            })
    args.out_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print("=== SUMMARY TABLE (matching palm frames, + = palmar, - = dorsal) ===")
    for r in rows:
        print(
            f"{r['model']:15s} {r['pose']:26s} | OOP(mnt={r['mount_oop_signed_deg']:+6.1f}, cmc={r['cmc_mcp_oop_signed_deg']:+6.1f}, mcp={r['mcp_ip_oop_signed_deg']:+6.1f}) "
            f"| HINGE_vs_IDX(cmc={r['cmc_flex_vs_idx_deg']:5.1f}, mcp={r['mcp_flex_vs_idx_deg']:5.1f}) "
            f"| AX0_N={r['axis0_to_palm_normal_deg']:5.1f} | DEPTH(root={r['root_depth_palmar_mm']:+6.1f}, mcp={r['mcp_depth_palmar_mm']:+6.1f})"
        )


if __name__ == "__main__":
    main()
