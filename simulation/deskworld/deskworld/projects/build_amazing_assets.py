#!/usr/bin/env python3
"""Build compact decimated visual meshes and open-chain kinematics for AmazingHand.

Extracts meshes, transforms, linkage polynomials, thumb workspace envelope, and
remapped hand poses from the full closed-chain AH_Right_5F_3S_Wrist model into:
    deskworld/projects/assets/amazing/
        model.json
        *.stl  (binary STL, metres, body-local frames)

Run with:
    /Users/molin/Robotics/.venv/bin/python deskworld/projects/build_amazing_assets.py
"""

from __future__ import annotations

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import fast_simplification
import mujoco as mj
import numpy as np
import trimesh

# --------------------------------------------------------------------------- paths
HERE = Path(__file__).resolve().parent
OUT_DIR = HERE / "assets" / "amazing"
ROBOTICS_ROOT = HERE.parents[3]
AH_ROOT = ROBOTICS_ROOT / "hands" / "amazing-hand"
SIM_MJCF = AH_ROOT / "Demo" / "AHSimulation" / "AHSimulation" / "AH_Right_5F_3S_Wrist" / "mjcf"
SCENE_XML = SIM_MJCF / "scene_shells.xml"
ROBOT_XML = SIM_MJCF / "robot_shells.xml"
ASSETS_DIR = SIM_MJCF / "assets"
CAD_UF = AH_ROOT / "cad" / "five_finger" / "ultimate_finger"
POSES_JSON = AH_ROOT / "Demo" / "AHSimulation" / "ultimate_finger" / "data" / "hand_poses.json"

sys.path.insert(0, str(AH_ROOT / "Demo" / "AHSimulation" / "three_segment"))
sys.path.insert(0, str(AH_ROOT / "cad" / "five_finger"))
import layout  # noqa: E402
import linkage  # noqa: E402
from finger_common import H, Hinv, mat_of, quat_of, xangle, zangle  # noqa: E402

# --------------------------------------------------------------------------- mesh helpers
_DECIM_CACHE: dict[tuple[str, int], trimesh.Trimesh] = {}


def load_stl_decimated(filename: str, scale: float, target_faces: int) -> trimesh.Trimesh:
    """Load an STL from ASSETS_DIR, simplify cleanly in mm-scale, and return in metres."""
    key = (filename, target_faces)
    if key in _DECIM_CACHE:
        return _DECIM_CACHE[key].copy()

    mesh = trimesh.load(ASSETS_DIR / filename, force="mesh", process=True)
    if not isinstance(mesh, trimesh.Trimesh):
        raise TypeError(f"Expected Trimesh for {filename}, got {type(mesh)}")
    mesh.merge_vertices()
    # Simplify in millimetre scale so fast_simplification's float32 QEM thresholds behave cleanly!
    verts_mm = np.asarray(mesh.vertices, dtype=np.float64) * (scale * 1000.0)
    faces = np.asarray(mesh.faces, dtype=np.int32)
    orig_bb = verts_mm.max(0) - verts_mm.min(0)
    max_bb_err_mm = min(2.6, max(1.2, 0.02 * float(orig_bb.max())))

    def _clean_simplify(v_in: np.ndarray, f_in: np.ndarray, tgt: int, agg: float) -> trimesh.Trimesh:
        v_out, f_out = fast_simplification.simplify(
            np.asarray(v_in, dtype=np.float32),
            np.asarray(f_in, dtype=np.int32),
            target_count=tgt,
            agg=agg,
        )
        e1 = v_out[f_out[:, 1]] - v_out[f_out[:, 0]]
        e2 = v_out[f_out[:, 2]] - v_out[f_out[:, 0]]
        area2 = np.linalg.norm(np.cross(e1, e2), axis=1)
        f_out = f_out[area2 > 1e-8]
        return trimesh.Trimesh(vertices=v_out.astype(np.float64), faces=f_out, process=True)

    cur = trimesh.Trimesh(vertices=verts_mm, faces=faces, process=True)
    if len(cur.faces) > target_faces:
        # Pass 1: clean mm-space QEM (gives <0.3 mm error and glassy smooth normals on SDF shells & pads)
        for agg in (5.0, 6.0, 6.8, 7.5):
            if len(cur.faces) <= int(target_faces * 1.45):
                break
            cand = _clean_simplify(cur.vertices, cur.faces, target_faces, agg=agg)
            if (
                len(cand.faces) > 10
                and len(cand.faces) < len(cur.faces)
                and np.max(np.abs(orig_bb - (cand.vertices.max(0) - cand.vertices.min(0)))) <= max_bb_err_mm
            ):
                cur = cand
        # Pass 2: gentle micro-weld ONLY if still >2x target (STEP/Onshape CAD meshes with tiny bolt-hole rings)
        if len(cur.faces) > int(target_faces * 2.0):
            for step_mm, agg in ((0.08, 7.5), (0.20, 8.5), (0.40, 9.5), (0.60, 10.0)):
                if len(cur.faces) <= int(target_faces * 1.45):
                    break
                vq = np.round(verts_mm / step_mm) * step_mm
                nxt = trimesh.Trimesh(vertices=vq, faces=faces, process=False)
                nxt.merge_vertices()
                nxt.update_faces(nxt.nondegenerate_faces())
                if len(nxt.faces) > target_faces:
                    nxt = _clean_simplify(nxt.vertices, nxt.faces, target_faces, agg=agg)
                if (
                    len(nxt.faces) > 10
                    and len(nxt.faces) < len(cur.faces)
                    and np.max(np.abs(orig_bb - (nxt.vertices.max(0) - nxt.vertices.min(0)))) <= max_bb_err_mm
                ):
                    cur = nxt

    # Convert back to metres
    out = trimesh.Trimesh(vertices=np.asarray(cur.vertices, dtype=np.float64) * 0.001, faces=cur.faces, process=True)
    _DECIM_CACHE[key] = out
    return out.copy()


def transform_mesh(mesh: trimesh.Trimesh, T: np.ndarray) -> trimesh.Trimesh:
    m = mesh.copy()
    m.apply_transform(T)
    return m


def merge_and_export(parts: list[trimesh.Trimesh], out_path: Path) -> dict:
    merged = trimesh.util.concatenate(parts) if len(parts) > 1 else parts[0].copy()
    merged.merge_vertices()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    merged.export(out_path, file_type="stl")
    return {
        "file": out_path.name,
        "faces": int(len(merged.faces)),
        "verts": int(len(merged.vertices)),
        "bytes": int(out_path.stat().st_size),
    }


def parse_vec(text: str | None, default: list[float]) -> np.ndarray:
    return np.array([float(x) for x in text.split()], dtype=np.float64) if text else np.array(default, dtype=np.float64)


def parse_asset_meshes(root: ET.Element) -> dict[str, tuple[str, float]]:
    """Return {mesh_name: (stl_filename, uniform_scale)} from <asset>."""
    out: dict[str, tuple[str, float]] = {}
    asset = root.find("asset")
    assert asset is not None
    for el in asset.findall("mesh"):
        name = el.get("name") or Path(el.attrib["file"]).stem
        fn = el.attrib["file"]
        sc_str = el.get("scale")
        scale = float(sc_str.split()[0]) if sc_str else 1.0
        out[name] = (fn, scale)
    return out


def find_body_el(root: ET.Element, name: str) -> ET.Element:
    for b in root.iter("body"):
        if b.get("name") == name:
            return b
    raise KeyError(f"Body {name!r} not found in XML")


# --------------------------------------------------------------------------- kinematics & poses
def compute_3seg_polycoefs(design_json_path: Path) -> dict:
    """Compute degree-4 MuJoCo polycoefs for pip(mcp) and dip(pip) from linkage.Design."""
    dj = json.loads(design_json_path.read_text())
    dz = linkage.Design.from_json(dj)
    psis = np.linspace(np.radians(-30.0), np.radians(95.0), 800)
    sol = dz.solve(psis)
    ok = sol["ok"] & linkage.check_branch(dz, sol)
    mcp, pip, dip = sol["mcp"][ok], sol["pip"][ok], sol["dip"][ok]

    mask = (mcp >= np.radians(-16.0)) & (mcp <= np.radians(90.0))
    m_f, p_f, d_f = mcp[mask], pip[mask], dip[mask]

    # MuJoCo polycoef order: c0 + c1*q + c2*q^2 + c3*q^3 + c4*q^4
    c_pip = np.polyfit(m_f, p_f, 4)[::-1]
    c_dip = np.polyfit(p_f, d_f, 4)[::-1]

    err_pip = float(np.degrees(np.max(np.abs(np.polyval(c_pip[::-1], m_f) - p_f))))
    err_dip = float(np.degrees(np.max(np.abs(np.polyval(c_dip[::-1], p_f) - d_f))))
    return {
        "L1": float(dz.L1) / 1000.0,
        "L2": float(dz.L2) / 1000.0,
        "L3_tip": float(dz.L3t) / 1000.0,
        "tip_z": float(dj["geometry"]["tip"][1]) / 1000.0,
        "pip_of_mcp": [round(float(x), 7) for x in c_pip],
        "dip_of_pip": [round(float(x), 7) for x in c_dip],
        "pip_max_err_deg": round(err_pip, 4),
        "dip_max_err_deg": round(err_dip, 4),
    }


def sample_original_hand(m: mj.MjModel, d: mj.MjData, root: ET.Element, frame_T: dict[int, np.ndarray]) -> dict:
    """Measure thumb ip(mcp) polynomial, thumb slim-mount envelope, and all hand_poses.json poses."""
    b_tprox = "parallel_pin_2_x_16__da4b7ddbe9d803fe3fbc70f2e822b99b_4"
    b_tdist = "parallel_pin_2_x_10__fee063fca0c8b40e46bbc4ffff61d999_4"
    g_tprox = [g for g in find_body_el(root, b_tprox).findall("geom") if g.get("mesh") == "proximal"][0]
    g_tdist = [g for g in find_body_el(root, b_tdist).findall("geom") if g.get("mesh") == "distal"][0]
    T_tprox_cad = H(mat_of(parse_vec(g_tprox.get("quat"), [1, 0, 0, 0])), parse_vec(g_tprox.get("pos"), [0, 0, 0]))
    T_tdist_cad = H(mat_of(parse_vec(g_tdist.get("quat"), [1, 0, 0, 0])), parse_vec(g_tdist.get("pos"), [0, 0, 0]))

    gimbals = {
        1: "std00333_plast_tcb_torx_2_5x8__configuration_copy_of_default",
        2: "std00333_plast_tcb_torx_2_5x8__configuration_copy_of_default_2",
        3: "std00333_plast_tcb_torx_2_5x8__configuration_copy_of_default_3",
        4: "std00333_plast_tcb_torx_2_5x8__configuration_copy_of_default_4",
        5: "std00333_plast_tcb_torx_2_5x8__configuration_copy_of_default_5",
    }
    T_gimbal_cad = {}
    for i, bn in gimbals.items():
        gg = [g for g in find_body_el(root, bn).findall("geom") if g.get("mesh") == "gimbal"][0]
        T_gimbal_cad[i] = H(mat_of(parse_vec(gg.get("quat"), [1, 0, 0, 0])), parse_vec(gg.get("pos"), [0, 0, 0]))

    palm_bid = m.body("r_wrist_interface").id

    def world_T(bid: int) -> np.ndarray:
        return H(d.xmat[bid].reshape(3, 3), d.xpos[bid])

    def measure_digits() -> dict[str, dict[str, float]]:
        Tp = world_T(palm_bid)
        out = {}
        for i, name in [(1, "index"), (2, "middle"), (3, "ring"), (4, "thumb"), (5, "pinky")]:
            Tf = Tp @ frame_T[i]
            Tg = world_T(m.body(gimbals[i]).id) @ T_gimbal_cad[i]
            abd = float(np.degrees(zangle((Hinv(Tf) @ Tg)[:3, :3])))
            if i != 4:
                T1 = world_T(m.body(f"p1_{i}").id)
                T2 = world_T(m.body(f"p2_{i}").id)
                T3 = world_T(m.body(f"p3_{i}").id)
                mcp = float(np.degrees(xangle((Hinv(Tg) @ T1)[:3, :3])))
                pip = float(np.degrees(xangle((Hinv(T1) @ T2)[:3, :3])))
                dip = float(np.degrees(xangle((Hinv(T2) @ T3)[:3, :3])))
                out[name] = {"flex": mcp, "abd": abd, "pip": pip, "dip": dip}
            else:
                T1 = world_T(m.body(b_tprox).id) @ T_tprox_cad
                T2 = world_T(m.body(b_tdist).id) @ T_tdist_cad
                mcp = float(np.degrees(xangle((Hinv(Tg) @ T1)[:3, :3])))
                ip = float(np.degrees(xangle((Hinv(T1) @ T2)[:3, :3])))
                out[name] = {"flex": mcp, "abd": abd, "ip": ip}
        return out

    name_to_idx = {"index": 1, "middle": 2, "ring": 3, "thumb": 4, "pinky": 5}

    def settle(ctrl_map: dict[str, tuple[float, float]], steps: int = 450) -> None:
        mj.mj_resetDataKeyframe(m, d, 0)
        target = d.ctrl.copy()
        for fn, (m1, m2) in ctrl_map.items():
            idx = name_to_idx[fn]
            target[m.actuator(f"finger{idx}_motor1").id] = np.radians(m1)
            target[m.actuator(f"finger{idx}_motor2").id] = np.radians(m2)
        start = d.ctrl.copy()
        ramp = max(1, steps // 2)
        for k in range(steps):
            d.ctrl[:] = start + (target - start) * min(1.0, (k + 1) / ramp)
            mj.mj_step(m, d)
        mj.mj_forward(m, d)

    # 1. Thumb ip(mcp) polynomial
    tm, tip = [], []
    for f_deg in np.linspace(-55.0, 85.0, 29):
        settle({"thumb": (f_deg, -f_deg)}, steps=360)
        res = measure_digits()["thumb"]
        tm.append(np.radians(res["flex"]))
        tip.append(np.radians(res["ip"]))
    c_ip = np.polyfit(tm, tip, 4)[::-1]
    err_ip = float(np.degrees(np.max(np.abs(np.polyval(c_ip[::-1], tm) - tip))))

    # 2. Thumb slim-mount envelope polygon in (flex_deg, abd_deg)
    env = layout.THUMB_ENVELOPE["slim"]
    lo_pts: list[list[float]] = []
    hi_pts: list[list[float]] = []
    for m1, m2_lo, m2_hi in zip(env["m1"], env["m2_min"], env["m2_max"]):
        settle({"thumb": (float(m1), float(m2_lo))}, steps=280)
        r_lo = measure_digits()["thumb"]
        lo_pts.append([round(r_lo["flex"], 3), round(r_lo["abd"], 3)])
        if abs(m2_hi - m2_lo) < 1e-6:
            hi_pts.append(lo_pts[-1])
        else:
            settle({"thumb": (float(m1), float(m2_hi))}, steps=280)
            r_hi = measure_digits()["thumb"]
            hi_pts.append([round(r_hi["flex"], 3), round(r_hi["abd"], 3)])
    # Ordered closed polygon (counter-clockwise / continuous perimeter): lo forward + hi reversed
    poly_pts = lo_pts + list(reversed(hi_pts[1:-1]))

    # 3. Map hand_poses.json into open-chain joint angles (deg)
    raw_poses = json.loads(POSES_JSON.read_text())
    pose_map = {
        "open": "OpenHand",
        "fist": "CloseHand",
        "spread": "SpreadHand",
        "clench": "ClenchHand",
        "point": "Index_Pointing",
        "ok": "Perfect",
        "victory": "Victory",
        "pinch": "Pinched",
        "peace": "Peace",
    }
    mapped_poses: dict[str, dict[str, float]] = {}
    for short_name, src_name in pose_map.items():
        settle(raw_poses[src_name], steps=500)
        res = measure_digits()
        entry: dict[str, float] = {"wrist_flex": 0.0, "wrist_dev": 0.0}
        for fn in ("thumb", "index", "middle", "ring", "pinky"):
            entry[f"{fn}_flex"] = round(res[fn]["flex"], 2)
            entry[f"{fn}_abd"] = round(res[fn]["abd"], 2)
        mapped_poses[short_name] = entry

    # Natural relaxed resting pose (gentle cascade, thumb comfortably inside envelope)
    mapped_poses["rest"] = {
        "wrist_flex": 0.0,
        "wrist_dev": 0.0,
        "thumb_flex": 4.0,
        "thumb_abd": 6.0,
        "index_flex": 18.0,
        "index_abd": 2.0,
        "middle_flex": 22.0,
        "middle_abd": 0.0,
        "ring_flex": 26.0,
        "ring_abd": -2.0,
        "pinky_flex": 30.0,
        "pinky_abd": -4.0,
    }

    return {
        "thumb_ip_of_mcp": [round(float(x), 7) for x in c_ip],
        "thumb_ip_max_err_deg": round(err_ip, 4),
        "thumb_envelope_deg": poly_pts,
        "poses_deg": mapped_poses,
    }


# --------------------------------------------------------------------------- main build
def build() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    # Clean any stale STLs in OUT_DIR
    for old in OUT_DIR.glob("*.stl"):
        old.unlink()

    tree = ET.parse(ROBOT_XML)
    root = tree.getroot()
    asset_meshes = parse_asset_meshes(root)

    m = mj.MjModel.from_xml_path(str(SCENE_XML))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    # Exact neutral wrist (zero flexion & deviation)
    for jn in ("wrist_flexion", "wrist_deviation"):
        d.qpos[m.jnt_qposadr[m.joint(jn).id]] = 0.0
    mj.mj_forward(m, d)

    def body_T(name: str) -> np.ndarray:
        bid = m.body(name).id
        return H(d.xmat[bid].reshape(3, 3), d.xpos[bid])

    def geom_T(gid: int) -> np.ndarray:
        return H(d.geom_xmat[gid].reshape(3, 3), d.geom_xpos[gid])

    # Compute exact world shift so forearm elbow_flange rests at z=0 and wrist gimbal sits at y=0
    fore_bid = m.body("wrist_forearm").id
    ring_bid = m.body("wrist_gimbal_ring").id

    min_z = np.inf
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == fore_bid and m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
            mid = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[mid] : m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            vw = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
            min_z = min(min_z, float(vw[:, 2].min()))

    wrist_world_orig = d.xpos[ring_bid].copy()
    world_shift = np.array([0.0, -wrist_world_orig[1], -min_z], dtype=np.float64)
    # Rotate -90 deg about Z so palm faces -Y (toward viewer), thumb is on +X, fingers point +Z
    # (matches Deskworld's HAND20 studio orientation)
    R_z_m90 = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    T_studio = H(R_z_m90, np.zeros(3)) @ H(np.eye(3), world_shift)
    wrist_pos = (T_studio @ np.r_[wrist_world_orig, 1.0])[:3]  # [0.0, 0.0, ~0.2210]

    # Target body frames (all world-aligned in neutral pose!)
    T_forearm_world = H(np.eye(3), np.zeros(3))
    T_ring_world = H(np.eye(3), wrist_pos)
    T_palm_world = H(np.eye(3), wrist_pos)

    # Exact finger design frames in palm frame (origin = MCP/abd intersection, +y distal, +z dorsal, -x flex)
    palm_el = find_body_el(root, "r_wrist_interface")
    ff1_geoms = [g for g in palm_el.findall("geom") if g.get("mesh") == "finger_frame_1"]
    frame_T_in_rwi: dict[int, np.ndarray] = {}
    finger_frames_in_palm: dict[str, dict] = {}
    T_rwi_studio = T_studio @ body_T("r_wrist_interface")

    for i, fname in [(1, "index"), (2, "middle"), (3, "ring"), (4, "thumb"), (5, "pinky")]:
        s1_el = [s for s in palm_el.findall("site") if s.get("name") == f"closing_1 ({i})_2"][0]
        T_s1 = H(mat_of(parse_vec(s1_el.get("quat"), [1, 0, 0, 0])), parse_vec(s1_el.get("pos"), [0, 0, 0]))
        target_p = (T_s1 @ np.array([0.0, 0.0, -0.0035, 1.0]))[:3]
        best_g = min(ff1_geoms, key=lambda g: np.linalg.norm(parse_vec(g.get("pos"), [0, 0, 0]) - target_p))
        T_f_rwi = H(mat_of(parse_vec(best_g.get("quat"), [1, 0, 0, 0])), parse_vec(best_g.get("pos"), [0, 0, 0]))
        frame_T_in_rwi[i] = T_f_rwi
        T_f_palm = Hinv(T_palm_world) @ T_rwi_studio @ T_f_rwi
        finger_frames_in_palm[fname] = {
            "pos": [round(float(x), 6) for x in T_f_palm[:3, 3]],
            "quat": [round(float(x), 6) for x in quat_of(T_f_palm[:3, :3])],
        }

    # Helper to gather and transform geoms from original XML bodies into a target body frame.
    # IMPORTANT: Use XML <geom pos quat> relative to body_T(bname), NOT d.geom_xpos/xmat,
    # because MuJoCo shifts compiled mesh vertices to their centroid and bakes that offset into geom_xpos!
    def collect_geoms(
        source_body_names: tuple[str, ...],
        mesh_budgets: dict[str, int],
        T_target_world: np.ndarray,
    ) -> list[trimesh.Trimesh]:
        parts = []
        T_inv = Hinv(T_target_world)
        for bname in source_body_names:
            b_el = find_body_el(root, bname)
            T_b_world = body_T(bname)
            for g_el in b_el.findall("geom"):
                mname = g_el.get("mesh")
                if not mname or mname not in mesh_budgets:
                    continue
                fn, scale = asset_meshes[mname]
                tm = load_stl_decimated(fn, scale, mesh_budgets[mname])
                p_g = parse_vec(g_el.get("pos"), [0.0, 0.0, 0.0])
                q_g = parse_vec(g_el.get("quat"), [1.0, 0.0, 0.0, 0.0])
                T_g_in_body = H(mat_of(q_g), p_g)
                T_local = T_inv @ T_studio @ T_b_world @ T_g_in_body
                parts.append(transform_mesh(tm, T_local))
        assert parts, f"No geoms matched for {list(mesh_budgets)}"
        return parts

    manifest: dict[str, dict] = {}

    # 1. Forearm (standing upright on z = 0)
    manifest["forearm_shell"] = merge_and_export(
        collect_geoms(
            ("wrist_forearm",),
            {"wrist_r_forearm_front": 2000, "wrist_r_forearm_back": 2000},
            T_forearm_world,
        ),
        OUT_DIR / "forearm_shell.stl",
    )
    manifest["forearm_frame"] = merge_and_export(
        collect_geoms(
            ("wrist_forearm",),
            {
                "wrist_elbow_flange": 800,
                "wrist_r_wrist_servo_frame": 350,
                "wrist_sts3215_motor1": 220,
                "wrist_sts3215_motor2": 220,
            },
            T_forearm_world,
        ),
        OUT_DIR / "forearm_frame.stl",
    )
    manifest["forearm_metal"] = merge_and_export(
        collect_geoms(("wrist_forearm",), {"wrist_r_wrist_fork": 1000}, T_forearm_world),
        OUT_DIR / "forearm_metal.stl",
    )

    # 2. Wrist gimbal ring
    manifest["wrist_ring_metal"] = merge_and_export(
        collect_geoms(("wrist_gimbal_ring",), {"wrist_wrist_gimbal_ring": 650}, T_ring_world),
        OUT_DIR / "wrist_ring_metal.stl",
    )

    # 3. Palm (internal frame/servos in group 1, removable shells/pad in group 2)
    manifest["palm_metal"] = merge_and_export(
        collect_geoms(("wrist_hand_adapter",), {"wrist_r_wrist_hand_adapter_neck": 850}, T_palm_world),
        OUT_DIR / "palm_metal.stl",
    )
    manifest["palm_frame"] = merge_and_export(
        collect_geoms(
            ("r_wrist_interface",),
            {"r_hand_plate": 1600, "r_wrist_interface": 500, "scs0009": 320},
            T_palm_world,
        ),
        OUT_DIR / "palm_frame.stl",
    )
    manifest["palm_mounts"] = merge_and_export(
        collect_geoms(
            ("r_wrist_interface",),
            {"finger_frame_1": 260, "finger_frame_2": 180},
            T_palm_world,
        ),
        OUT_DIR / "palm_mounts.stl",
    )
    manifest["palm_shell"] = merge_and_export(
        collect_geoms(
            ("r_wrist_interface",),
            {"r_top_shell_5f": 1800, "r_palm_shell_5f": 1800},
            T_palm_world,
        ),
        OUT_DIR / "palm_shell.stl",
    )
    manifest["palm_pad"] = merge_and_export(
        collect_geoms(("r_wrist_interface",), {"r_palm_pad_palm_5f": 1800}, T_palm_world),
        OUT_DIR / "palm_pad.stl",
    )

    # 4. Standard 3-segment phalanges (shared by index, middle, ring)
    std_kin = compute_3seg_polycoefs(CAD_UF / "design.json")
    pk_kin = compute_3seg_polycoefs(CAD_UF / "design_S088.json")

    def export_phalanx(out_name: str, stl_file: str, y_offset_m: float, target_faces: int) -> None:
        tm = load_stl_decimated(stl_file, 0.001, target_faces)
        if abs(y_offset_m) > 0:
            tm = transform_mesh(tm, H(np.eye(3), np.array([0.0, -y_offset_m, 0.0])))
        manifest[out_name] = merge_and_export([tm], OUT_DIR / f"{out_name}.stl")

    # Standard fingers (index, middle, ring)
    export_phalanx("std_p1_shell", "uf_p1_shell.stl", 0.0, 800)
    export_phalanx("std_p1_pad", "uf_p1_pad.stl", 0.0, 800)
    export_phalanx("std_p1_core", "uf_p1.stl", 0.0, 500)

    export_phalanx("std_p2_shell", "uf_p2_shell.stl", std_kin["L1"], 650)
    export_phalanx("std_p2_pad", "uf_p2_pad.stl", std_kin["L1"], 650)
    export_phalanx("std_p2_core", "uf_p2.stl", std_kin["L1"], 400)

    export_phalanx("std_p3_shell", "uf_p3_shell.stl", std_kin["L1"] + std_kin["L2"], 750)
    export_phalanx("std_p3_pad", "uf_p3_pad.stl", std_kin["L1"] + std_kin["L2"], 750)
    export_phalanx("std_p3_core", "uf_p3.stl", std_kin["L1"] + std_kin["L2"], 450)

    # Pinky (x0.88 scaled)
    export_phalanx("pk_p1_shell", "ufpk_p1_shell.stl", 0.0, 750)
    export_phalanx("pk_p1_pad", "ufpk_p1_pad.stl", 0.0, 750)
    export_phalanx("pk_p1_core", "ufpk_p1.stl", 0.0, 450)

    export_phalanx("pk_p2_shell", "ufpk_p2_shell.stl", pk_kin["L1"], 600)
    export_phalanx("pk_p2_pad", "ufpk_p2_pad.stl", pk_kin["L1"], 600)
    export_phalanx("pk_p2_core", "ufpk_p2.stl", pk_kin["L1"], 350)

    export_phalanx("pk_p3_shell", "ufpk_p3_shell.stl", pk_kin["L1"] + pk_kin["L2"], 700)
    export_phalanx("pk_p3_pad", "ufpk_p3_pad.stl", pk_kin["L1"] + pk_kin["L2"], 700)
    export_phalanx("pk_p3_core", "ufpk_p3.stl", pk_kin["L1"] + pk_kin["L2"], 400)

    # Thumb (2-phalanx, IP hinge at y = 52 mm)
    thumb_L1 = 0.052
    export_phalanx("thumb_prox_shell", "thumb_proximal_shell.stl", 0.0, 800)
    export_phalanx("thumb_prox_pad", "thumb_proximal_pad.stl", 0.0, 800)
    export_phalanx("thumb_prox_core", "proximal_slim.stl", 0.0, 500)

    export_phalanx("thumb_dist_shell", "thumb_distal_shell.stl", thumb_L1, 800)
    export_phalanx("thumb_dist_pad", "thumb_distal_pad.stl", thumb_L1, 800)
    export_phalanx("thumb_dist_core", "distal_slim.stl", thumb_L1, 500)

    # Sample thumb linkage, thumb envelope, and all poses directly from original MuJoCo model
    print("Sampling thumb kinematics, envelope, and hand_poses.json from original model...", flush=True)
    sampled = sample_original_hand(m, d, root, frame_T_in_rwi)

    # Joint limits (deg) matching physical ROM of AH_Right_5F_3S_Wrist
    joint_ranges_deg = {
        "wrist_flex": [-60.0, 60.0],
        "wrist_dev": [-25.0, 25.0],
        "thumb_flex": [-12.0, 36.0],
        "thumb_abd": [-8.0, 39.0],
        "index_flex": [-15.0, 90.0],
        "index_abd": [-12.0, 12.0],
        "middle_flex": [-15.0, 90.0],
        "middle_abd": [-12.0, 12.0],
        "ring_flex": [-15.0, 90.0],
        "ring_abd": [-12.0, 12.0],
        "pinky_flex": [-15.0, 90.0],
        "pinky_abd": [-12.0, 12.0],
    }

    meta = {
        "source": "AH_Right_5F_3S_Wrist",
        "world_shift": [round(float(x), 6) for x in world_shift],
        "wrist_pos": [round(float(x), 6) for x in wrist_pos],
        "fingers": finger_frames_in_palm,
        "kinematics": {
            "std": std_kin,
            "pinky": pk_kin,
            "thumb": {
                "L1": thumb_L1,
                "L2_tip": 0.041,
                "ip_of_mcp": sampled["thumb_ip_of_mcp"],
                "ip_max_err_deg": sampled["thumb_ip_max_err_deg"],
                "envelope_deg": sampled["thumb_envelope_deg"],
            },
        },
        "joint_ranges_deg": joint_ranges_deg,
        "poses_deg": sampled["poses_deg"],
        "meshes": manifest,
    }

    (OUT_DIR / "model.json").write_text(json.dumps(meta, indent=2) + "\n")

    total_bytes = sum(v["bytes"] for v in manifest.values()) + (OUT_DIR / "model.json").stat().st_size
    total_faces = sum(v["faces"] for v in manifest.values())
    print(f"Built {len(manifest)} STL meshes + model.json in {OUT_DIR}")
    print(f"Total unique triangles: {total_faces:,}")
    print(f"Total disk size: {total_bytes / (1024 * 1024):.2f} MB ({total_bytes:,} bytes)")
    print(
        f"Linkage fit max errors: std pip={std_kin['pip_max_err_deg']}°, dip={std_kin['dip_max_err_deg']}° | "
        f"pinky pip={pk_kin['pip_max_err_deg']}°, dip={pk_kin['dip_max_err_deg']}° | "
        f"thumb ip={sampled['thumb_ip_max_err_deg']}°"
    )


if __name__ == "__main__":
    build()
