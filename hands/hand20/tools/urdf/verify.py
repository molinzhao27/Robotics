"""Independent physics verification of an exported HAND20 Slim URDF bundle.

Reopens the URDF from an isolated copy outside the development folder using
Pinocchio, MuJoCo, and check_urdf, and compares 20 DOF topology, inertial
positive definiteness, forward kinematics (all 20 joints + 5 fingertip witness
frames), whole-hand mass & COM, and 3-axis + worst-case gravity torques across
all named poses (including the four pinch vectors, hero, and neutral) against
slim.profile and slim.loads.statics.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from slim import profile as P
from slim.loads import ledger, statics

from .export import load_validated_manifest
from .limits import example_cases, validate_pose

G = statics.G
MM_TO_M = 1e-3


def _rotation_error_rad(R1: np.ndarray, R2: np.ndarray) -> float:
    return float(Rotation.from_matrix(R1.T @ R2).magnitude())


def _verify_checksums(bundle_dir: Path) -> int:
    sums_file = bundle_dir / "SHA256SUMS.txt"
    if not sums_file.is_file():
        raise ValueError(f"missing {sums_file}")
    count = 0
    for line in sums_file.read_text().splitlines():
        if not line.strip():
            continue
        expected, rel = line.split("  ", 1)
        target = bundle_dir / rel
        if not target.is_file():
            raise ValueError(f"missing file listed in SHA256SUMS.txt: {rel}")
        actual = hashlib.sha256(target.read_bytes()).hexdigest()
        if actual != expected:
            raise ValueError(f"checksum mismatch for {rel}: {actual} != {expected}")
        count += 1
    return count


def _check_urdf_xml_inertials(urdf_path: Path) -> dict[str, Any]:
    root = ET.parse(urdf_path).getroot()
    checked = {}
    for link in root.findall("link"):
        name = link.attrib["name"]
        inert = link.find("inertial")
        if inert is None:
            continue
        mass = float(inert.find("mass").attrib["value"])
        in_el = inert.find("inertia")
        ixx = float(in_el.attrib["ixx"])
        ixy = float(in_el.attrib["ixy"])
        ixz = float(in_el.attrib["ixz"])
        iyy = float(in_el.attrib["iyy"])
        iyz = float(in_el.attrib["iyz"])
        izz = float(in_el.attrib["izz"])
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=float)
        eigvals = np.linalg.eigvalsh(I)
        if mass <= 0 or np.any(eigvals <= 0) or eigvals[0] + eigvals[1] <= eigvals[2] * (1.0 - 1e-9):
            raise ValueError(f"XML inertial check failed on {name}: mass={mass}, eigvals={eigvals.tolist()}")
        checked[name] = {"mass_kg": mass, "min_eig": float(eigvals[0]), "max_eig": float(eigvals[2])}
    return checked


def _run_check_urdf(urdf_path: Path) -> dict[str, Any]:
    cand = Path(sys.executable).parent / "check_urdf"
    exe = str(cand) if cand.is_file() else shutil.which("check_urdf")
    if not exe:
        return {"available": False, "passed": None, "output": "check_urdf not found"}
    res = subprocess.run([exe, str(urdf_path)], capture_output=True, text=True, timeout=30)
    return {
        "available": True,
        "passed": res.returncode == 0,
        "returncode": res.returncode,
        "stdout": res.stdout.strip(),
        "stderr": res.stderr.strip(),
    }


def _analytical_gravity_3axis(q_deg: dict[str, float], model: ledger.Model) -> dict[str, np.ndarray]:
    """Exact 3-axis holding gravity torque -(a x h) * G for each joint in topological order."""
    out = {}
    for digit in P.DIGITS:
        s = statics.chain(digit, q_deg, model)
        # tau_hold(g) = -((a x h) . g). For g = G * e_k, tau_k = -G * (a x h)_k.
        axh = np.cross(s["a"], s["h"])
        for i, jname in enumerate(s["names"]):
            out[jname] = -G * axh[i]
    return out


def _verify_in_isolated_dir(
    bundle_dir: Path,
    source_manifest_path: Path | None,
    out_dir: Path | None,
) -> dict[str, Any]:
    import mujoco
    import pinocchio as pin

    model_manifest = json.loads((bundle_dir / "model_manifest.json").read_text())
    urdf_path = bundle_dir / model_manifest["urdf_file"]
    if not urdf_path.is_file():
        raise ValueError(f"missing URDF file {urdf_path}")

    checksum_count = _verify_checksums(bundle_dir)
    xml_inertials = _check_urdf_xml_inertials(urdf_path)
    check_urdf_res = _run_check_urdf(urdf_path)
    if check_urdf_res["available"] and not check_urdf_res["passed"]:
        raise ValueError(f"check_urdf failed: {check_urdf_res['stderr']}")

    # Reference ledger model (either from source Slim manifest or reconstructed from model_manifest)
    if source_manifest_path is not None:
        _, ref_model, _, _ = load_validated_manifest(source_manifest_path, allow_partial=True, live=False)
    else:
        links_ref = {
            k: (v["mass_kg"], np.array(v["com_m"], dtype=float))
            for k, v in model_manifest["links"].items()
        }
        rotors_ref = {j: (0.0, np.zeros(3)) for j in P.JOINTS}
        tips_ref = {d: {"end": 0.0, "palmar": 0.0} for d in P.DIGITS}
        ref_model = ledger.Model(links_ref, rotors_ref, {}, {}, tips_ref, [], model_manifest["has_electronics"])

    # Load into Pinocchio
    pm = pin.buildModelFromUrdf(str(urdf_path))
    pd = pm.createData()
    pin_joints = [pm.names[i] for i in range(1, pm.njoints)]
    if pm.nq != 20 or pm.nv != 20:
        raise ValueError(f"Pinocchio expected 20 DOF, got nq={pm.nq}, nv={pm.nv}")
    if set(pin_joints) != set(P.JOINTS):
        raise ValueError(f"Pinocchio joint names mismatch: {pin_joints}")
    pin_idx = {name: i for i, name in enumerate(pin_joints)}

    # Verify Pinocchio joint limits and link inertia positive definiteness
    for j in P.joints():
        i = pin_idx[j.name]
        lo_rad, hi_rad = math.radians(j.limits[0]), math.radians(j.limits[1])
        if abs(pm.lowerPositionLimit[i] - lo_rad) > 1e-7 or abs(pm.upperPositionLimit[i] - hi_rad) > 1e-7:
            raise ValueError(f"Pinocchio limit mismatch on {j.name}")
    for jid in range(1, pm.njoints):
        inert = pm.inertias[jid]
        eigs = np.linalg.eigvalsh(inert.inertia)
        if inert.mass <= 0 or np.any(eigs <= 0):
            raise ValueError(f"Pinocchio non-PD inertia on {pm.names[jid]}: {eigs}")

    # Load into MuJoCo
    mm = mujoco.MjModel.from_xml_path(str(urdf_path))
    md = mujoco.MjData(mm)
    mj_joints = [mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(mm.njnt)]
    if mm.nq != 20 or mm.nv != 20 or mm.njnt != 20:
        raise ValueError(f"MuJoCo expected 20 DOF, got nq={mm.nq}, nv={mm.nv}, njnt={mm.njnt}")
    if set(mj_joints) != set(P.JOINTS):
        raise ValueError(f"MuJoCo joint names mismatch: {mj_joints}")
    mj_idx = {name: i for i, name in enumerate(mj_joints)}

    for j in P.joints():
        i = mj_idx[j.name]
        lo_rad, hi_rad = math.radians(j.limits[0]), math.radians(j.limits[1])
        if abs(mm.jnt_range[i, 0] - lo_rad) > 1e-7 or abs(mm.jnt_range[i, 1] - hi_rad) > 1e-7:
            raise ValueError(f"MuJoCo limit mismatch on {j.name}")

    # Verify all 12 named poses + reach + hook
    eval_poses = {**P.POSES, "reach": statics.POSES["reach"], "hook": statics.POSES["hook"]}
    fk_rows = []
    com_rows = []
    grav_rows = []

    max_pin_fk_pos_m = 0.0
    max_pin_fk_rot_rad = 0.0
    max_mj_fk_pos_m = 0.0
    max_mj_fk_rot_rad = 0.0
    max_pin_tip_pos_m = 0.0
    max_mj_tip_pos_m = 0.0
    max_pin_com_err_m = 0.0
    max_mj_com_err_m = 0.0
    max_pin_grav_err_Nm = 0.0
    max_mj_grav_err_Nm = 0.0
    max_worst_grav_pin_err_Nm = 0.0
    max_worst_grav_mj_err_Nm = 0.0

    ref_total_mass = sum(m for m, _ in ref_model.links.values())
    mj_total_mass = float(np.sum(mm.body_mass[1:]))
    pin_total_mass = float(sum(pm.inertias[i].mass for i in range(1, pm.njoints)) + pm.inertias[0].mass)
    # Note: Pinocchio merges root link 'palm' inertia into universe (inertias[0]) when fixed base!
    # Check total mass agreement
    pin_mass_err_kg = abs(pin_total_mass - ref_total_mass)
    mj_mass_err_kg = abs(mj_total_mass - ref_total_mass)

    for pose_name, q_deg in eval_poses.items():
        # Coupled-limit check
        pchk = validate_pose(q_deg, units="deg")
        if not pchk.ok:
            raise ValueError(f"Named pose {pose_name!r} failed motion_warnings: {pchk.warnings}")

        F_ref = P.frames(q_deg)
        tips_ref = P.tips(q_deg)
        ref_com = (
            sum(
                m * statics.world(F_ref[link], c)
                for link, (m, c) in ref_model.links.items()
            )
            / ref_total_mass
        )

        # Pinocchio FK
        q_pin = np.array([math.radians(q_deg[name]) for name in pin_joints], dtype=float)
        pin.forwardKinematics(pm, pd, q_pin)
        pin.updateFramePlacements(pm, pd)

        # MuJoCo FK
        md.qpos[:] = [math.radians(q_deg[name]) for name in mj_joints]
        md.qvel[:] = 0.0
        md.qacc[:] = 0.0
        mujoco.mj_forward(mm, md)

        # Compare all 20 joint frames
        for j in P.joints():
            T_ref = F_ref[j.name]
            p_ref = T_ref[:3, 3] * MM_TO_M
            R_ref = T_ref[:3, :3]

            fid = pm.getFrameId(j.name, pin.BODY)
            p_pin = pd.oMf[fid].translation
            R_pin = pd.oMf[fid].rotation
            e_pin_pos = float(np.linalg.norm(p_pin - p_ref))
            e_pin_rot = _rotation_error_rad(R_pin, R_ref)

            bid = mujoco.mj_name2id(mm, mujoco.mjtObj.mjOBJ_BODY, j.name)
            p_mj = md.xpos[bid]
            R_mj = md.xmat[bid].reshape(3, 3)
            e_mj_pos = float(np.linalg.norm(p_mj - p_ref))
            e_mj_rot = _rotation_error_rad(R_mj, R_ref)

            max_pin_fk_pos_m = max(max_pin_fk_pos_m, e_pin_pos)
            max_pin_fk_rot_rad = max(max_pin_fk_rot_rad, e_pin_rot)
            max_mj_fk_pos_m = max(max_mj_fk_pos_m, e_mj_pos)
            max_mj_fk_rot_rad = max(max_mj_fk_rot_rad, e_mj_rot)

            fk_rows.append(
                {
                    "pose": pose_name,
                    "frame": j.name,
                    "kind": "joint_link",
                    "pin_pos_err_m": e_pin_pos,
                    "pin_rot_err_rad": e_pin_rot,
                    "mj_pos_err_m": e_mj_pos,
                    "mj_rot_err_rad": e_mj_rot,
                }
            )

        # Compare all 5 fingertip witness frames
        for digit in P.DIGITS:
            wname = f"{digit}_tip_skin"
            p_ref = tips_ref[digit] * MM_TO_M
            fid = pm.getFrameId(wname, pin.BODY)
            e_pin_pos = float(np.linalg.norm(pd.oMf[fid].translation - p_ref))
            bid = mujoco.mj_name2id(mm, mujoco.mjtObj.mjOBJ_BODY, wname)
            e_mj_pos = float(np.linalg.norm(md.xpos[bid] - p_ref))
            max_pin_tip_pos_m = max(max_pin_tip_pos_m, e_pin_pos)
            max_mj_tip_pos_m = max(max_mj_tip_pos_m, e_mj_pos)
            fk_rows.append(
                {
                    "pose": pose_name,
                    "frame": wname,
                    "kind": "tip_witness",
                    "pin_pos_err_m": e_pin_pos,
                    "pin_rot_err_rad": 0.0,
                    "mj_pos_err_m": e_mj_pos,
                    "mj_rot_err_rad": 0.0,
                }
            )

        # Whole-hand COM comparison (including fixed palm!)
        # Pinocchio centerOfMass excludes universe (palm), so combine universe inertia[0] + moving COM:
        moving_mass = float(sum(pm.inertias[i].mass for i in range(1, pm.njoints)))
        moving_com = pin.centerOfMass(pm, pd, q_pin)
        palm_inert = pm.inertias[0]
        pin_com = (palm_inert.mass * palm_inert.lever + moving_mass * moving_com) / pin_total_mass
        mj_com = (
            sum(mm.body_mass[b] * md.xipos[b] for b in range(1, mm.nbody)) / mj_total_mass
        )
        e_pin_com = float(np.linalg.norm(pin_com - ref_com))
        e_mj_com = float(np.linalg.norm(mj_com - ref_com))
        max_pin_com_err_m = max(max_pin_com_err_m, e_pin_com)
        max_mj_com_err_m = max(max_mj_com_err_m, e_mj_com)
        com_rows.append(
            {
                "pose": pose_name,
                "ref_mass_g": ref_total_mass * 1000.0,
                "ref_com_x_mm": ref_com[0] * 1000.0,
                "ref_com_y_mm": ref_com[1] * 1000.0,
                "ref_com_z_mm": ref_com[2] * 1000.0,
                "pin_com_err_m": e_pin_com,
                "mj_com_err_m": e_mj_com,
            }
        )

        # 3-axis and worst-case gravity torque comparison
        ref_tau_3 = _analytical_gravity_3axis(q_deg, ref_model)
        pin_tau_mat = np.zeros((len(pin_joints), 3), dtype=float)
        mj_tau_mat = np.zeros((len(mj_joints), 3), dtype=float)
        for ax in range(3):
            g_vec = np.zeros(3, dtype=float)
            g_vec[ax] = G
            pm.gravity.linear = g_vec
            pin_tau_mat[:, ax] = pin.computeGeneralizedGravity(pm, pd, q_pin)

            mm.opt.gravity[:] = g_vec
            md.qpos[:] = [math.radians(q_deg[name]) for name in mj_joints]
            md.qvel[:] = 0.0
            md.qacc[:] = 0.0
            mujoco.mj_forward(mm, md)
            mj_tau_mat[:, ax] = md.qfrc_bias[:]

        for j in P.joints():
            ref_v = ref_tau_3[j.name]
            pin_v = pin_tau_mat[pin_idx[j.name]]
            mj_v = mj_tau_mat[mj_idx[j.name]]
            e_pin = float(np.max(np.abs(pin_v - ref_v)))
            e_mj = float(np.max(np.abs(mj_v - ref_v)))
            ref_worst = float(np.linalg.norm(ref_v))
            pin_worst = float(np.linalg.norm(pin_v))
            mj_worst = float(np.linalg.norm(mj_v))
            e_w_pin = abs(pin_worst - ref_worst)
            e_w_mj = abs(mj_worst - ref_worst)

            max_pin_grav_err_Nm = max(max_pin_grav_err_Nm, e_pin)
            max_mj_grav_err_Nm = max(max_mj_grav_err_Nm, e_mj)
            max_worst_grav_pin_err_Nm = max(max_worst_grav_pin_err_Nm, e_w_pin)
            max_worst_grav_mj_err_Nm = max(max_worst_grav_mj_err_Nm, e_w_mj)

            grav_rows.append(
                {
                    "pose": pose_name,
                    "joint": j.name,
                    "ref_worst_Nm": ref_worst,
                    "pin_worst_Nm": pin_worst,
                    "mj_worst_Nm": mj_worst,
                    "pin_max_axis_err_Nm": e_pin,
                    "mj_max_axis_err_Nm": e_mj,
                }
            )

    # Restore default gravity
    mm.opt.gravity[:] = [0.0, 0.0, -G]

    # Coupled limit regression examples
    coupled_examples = example_cases()
    passing_examples_ok = all(
        v["ok"] for k, v in coupled_examples.items() if k.startswith("pass_")
    )
    failing_examples_caught = all(
        (not v["ok"] and len(v["warnings"]) > 0)
        for k, v in coupled_examples.items()
        if k.startswith("fail_")
    )

    report = {
        "reopened_outside_dev_dir": str(bundle_dir),
        "scope": model_manifest["scope"],
        "has_electronics": model_manifest["has_electronics"],
        "checksum_files_verified": checksum_count,
        "check_urdf": check_urdf_res,
        "dof": {"expected": 20, "pinocchio": int(pm.nq), "mujoco": int(mm.nq)},
        "mass_kg": {
            "ref": ref_total_mass,
            "pinocchio": pin_total_mass,
            "mujoco": mj_total_mass,
            "pin_err_kg": pin_mass_err_kg,
            "mj_err_kg": mj_mass_err_kg,
        },
        "xml_inertial_links_positive_definite": len(xml_inertials),
        "poses_verified": list(eval_poses.keys()),
        "max_errors": {
            "pin_fk_pos_m": max_pin_fk_pos_m,
            "pin_fk_rot_rad": max_pin_fk_rot_rad,
            "mj_fk_pos_m": max_mj_fk_pos_m,
            "mj_fk_rot_rad": max_mj_fk_rot_rad,
            "pin_tip_pos_m": max_pin_tip_pos_m,
            "mj_tip_pos_m": max_mj_tip_pos_m,
            "pin_com_err_m": max_pin_com_err_m,
            "mj_com_err_m": max_mj_com_err_m,
            "pin_gravity_3axis_Nm": max_pin_grav_err_Nm,
            "mj_gravity_3axis_Nm": max_mj_grav_err_Nm,
            "pin_gravity_worst_Nm": max_worst_grav_pin_err_Nm,
            "mj_gravity_worst_Nm": max_worst_grav_mj_err_Nm,
        },
        "coupled_limit_examples": {
            "passing_examples_ok": passing_examples_ok,
            "failing_examples_caught": failing_examples_caught,
            "cases": coupled_examples,
        },
        "all_checks_passed": (
            (check_urdf_res["passed"] is not False)
            and pm.nq == 20
            and mm.nq == 20
            and pin_mass_err_kg < 1e-9
            and mj_mass_err_kg < 1e-9
            and max_pin_fk_pos_m < 1e-6
            and max_pin_fk_rot_rad < 1e-6
            and max_mj_fk_pos_m < 1e-6
            and max_mj_fk_rot_rad < 1e-6
            and max_pin_tip_pos_m < 1e-6
            and max_mj_tip_pos_m < 1e-6
            and max_pin_com_err_m < 1e-6
            and max_mj_com_err_m < 1e-6
            and max_pin_grav_err_Nm < 1e-6
            and max_mj_grav_err_Nm < 1e-6
            and passing_examples_ok
            and failing_examples_caught
        ),
    }

    if out_dir is not None:
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "verification_report.json").write_text(json.dumps(report, indent=2) + "\n")
        for fname, rows in (
            ("fk_comparison.csv", fk_rows),
            ("com_comparison.csv", com_rows),
            ("gravity_comparison.csv", grav_rows),
        ):
            with (out_dir / fname).open("w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()), lineterminator="\n")
                w.writeheader()
                w.writerows(rows)

    if not report["all_checks_passed"]:
        raise RuntimeError(f"URDF verification failed tolerances: {json.dumps(report['max_errors'], indent=2)}")
    return report


def verify_urdf(
    urdf_dir: str | Path,
    *,
    source_manifest: str | Path | None = None,
    out_dir: str | Path | None = None,
    reopen_outside_dev: bool = True,
) -> dict[str, Any]:
    """Verify an exported URDF directory, copying it outside the dev tree first if requested."""
    urdf_dir = Path(urdf_dir).resolve()
    src_m = Path(source_manifest).resolve() if source_manifest is not None else None
    out_p = Path(out_dir).resolve() if out_dir is not None else None

    if reopen_outside_dev:
        with tempfile.TemporaryDirectory(prefix="hand20_urdf_reopen_") as tmp:
            isolated = Path(tmp) / "bundle"
            shutil.copytree(urdf_dir, isolated)
            return _verify_in_isolated_dir(isolated, src_m, out_p)
    return _verify_in_isolated_dir(urdf_dir, src_m, out_p)
