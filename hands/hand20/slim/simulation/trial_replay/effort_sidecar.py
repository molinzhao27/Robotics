"""Optional full-rate (1000 Hz) actuator effort sidecar for HAND20 Slim trial_replay (v0.2).

Additive, disabled-by-default instrumentation ONLY:
  - Calls unmodified `slim.simulation.trial_replay.recorder.record_trial(...)` verbatim.
  - Preserves standard `hand20.slim.trial_replay.v0.2` output bit-for-bit.
  - Emits a separate compact JSON / JSON.gz sidecar containing signed post-cap actuator torque
    (N*m) for all 20 joints at every solver step (~4550 steps), timestamps, genuine MuJoCo PD
    pre-cap commands (when powered), torque caps, clip counts, and exact provenance hashes
    binding the sidecar to its matching v0.2 replay JSON.
  - Contains ZERO thermal, electrical current, winding temperature, or hardware-rating models.
  - Never labeled eligible or publishable (`eligible_or_publishable: false`, `publishable: false`).

CLI usage (drop-in wrapper around recorder.py; sidecar disabled unless --effort-sidecar is set):
    python -m slim.simulation.trial_replay.effort_sidecar \
        --manifest <strict/manifest.json> \
        --grasps slim/simulation/grasps_plate.json \
        --trial sphere --case-label plate_smoke \
        --fps 30 --out out/trial.replay.json \
        --effort-sidecar out/trial.effort.json.gz
"""
from __future__ import annotations

import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import numpy as np

from .. import audit as audits, inertia, replay, rig as rigs
from ..grasp import CLOSE, PRELOAD, RELEASE_END, RELEASE_START, _ramp, load, shifted
from ..rig import SERVO
from . import recorder

SCHEMA = "hand20.slim.trial_effort_sidecar.v0.1"


def _compute_pre_cap_pd_cmd(
    v: dict,
    trial,
    *,
    release: bool = False,
    unpowered: bool = False,
) -> tuple[np.ndarray | None, list[float], list[float]]:
    """Reconstruct exact MuJoCo position-actuator pre-cap PD torque: kp*(ctrl - q) - kv*qvel."""
    kp = float(SERVO["kp_Nm_rad"])
    kv = float(SERVO["kv_Nm_s_rad"])
    kp_vec = [kp] * 20
    kv_vec = [kv] * 20
    if unpowered:
        return None, kp_vec, kv_vec
    t = np.asarray(v["t"], dtype=float)
    q = np.asarray(v["q"], dtype=float)
    speed = np.asarray(v["speed"], dtype=float)
    pre = np.deg2rad(np.ravel(trial.pre))
    grip = np.deg2rad(np.ravel(trial.grip))
    close_f = _ramp(t, CLOSE, PRELOAD)
    if release:
        close_f = close_f * (1.0 - _ramp(t, RELEASE_START, RELEASE_END))
    targets = pre + close_f[:, None] * (grip - pre)
    pre_cap = kp * (targets - q) - kv * speed
    return pre_cap, kp_vec, kv_vec


def build_effort_sidecar(
    replay_doc: dict,
    v: dict,
    trial,
    *,
    replay_bytes: bytes,
    replay_file: str | None = None,
    release: bool = False,
    unpowered: bool = False,
    round_digits: int = 6,
) -> dict:
    """Build compact full-rate 20-joint actuator effort sidecar tied to an exact v0.2 replay."""
    t = np.asarray(v["t"], dtype=float)
    torque = np.asarray(v["torque"], dtype=float)
    if torque.ndim != 2 or torque.shape[1] != 20 or len(t) != torque.shape[0]:
        raise ValueError(f"Expected torque shape (N, 20) matching t (N,), got {torque.shape} vs {t.shape}")

    steps = int(torque.shape[0])
    joint_names = list(replay_doc["commanded"]["joint_names"])
    if len(joint_names) != 20:
        raise ValueError(f"Expected 20 joint names in replay_doc, got {len(joint_names)}")

    cap = float(replay_doc["simulation_config"]["torque_cap_Nm"])
    caps = [cap] * 20
    pre_cap, kp_vec, kv_vec = _compute_pre_cap_pd_cmd(v, trial, release=release, unpowered=unpowered)

    # Clip detection: post-cap torque within 1e-8 of +/- cap (matching recorder.py `at_cap` criterion)
    clipped_mask = np.abs(torque) >= (cap - 1e-8)
    clip_counts = clipped_mask.sum(axis=0)
    any_clipped_steps = int(clipped_mask.any(axis=1).sum())

    # Verify genuine pre-cap PD command matches MuJoCo post-cap clamp (report exact residual)
    clamp_max_err = None
    if pre_cap is not None:
        clamp_max_err = round(float(np.max(np.abs(np.clip(pre_cap, -cap, cap) - torque))), 9)

    per_joint = {}
    for j_idx, jname in enumerate(joint_names):
        col = torque[:, j_idx]
        c_cnt = int(clip_counts[j_idx])
        entry = {
            "cap_Nm": cap,
            "clip_steps": c_cnt,
            "clip_fraction": round(c_cnt / steps, 6) if steps else 0.0,
            "min_torque_Nm": round(float(col.min()), 6),
            "max_torque_Nm": round(float(col.max()), 6),
            "peak_abs_torque_Nm": round(float(np.abs(col).max()), 6),
            "rms_torque_Nm": round(float(np.sqrt(np.mean(col * col))), 6),
        }
        if pre_cap is not None:
            entry["peak_abs_pre_cap_cmd_Nm"] = round(float(np.abs(pre_cap[:, j_idx]).max()), 6)
        per_joint[jname] = entry

    prov_src = dict(replay_doc["provenance"].get("sha256") or {})
    sidecar_py = Path(__file__).resolve()
    if sidecar_py.is_file():
        prov_src["effort_sidecar_py"] = sha256(sidecar_py.read_bytes()).hexdigest()

    sim_cfg = replay_doc["simulation_config"]
    sidecar = {
        "schema": SCHEMA,
        "qualification": "simulation_instrumentation_only",
        "eligible_or_publishable": False,
        "publishable": False,
        "controller_or_hardware_claim": False,
        "thermal_or_current_model": None,
        "note": (
            "Optional full-rate MuJoCo actuator effort sidecar only. NOT eligible or publishable. "
            "Contains NO thermal, electrical current, winding temperature, or hardware-qualification data."
        ),
        "provenance": {
            "replay_schema": replay_doc["schema"],
            "replay_file": Path(replay_file).name if replay_file else None,
            "replay_sha256": sha256(replay_bytes).hexdigest(),
            "rig": replay_doc["provenance"].get("rig"),
            "geometry_id": replay_doc["provenance"].get("geometry_id"),
            "mujoco_version": replay_doc["provenance"].get("mujoco_version"),
            "variant": replay_doc["provenance"].get("variant"),
            "manifest_sha256": replay_doc["provenance"].get("manifest_sha256"),
            "skeleton_sha256": replay_doc["provenance"].get("skeleton_sha256"),
            "source_sha256": prov_src,
        },
        "trial": {
            "name": replay_doc["trial"]["name"],
            "case": replay_doc["trial"]["case"],
            "dt_s": float(sim_cfg["dt_s"]),
            "duration_s": float(sim_cfg["duration_s"]),
            "steps": steps,
            "unpowered": bool(sim_cfg["unpowered"]),
            "release": bool(sim_cfg["release"]),
            "phases": sim_cfg["phases"],
        },
        "actuators": {
            "count": 20,
            "joint_names": joint_names,
            "units": {
                "t_s": "s",
                "torque_Nm": "N*m",
                "pre_cap_cmd_Nm": "N*m",
                "cap_Nm": "N*m",
            },
            "torque_cap_Nm": caps,
            "pre_cap_cmd_available": pre_cap is not None,
            "pre_cap_cmd_definition": (
                "kp * (ctrl_rad - q_rad) - kv * qvel_rad_s (MuJoCo position actuator affine PD law before forcerange clamp)"
                if pre_cap is not None
                else None
            ),
            "pre_cap_clamp_max_err_Nm": clamp_max_err,
            "kp_Nm_rad": kp_vec,
            "kv_Nm_s_rad": kv_vec,
        },
        "summary": {
            "total_steps": steps,
            "total_joint_step_clips": int(clip_counts.sum()),
            "any_joint_clipped_steps": any_clipped_steps,
            "per_joint": per_joint,
        },
        "series": {
            "t_s": np.round(t, 6).tolist(),
            "torque_Nm": np.round(torque, round_digits).tolist(),
            "pre_cap_cmd_Nm": np.round(pre_cap, round_digits).tolist() if pre_cap is not None else None,
        },
    }
    return sidecar


def write_effort_sidecar(sidecar: dict, out_path: Path) -> Path:
    """Write compact JSON (or gzipped JSON when suffix is .gz)."""
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    raw = (json.dumps(sidecar, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")
    if out_path.suffix == ".gz":
        with gzip.GzipFile(filename="", mode="wb", fileobj=out_path.open("wb"), mtime=0) as gz:
            gz.write(raw)
    else:
        out_path.write_bytes(raw)
    return out_path


def read_effort_sidecar(path: Path) -> dict:
    path = Path(path)
    if path.suffix == ".gz":
        with gzip.open(path, "rb") as fh:
            return json.loads(fh.read().decode("utf-8"))
    return json.loads(path.read_text(encoding="utf-8"))


def verify_effort_sidecar(sidecar: dict, replay_doc: dict, replay_bytes: bytes) -> dict:
    """Independently verify sidecar integrity, provenance binding, and parity with v0.2 replay."""
    errors: list[str] = []
    if sidecar.get("schema") != SCHEMA:
        errors.append(f"bad_schema:{sidecar.get('schema')}")
    if sidecar.get("eligible_or_publishable") is not False or sidecar.get("publishable") is not False:
        errors.append("must_not_be_eligible_or_publishable")
    if sidecar.get("thermal_or_current_model") is not None:
        errors.append("fictitious_thermal_or_current_model_not_allowed")

    want_sha = sha256(replay_bytes).hexdigest()
    got_sha = (sidecar.get("provenance") or {}).get("replay_sha256")
    if got_sha != want_sha:
        errors.append(f"replay_sha256_mismatch:{got_sha}!={want_sha}")

    exp_steps = int(replay_doc["simulation_config"]["solver_steps_instrumented"])
    t_s = sidecar["series"]["t_s"]
    torque = np.asarray(sidecar["series"]["torque_Nm"], dtype=float)
    if len(t_s) != exp_steps or torque.shape != (exp_steps, 20):
        errors.append(f"shape_mismatch:t={len(t_s)},torque={torque.shape},expected=({exp_steps},20)")

    if sidecar["actuators"]["joint_names"] != replay_doc["commanded"]["joint_names"]:
        errors.append("joint_names_mismatch")

    # Verify v0.2 frame peak_torque_Nm parity at every captured frame
    max_frame_peak_err = 0.0
    if len(t_s) == exp_steps and torque.shape == (exp_steps, 20):
        for fr in replay_doc["frames"]:
            st = int(fr["step"])
            pk_sidecar = float(np.abs(torque[st]).max())
            max_frame_peak_err = max(max_frame_peak_err, abs(pk_sidecar - float(fr["peak_torque_Nm"])))
        if max_frame_peak_err > 1e-4:
            errors.append(f"frame_peak_torque_mismatch:{max_frame_peak_err:.6f}")

    return {
        "passed": len(errors) == 0,
        "errors": errors,
        "steps": len(t_s),
        "max_frame_peak_torque_err_Nm": round(max_frame_peak_err, 7),
        "replay_sha256_match": (got_sha == want_sha),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--grasps", type=Path, required=True)
    p.add_argument("--trial", required=True, choices=("cylinder", "lateral", "sphere", "sphere_side"))
    p.add_argument("--case-label", default="nominal")
    p.add_argument("--up-mm", type=float, default=0.0)
    p.add_argument("--along-mm", type=float, default=0.0)
    p.add_argument("--depth-mm", type=float, default=0.0)
    p.add_argument("--fps", type=int, default=30, choices=recorder.SUPPORTED_FPS)
    p.add_argument("--mu", type=float, default=None)
    p.add_argument("--soft-mu", type=float, default=None)
    p.add_argument("--release", action="store_true")
    p.add_argument("--unpowered", action="store_true")
    p.add_argument("--out", type=Path, required=True, help="Standard v0.2 replay JSON output path")
    p.add_argument(
        "--effort-sidecar",
        type=Path,
        default=None,
        help="Optional full-rate effort sidecar output (.json.gz or .json); DISABLED by default",
    )
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.manifest, provisional=False)
    minfo = recorder._validate_manifest_header(args.manifest, data)
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    tr = {t.name: t for t in load(rig, args.grasps)}[args.trial]
    if any(abs(x) > 0.0 for x in (args.up_mm, args.along_mm, args.depth_mm)):
        tr = shifted(tr, up=args.up_mm, along=args.along_mm, depth=args.depth_mm)

    # Always publishable=False for unrated effort instrumentation runs
    doc, v = recorder.record_trial(
        rig, inert, data, tr, fps=args.fps, mu=args.mu, soft_mu=args.soft_mu,
        release=args.release, unpowered=args.unpowered, cad=cad, solids=solids,
        manifest_path=args.manifest, grasps_path=args.grasps, manifest_info=minfo,
        case_label=args.case_label, publishable=False,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    replay_bytes = (json.dumps(doc, indent=2, allow_nan=False) + "\n").encode("utf-8")
    args.out.write_bytes(replay_bytes)

    sidecar_msg = "sidecar=disabled"
    if args.effort_sidecar is not None:
        sc_doc = build_effort_sidecar(
            doc, v, tr, replay_bytes=replay_bytes, replay_file=args.out.name,
            release=args.release, unpowered=args.unpowered,
        )
        write_effort_sidecar(sc_doc, args.effort_sidecar)
        chk = verify_effort_sidecar(read_effort_sidecar(args.effort_sidecar), doc, replay_bytes)
        if not chk["passed"]:
            raise RuntimeError(f"Effort sidecar self-verification failed: {chk['errors']}")
        sidecar_msg = (
            f"sidecar={args.effort_sidecar.name} ({args.effort_sidecar.stat().st_size // 1024} KB, "
            f"steps={chk['steps']}, clips={sc_doc['summary']['total_joint_step_clips']}, "
            f"clamp_err={sc_doc['actuators']['pre_cap_clamp_max_err_Nm']}Nm)"
        )

    wp = doc["verdict"]["whole_pickup"]
    print(
        f"EFFORT_REPLAY {args.trial}/{args.case_label} in {monotonic() - t0:.2f}s | "
        f"whole_pickup={wp['whole_pickup_class']} | {sidecar_msg}",
        flush=True,
    )


if __name__ == "__main__":
    main()
