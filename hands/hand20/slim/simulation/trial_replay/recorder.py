"""Portable, opt-in technical replay recorder with full-step whole-pickup auditing (v0.2).

Records TRUE evaluated MuJoCo states (30 or 60 fps, zero interpolation/smoothing/warps) while
instrumenting EVERY solver step (1000 Hz) for the independent whole-pickup verdict. Preserves
historical lift-only (`t >= RAISE`) measurements clearly labeled alongside whole-pickup metrics.

    python -m slim.simulation.trial_replay.recorder \
        --manifest <strict/manifest.json> \
        --grasps slim/simulation/grasps_plate.json \
        --trial lateral --depth-mm -2.0 --fps 30 \
        --out <out_dir>/lateral_depth_m2.replay.json
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import mujoco as mj
import numpy as np

from .. import audit as audits, grasp, inertia, replay, rig as rigs, score
from ..comparative import clean_grasp_verdict
from ..grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, _shake, compiled, load, placement, shifted,
)
from ..rig import CONTACT, HERE, MM, SERVO
from ..tips_only.compare import classify_tips_only_verdict
from .whole_pickup import StepContactAccumulator, evaluate_whole_pickup

SCHEMA = "hand20.slim.trial_replay.v0.2"
SUPPORTED_SHAPES = frozenset(("sphere", "cylinder", "box"))
SUPPORTED_FPS = (30, 60)


def phase_at(t_s: float, *, release: bool = False) -> str:
    if t_s < START:
        return "settle"
    if t_s < CLOSE:
        return "approach"
    if t_s < PRELOAD:
        return "close"
    if t_s < RAISE:
        return "preload"
    if t_s < HOLD:
        return "raise"
    if release and RELEASE_START <= t_s < RELEASE_END:
        return "release"
    if release and t_s >= RELEASE_END:
        return "post_release"
    return "hold"


def _sha256_file(path: Path | None) -> str | None:
    return sha256(path.read_bytes()).hexdigest() if (path and path.is_file()) else None


def _source_sha256(manifest_path: Path | None, grasps_path: Path | None) -> dict[str, str]:
    sim_dir = Path(HERE)
    tr_dir = Path(__file__).resolve().parent
    items = {
        "manifest_json": manifest_path,
        "grasps_json": grasps_path or (sim_dir / "grasps.json"),
        "assumptions_json": sim_dir / "assumptions.json",
        "grasp_py": sim_dir / "grasp.py",
        "score_py": sim_dir / "score.py",
        "audit_py": sim_dir / "audit.py",
        "replay_py": sim_dir / "replay.py",
        "comparative_py": sim_dir / "comparative.py",
        "recorder_py": tr_dir / "recorder.py",
        "whole_pickup_py": tr_dir / "whole_pickup.py",
    }
    return {k: h for k, p in items.items() if (h := _sha256_file(p)) is not None}


def _validate_manifest_header(manifest_path: Path, data: dict) -> dict:
    raw = json.loads(manifest_path.read_text())
    if raw.get("diagnostic"):
        raise ValueError("Diagnostic manifest refused for technical replay")
    if raw.get("errors"):
        raise ValueError(f"Manifest has errors: {raw['errors']}")
    if raw.get("pose") != "neutral":
        raise ValueError(f"Replay requires neutral export manifest, got pose={raw.get('pose')!r}")
    return dict(
        variant=str(data["variant"]),
        part_count=len(data["parts"]),
        provisional=bool(data.get("provisional", False)),
        manifest_sha256=sha256(manifest_path.read_bytes()).hexdigest(),
        skeleton_sha256=str(raw.get("skeleton_sha256", "")),
    )


def _scene_fixtures(trial: Trial) -> list[dict]:
    fixtures = [
        dict(
            name="table",
            shape="plane",
            center_world_mm=[0.0, 0.0, 0.0],
            quat_wxyz=[1.0, 0.0, 0.0, 0.0],
            size_mm=[350.0, 350.0, 10.0],
            friction=0.65,
        )
    ]
    if trial.stand_mm:
        h = float(trial.stand_mm)
        fixtures.append(dict(
            name="stand",
            shape="cylinder",
            center_world_mm=[0.0, 0.0, round(h / 2.0, 3)],
            quat_wxyz=[1.0, 0.0, 0.0, 0.0],
            radius_mm=16.0,
            height_mm=round(h, 3),
            friction=0.65,
        ))
    return fixtures


def record_trial(
    rig,
    inertials: dict,
    data: dict | None,
    trial: Trial,
    *,
    fps: int = 30,
    unpowered: bool = False,
    release: bool = False,
    mu: float | None = None,
    soft_mu: float | None = None,
    shake: float = 0.0,
    dt: float = 0.001,
    cad=None,
    solids: audits.Solids | None = None,
    manifest_path: Path | None = None,
    grasps_path: Path | None = None,
    manifest_info: dict | None = None,
    case_label: str = "nominal",
    publishable: bool = False,
) -> tuple[dict, dict]:
    """Run exact unmodified MuJoCo physics, instrument ALL solver steps, and emit v0.2 replay JSON."""
    if fps not in SUPPORTED_FPS:
        raise ValueError(f"fps must be one of {SUPPORTED_FPS}, got {fps!r}")
    if trial.shape not in SUPPORTED_SHAPES:
        raise ValueError(f"Unsupported object shape {trial.shape!r}; expected one of {sorted(SUPPORTED_SHAPES)}")
    grasp.check(rig, trial)

    m = compiled(rig, inertials, trial, mu=mu, soft_mu=soft_mu, cad=cad)
    if m.neq or m.joint("object").type[0] != mj.mjtJoint.mjJNT_FREE:
        raise ValueError("Requires an unconstrained free object")
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(trial.pre)), np.deg2rad(np.ravel(trial.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt
    close_f = _ramp(t, CLOSE, PRELOAD)
    if release:
        close_f = close_f * (1.0 - _ramp(t, RELEASE_START, RELEASE_END))
    targets = pre + close_f[:, None] * (grip - pre)
    controls = np.column_stack((targets, -APPROACH * _ramp(t, START, CLOSE), LIFT * _ramp(t, RAISE, HOLD)))
    gravity = m.opt.gravity.copy()
    sway = _shake(t, shake)
    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id} | ({m.geom("stand").id} if trial.stand_mm else set())
    groups = (*digits, "palm")
    group_idx = {i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
                 for i in range(m.ngeom) if i not in supports and i != object_geom}
    part_materials = (
        {p["name"]: str(p.get("material") or "") for p in data["parts"]}
        if data is not None else {}
    )
    excluded_pivots = [[j.parent, j.child] for j in rig.joints]

    mj.mj_forward(m, d)
    gap = min(mj.mj_geomDistance(m, d, i, object_geom, 0.3, None) for i in group_idx
              if ((m.geom_contype[i] & m.geom_conaffinity[object_geom])
                  or (m.geom_contype[object_geom] & m.geom_conaffinity[i])))
    initial_self_depth = max((max(0., -c.dist) for c in d.contact
                              if c.geom1 not in supports and c.geom2 not in supports
                              and object_geom not in (c.geom1, c.geom2)), default=0.)

    q, speed, torque = [np.empty((n, 20)) for _ in range(3)]
    wrist, center, rotation = np.empty((n, 3)), np.empty((n, 3)), np.empty((n, 4))
    normal = np.zeros((n, len(groups)))
    supported, table_touch, self_depth, object_depth, hand_up = np.zeros((5, n))
    force, touches, self_pairs, brushed = np.zeros(6), [], {}, {}
    every_40ms = round(0.04 / dt)

    stride = max(1, round((1.0 / fps) / dt))
    capture_steps = set(range(0, n, stride)) | {n - 1}
    lift_idx = int(t.searchsorted(RAISE))
    cap = SERVO["torque_cap_Nm"]

    acc = StepContactAccumulator(dt, release=release)
    raw_frames = []
    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        m.opt.gravity[:] = gravity - sway[i]
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        torque[i] = d.actuator_force[:m.nu - 2]

        capture = i in capture_steps
        step_obj_parts: dict[str, list] = {}
        step_fix_hits: list[tuple[str, str, float, float]] = []
        step_self_hits: list[tuple[str, str, str, str, float, float]] = []
        frame_patches = (
            defaultdict(lambda: dict(f=0.0, fric=np.zeros(3), depth=0.0, pos_w=np.zeros(3), pos_l=np.zeros(3), n_w=np.zeros(3), body=""))
            if capture else None
        )
        frame_fix = [] if capture else None
        frame_self = [] if capture else None

        for k, c in enumerate(d.contact):
            a, b = c.geom1, c.geom2
            if a == object_geom or b == object_geom:
                other = b if a == object_geom else a
                mj.mj_contactForce(m, d, k, force)
                if other in supports:
                    supported[i] += force[0]
                    continue
                normal[i, group_idx[other]] += force[0]
                depth_mm = max(0.0, -float(c.dist) / MM)
                object_depth[i] = max(object_depth[i], -c.dist)
                # Contact frame rows: row 0 = normal (from geom1 -> geom2), rows 1..2 = tangent axes
                sign = 1.0 if b == object_geom else -1.0
                frame = c.frame.reshape(3, 3) * sign
                hand_up[i] += frame[:, 2] @ force[:3]
                if i % every_40ms == 0 and force[0] > 1e-4:
                    link = m.geom_bodyid[other]
                    local = d.xmat[link].reshape(3, 3).T
                    touches.append((t[i], m.geom(other).name, m.body(link).name, force[0],
                                    local @ (c.pos - d.xpos[link]) / MM, local @ frame[0],
                                    float(np.linalg.norm(force[1:3]) / force[0])))
                if force[0] > 1e-4:
                    gname = m.geom(other).name
                    part_name = audits.part_of(gname) if gname.startswith("cad_") else gname
                    link = m.geom_bodyid[other]
                    bname = m.body(link).name
                    mat = part_materials.get(part_name, "")
                    bucket = audits.classify_contact_part(part_name, mat) if data is not None else "proxy"
                    cur = step_obj_parts.get(part_name)
                    if cur is None:
                        step_obj_parts[part_name] = [bname, mat, bucket, float(force[0]), depth_mm]
                    else:
                        cur[3] += float(force[0])
                        if depth_mm > cur[4]:
                            cur[4] = depth_mm
                    if capture:
                        local = d.xmat[link].reshape(3, 3).T
                        fric_w = force[1] * frame[1] + force[2] * frame[2]
                        rec = frame_patches[part_name]
                        rec["f"] += float(force[0])
                        rec["fric"] += fric_w
                        rec["depth"] = max(rec["depth"], depth_mm)
                        rec["pos_w"] += float(force[0]) * (c.pos / MM)
                        rec["pos_l"] += float(force[0]) * (local @ (c.pos - d.xpos[link]) / MM)
                        rec["n_w"] += float(force[0]) * frame[0]
                        rec["body"] = bname
            elif a in supports or b in supports:
                table_touch[i] = 1
                hand_id = b if a in supports else a
                fix_id = a if a in supports else b
                hname, fname = m.geom(hand_id).name, m.geom(fix_id).name
                brushed.setdefault(hname, round(float(t[i]), 3))
                mj.mj_contactForce(m, d, k, force)
                depth_mm = max(0.0, -float(c.dist) / MM)
                step_fix_hits.append((hname, fname, float(force[0]), depth_mm))
                if capture:
                    frame_fix.append(dict(
                        hand_geom=hname, fixture=fname, normal_N=round(float(force[0]), 4),
                        depth_mm=round(depth_mm, 4), pos_world_mm=[round(float(x / MM), 3) for x in c.pos],
                    ))
            else:
                depth_mm = max(0.0, -float(c.dist) / MM)
                self_depth[i] = max(self_depth[i], -c.dist)
                ga, gb = m.geom(a).name, m.geom(b).name
                ba, bb = m.body(m.geom_bodyid[a]).name, m.body(m.geom_bodyid[b]).name
                pair = tuple(sorted((ga, gb)))
                self_pairs[pair] = max(self_pairs.get(pair, 0.), depth_mm)
                mj.mj_contactForce(m, d, k, force)
                step_self_hits.append((ga, gb, ba, bb, float(force[0]), depth_mm))
                if capture:
                    frame_self.append(dict(
                        geom_a=ga, geom_b=gb, body_a=ba, body_b=bb,
                        depth_mm=round(depth_mm, 4), normal_N=round(float(force[0]), 4),
                    ))

        acc.record_step(
            float(t[i]),
            {k: tuple(val) for k, val in step_obj_parts.items()},
            step_fix_hits,
            step_self_hits,
        )

        if capture:
            total_f = sum(r["f"] for r in frame_patches.values())
            contacts_out = []
            for pname, rec in sorted(frame_patches.items()):
                f_n = rec["f"]
                n_vec = rec["n_w"]
                n_norm = float(np.linalg.norm(n_vec))
                mat = part_materials.get(pname, "")
                bucket = audits.classify_contact_part(pname, mat) if data is not None else "proxy"
                contacts_out.append(dict(
                    part=pname,
                    body=rec["body"],
                    material=mat,
                    bucket=bucket,
                    approved_soft=(bucket == "soft_elastomer_pad"),
                    normal_N=round(f_n, 4),
                    friction_world_N=[round(float(x), 4) for x in rec["fric"]],
                    max_depth_mm=round(rec["depth"], 4),
                    load_fraction=round(f_n / total_f, 4) if total_f > 1e-9 else 0.0,
                    pos_world_mm=[round(float(x), 3) for x in (rec["pos_w"] / f_n)],
                    pos_local_mm=[round(float(x), 3) for x in (rec["pos_l"] / f_n)],
                    normal_world=[round(float(x), 4) for x in (n_vec / n_norm)] if n_norm > 1e-9 else [0.0, 0.0, 0.0],
                ))
            raw_frames.append((
                i, float(t[i]), q[i].copy(), wrist[i].copy(), d.xquat[palm].copy(),
                center[i].copy(), rotation[i].copy(), float(np.abs(torque[i]).max()),
                float(normal[i].sum()), float(supported[i]), contacts_out, frame_fix, frame_self,
            ))

    m.opt.gravity[:] = gravity
    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{trial.name}: MuJoCo warning or reset {d.warning.number}")

    v = dict(
        t=t, q=q, q_final=d.qpos[hand_q].copy(), speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
        supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
        start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
        touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None,
    )

    rel_at_lift = (center[lift_idx] - wrist[lift_idx]) / MM
    z0_mm = float(center[0, 2] / MM)
    frames_out = []
    for idx, t_s, q_r, w_m, pq, c_m, cq, tau_pk, n_tot, sup_n, contacts_out, f_fix, f_self in raw_frames:
        lift_mm = float(c_m[2] / MM - z0_mm)
        slip_mm = float(np.linalg.norm(((c_m - w_m) / MM) - rel_at_lift)) if idx >= lift_idx else 0.0
        frames_out.append(dict(
            step=int(idx),
            t_s=round(t_s, 4),
            phase=phase_at(t_s, release=release),
            q_deg=[round(float(x), 3) for x in np.rad2deg(q_r)],
            palm_pos_mm=[round(float(x / MM), 3) for x in w_m],
            palm_quat_wxyz=[round(float(x), 6) for x in pq],
            object_pos_mm=[round(float(x / MM), 3) for x in c_m],
            object_quat_wxyz=[round(float(x), 6) for x in cq],
            lift_mm=round(lift_mm, 3),
            slip_mm=round(slip_mm, 3),
            peak_torque_Nm=round(tau_pk, 5),
            at_cap=bool(tau_pk >= cap - 1e-8),
            normal_total_N=round(n_tot, 4),
            support_N=round(sup_n, 4),
            contacts=contacts_out,
            hand_fixture_contacts=f_fix,
            hand_self_contacts=f_self,
        ))

    sc = score.score(rig, trial, case_label, v)
    hist_comp = hist_tips = contact_surf = path_aud = None
    if data is not None and cad is not None:
        sol = solids if solids is not None else audits.Solids(data)
        ta = audits.audit(rig, sol, trial, v, samples=12)
        hist_comp = clean_grasp_verdict(sc, ta)
        hist_tips = classify_tips_only_verdict(sc, ta)
        contact_surf = ta["contact"]
        path_aud = ta["path"]

    wp = evaluate_whole_pickup(v, acc, sc, hist_comp, hist_tips, path_aud, release=release)

    obj0_m, _ = placement(trial)
    replay_doc = dict(
        schema=SCHEMA,
        qualification="simulation_replay_only",
        publishable=bool(publishable),
        controller_or_hardware_claim=False,
        collision_model="mujoco_convex_slab_approximation" if cad is not None else "mujoco_capsule_proxy",
        collision_model_note=(
            "Collision geoms are convex slab slices of exported CAD STLs; true-STL contact proximity "
            "and cross-link interference are audited post-hoc in verdict.historical_lift_only."
        ),
        slip_definition=(
            "slip_mm is the displacement of the object center relative to the moving palm frame "
            "(including finger flex and compliance), NOT true local contact-surface micro-slip."
        ),
        units=dict(length="mm", angle="deg", force="N", torque="N*m", time="s", quaternion="wxyz"),
        frames_convention=dict(world="Z-up right-handed mm", palm="palm_pos_mm + palm_quat_wxyz in world frame"),
        provenance=dict(
            rig=rig.name,
            geometry_id=rig.geometry_id(),
            mujoco_version=mj.__version__,
            **(manifest_info or {}),
            sha256=_source_sha256(manifest_path, grasps_path),
        ),
        trial=dict(
            name=trial.name,
            case=case_label,
            shape=trial.shape,
            size_mm=list(trial.size_mm),
            mass_g=float(trial.mass_g),
            center_palm_mm=list(trial.center_mm),
            initial_object_world_mm=[round(float(x / MM), 3) for x in obj0_m],
            initial_object_quat_wxyz=[1.0, 0.0, 0.0, 0.0],
            digits=list(trial.digits),
            across=bool(trial.across),
            stand_mm=float(trial.stand_mm),
        ),
        commanded=dict(
            joint_names=list(joints),
            pre_deg=[round(float(x), 3) for x in np.ravel(trial.pre)],
            grip_deg=[round(float(x), 3) for x in np.ravel(trial.grip)],
        ),
        excluded_pivot_pairs=excluded_pivots,
        fixtures=_scene_fixtures(trial),
        simulation_config=dict(
            fps=fps,
            dt_s=dt,
            stride_steps=stride,
            frame_count=len(frames_out),
            solver_steps_instrumented=n,
            duration_s=END,
            torque_cap_Nm=cap,
            mu=CONTACT["sliding_friction"] if mu is None else float(mu),
            soft_mu=soft_mu,
            unpowered=bool(unpowered),
            release=bool(release),
            shake_mps2=float(shake),
            phases=dict(
                settle=[0.0, START], approach=[START, CLOSE], close=[CLOSE, PRELOAD],
                preload=[PRELOAD, RAISE], raise_stage=[RAISE, HOLD], hold=[HOLD, END],
                release=[RELEASE_START, RELEASE_END] if release else None,
            ),
        ),
        verdict=dict(
            whole_pickup=wp,
            historical_lift_only=dict(
                score=sc,
                comparative_verdict=hist_comp,
                tips_only_verdict=hist_tips,
                contact_surface_audit=contact_surf,
                path_audit=path_aud,
            ),
        ),
        frames=frames_out,
    )
    return replay_doc, v


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--grasps", type=Path, required=True)
    p.add_argument("--trial", required=True, choices=("cylinder", "lateral", "sphere", "sphere_side"))
    p.add_argument("--case-label", default="nominal")
    p.add_argument("--up-mm", type=float, default=0.0)
    p.add_argument("--along-mm", type=float, default=0.0)
    p.add_argument("--depth-mm", type=float, default=0.0)
    p.add_argument("--fps", type=int, default=30, choices=SUPPORTED_FPS)
    p.add_argument("--mu", type=float, default=None)
    p.add_argument("--soft-mu", type=float, default=None)
    p.add_argument("--release", action="store_true")
    p.add_argument("--unpowered", action="store_true")
    p.add_argument("--publishable", action="store_true")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.manifest, provisional=False)
    minfo = _validate_manifest_header(args.manifest, data)
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    tr = {t.name: t for t in load(rig, args.grasps)}[args.trial]
    if any(abs(x) > 0.0 for x in (args.up_mm, args.along_mm, args.depth_mm)):
        tr = shifted(tr, up=args.up_mm, along=args.along_mm, depth=args.depth_mm)

    doc, _ = record_trial(
        rig, inert, data, tr, fps=args.fps, mu=args.mu, soft_mu=args.soft_mu,
        release=args.release, unpowered=args.unpowered, cad=cad, solids=solids,
        manifest_path=args.manifest, grasps_path=args.grasps, manifest_info=minfo,
        case_label=args.case_label, publishable=args.publishable,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(doc, indent=2, allow_nan=False) + "\n")
    wp = doc["verdict"]["whole_pickup"]
    hist_tv = doc["verdict"]["historical_lift_only"]["tips_only_verdict"]
    sc = doc["verdict"]["historical_lift_only"]["score"]
    print(
        f"RECORDED {args.trial}/{args.case_label} ({doc['simulation_config']['frame_count']} frames @ {args.fps} fps) "
        f"in {monotonic() - t0:.2f}s | whole_pickup={wp['whole_pickup_class']} (hist={hist_tv['verdict']}) "
        f"lift={sc['end_lift_mm']}mm pre_rot={wp['prelift_kinematics']['prelift_max_rotation_deg']}deg",
        flush=True,
    )


if __name__ == "__main__":
    main()
