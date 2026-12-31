"""Seeded, blinded 32-placement stress, friction/mass sweep & CMC power-loss audit (`ball_stress`).

NO selection or retuning. Evaluates a frozen oblique candidate (default: pinned R120 ballstop)
vs a matched horizontal control under unmodified MuJoCo physics, `1000 Hz` `whole_pickup`
rules, 1 CPU / 1 thread / nice 15.

Non-release / research-only (`publishable=False` hard-locked) — no certification, manufacturing,
or hardware claims. Any CAD/geometry change forces retesting.

    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
    nice -n 15 python -m slim.simulation.search.ball_stress.run_stress \
      --plate-manifest <mechanical/manifest.json> \
      --out <out_dir> --scratch <scratch_dir>
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import mujoco as mj
import numpy as np

from simulation.model import xml
from ... import audit as audits, grasp, inertia, replay, rig as rigs
from ...grasp import APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, START, _ramp
from ...rig import MM
from ...trial_replay.recorder import _validate_manifest_header
from ..ball_cmc60.search import CMC_RESERVE_MAX_DEG, candidate_fingerprint_with_lead, monotone_lead_ramp
from ..ball_cmc60.seeds import SEEDS, load_r120_spec, load_seed
from ..ball_oblique.search import (
    ObliqueBallSpec,
    build_tilted_sphere_scene,
    simulate_oblique_ball,
    spec_fingerprint,
)
from ..whole_cycle.search import _trial_from_dict

CUBE32_SEED = 20261230194
PHYSICAL_CMC_LIMIT_DEG = 65.0
TILT18_EP100_SHA256 = "f9703567a881de366fcbd38e950ec2333504f8abac703244a84a2b1c1b254199"


def build_cube32_placements(seed: int = CUBE32_SEED) -> tuple[tuple[str, dict[str, float]], ...]:
    """Deterministically generate 32 uniform placements across [-2, +2]^3 mm (4 per octant)."""
    rng = np.random.default_rng(seed)
    octants = [(su, sa, sd) for su in (1, -1) for sa in (1, -1) for sd in (1, -1)]
    out = []
    idx = 0
    for _ in range(4):
        for oi, (su, sa, sd) in enumerate(octants):
            u = round(float(su * rng.uniform(0.05, 2.0)), 2)
            a = round(float(sa * rng.uniform(0.05, 2.0)), 2)
            d = round(float(sd * rng.uniform(0.05, 2.0)), 2)
            out.append((f"c32_{idx:02d}_o{oi}", dict(up=u, along=a, depth=d)))
            idx += 1
    return tuple(out)


CUBE32_PLACEMENTS = build_cube32_placements(CUBE32_SEED)
CUBE32_SHA256 = sha256(
    json.dumps(CUBE32_PLACEMENTS, sort_keys=True, separators=(",", ":")).encode()
).hexdigest()
# Balanced 8-placement subset: 1 from each of the 8 octants (first 8 entries)
OCTANT8_PLACEMENTS = CUBE32_PLACEMENTS[:8]


def archived_winner_spec() -> tuple[ObliqueBallSpec, str]:
    """Return SHA-verified portable `tilt18_ep100` oblique spec without requiring external summaries."""
    base_tr, _ = load_seed("palmar_p2")
    pre_m = [list(r) for r in base_tr.pre]
    pre_m[4][1] = 58.5
    tr = replace(base_tr, pre=tuple(tuple(r) for r in pre_m))
    spec = ObliqueBallSpec(name="tilt18_ep100", trial=tr, tilt_x_deg=18.0, early_power=1.0, th_lead=0.0)
    fp = spec_fingerprint(spec)
    if fp != TILT18_EP100_SHA256:
        raise ValueError(f"Default tilt18_ep100 fingerprint drift: got {fp}, expected {TILT18_EP100_SHA256}")
    return spec, fp


def archived_v2_spec() -> tuple[ObliqueBallSpec, str]:
    """Return SHA-verified portable `v2` control spec (`ix0_u-2.0_a-1.0_L-15`, `th_lead=-0.15`)."""
    tr, fp = load_seed("ball183_cmc585")
    meta = SEEDS["ball183_cmc585"]
    spec = ObliqueBallSpec(
        name=str(meta.get("candidate_id", "ix0_u-2.0_a-1.0_L-15")),
        trial=tr,
        tilt_x_deg=0.0,
        early_power=1.0,
        th_lead=float(meta.get("th_lead", -0.15)),
    )
    return spec, fp


def default_winner_spec() -> tuple[ObliqueBallSpec, str]:
    """Recheck the pinned full-precision R120 seed before generating its fingerprint."""
    spec = load_r120_spec(rigs.load())
    return spec, spec_fingerprint(spec)


def default_v2_spec() -> tuple[ObliqueBallSpec, str]:
    """Horizontal control from the same R120 commands and finger timing."""
    spec = replace(load_r120_spec(rigs.load()), name="r120_horizontal", tilt_x_deg=0.0)
    return spec, spec_fingerprint(spec)


def validate_candidate_provenance(
    rig,
    spec: ObliqueBallSpec,
    expected_fp: str,
    *,
    expected_is_oblique_fp: bool = True,
    manifest_sha256: str | None = None,
    source_manifest_sha256: str | None = None,
    allow_cross_manifest: bool = False,
) -> dict:
    """Reject stale geometry, changed candidate tuples, or silent cross-manifest reuse.

    Any CAD/skeleton change (`geometry_id` or `plate_manifest_sha256`) forces explicit retesting.
    """
    actual_fp = spec_fingerprint(spec)
    if expected_is_oblique_fp and actual_fp != expected_fp:
        raise ValueError(
            f"{spec.name}: changed tuple detected (spec_fingerprint={actual_fp} != expected={expected_fp})"
        )
    live_gid = rig.geometry_id()
    if spec.trial.geometry_id != live_gid:
        raise ValueError(
            f"{spec.name}: stale geometry_id ({spec.trial.geometry_id} != live {live_gid}); "
            "CAD/skeleton changes force candidate regeneration and retesting"
        )
    if not expected_is_oblique_fp:
        if (spec.tilt_x_deg != 0 or spec.early_power != 1
                or candidate_fingerprint_with_lead(spec.trial, spec.th_lead) != expected_fp):
            raise ValueError(f"{spec.name}: changed tuple detected for horizontal control")
    manifest_matches = None
    if manifest_sha256 is not None and source_manifest_sha256 is not None:
        manifest_matches = (manifest_sha256 == source_manifest_sha256)
        if not manifest_matches and not allow_cross_manifest:
            raise ValueError(
                f"{spec.name}: Plate manifest changed ({manifest_sha256[:16]} != candidate source "
                f"{source_manifest_sha256[:16]}); pass --allow-cross-manifest only for explicit re-evaluation"
            )
    return dict(
        candidate_id=spec.name,
        spec_fingerprint_sha256=actual_fp,
        geometry_id=live_gid,
        geometry_matches_live=True,
        manifest_matches_candidate_source=manifest_matches,
    )


def _stratify(r: dict) -> str:
    if r["clean_whole_pickup_full_soft"]:
        return "soft_clean"
    if r["mere_lift_40mm"]:
        return "mere_lift_threshold_fail"
    return "dropped_fail"


def summarize_paired_cube32(cube_w_rows: list[dict], cube_v2_rows: list[dict]) -> dict:
    """Compute exact 32-vs-32 paired metrics; raises if cases are missing, reordered, or cherry-picked."""
    expected_cases = [c for c, _ in CUBE32_PLACEMENTS]
    w_cases = [r["case"] for r in cube_w_rows]
    v_cases = [r["case"] for r in cube_v2_rows]
    if w_cases != expected_cases or v_cases != expected_cases:
        raise ValueError(
            f"Paired Cube-32 mismatch (cherry-picking/dropping forbidden): "
            f"got winner={len(w_cases)}, v2={len(v_cases)}, expected={len(expected_cases)} exact cases"
        )
    v2_by = {r["case"]: r for r in cube_v2_rows}
    w_clean = sum(bool(r["clean_whole_pickup_full_soft"]) for r in cube_w_rows)
    w_lift = sum(bool(r["mere_lift_40mm"]) for r in cube_w_rows)
    v2_clean = sum(bool(r["clean_whole_pickup_full_soft"]) for r in cube_v2_rows)
    v2_lift = sum(bool(r["mere_lift_40mm"]) for r in cube_v2_rows)
    paired_wins = sum(
        bool(r["clean_whole_pickup_full_soft"]) and not bool(v2_by[r["case"]]["clean_whole_pickup_full_soft"])
        for r in cube_w_rows
    )
    paired_losses = sum(
        (not bool(r["clean_whole_pickup_full_soft"])) and bool(v2_by[r["case"]]["clean_whole_pickup_full_soft"])
        for r in cube_w_rows
    )
    paired_both_clean = sum(
        bool(r["clean_whole_pickup_full_soft"]) and bool(v2_by[r["case"]]["clean_whole_pickup_full_soft"])
        for r in cube_w_rows
    )
    paired_both_fail = sum(
        (not bool(r["clean_whole_pickup_full_soft"])) and (not bool(v2_by[r["case"]]["clean_whole_pickup_full_soft"]))
        for r in cube_w_rows
    )
    assert paired_wins + paired_losses + paired_both_clean + paired_both_fail == 32
    return dict(
        total_cases=32,
        winner_soft_clean=w_clean,
        winner_mere_lift=w_lift,
        winner_threshold_fail=sum(_stratify(r) == "mere_lift_threshold_fail" for r in cube_w_rows),
        winner_dropped_fail=sum(_stratify(r) == "dropped_fail" for r in cube_w_rows),
        winner_fixture_hits=sum(int(r["fixture_hits"]) for r in cube_w_rows),
        winner_max_actual_cmc_deg=max(float(r["max_actual_thumb_cmc_deg"]) for r in cube_w_rows),
        v2_soft_clean=v2_clean,
        v2_mere_lift=v2_lift,
        v2_threshold_fail=sum(_stratify(r) == "mere_lift_threshold_fail" for r in cube_v2_rows),
        v2_dropped_fail=sum(_stratify(r) == "dropped_fail" for r in cube_v2_rows),
        v2_fixture_hits=sum(int(r["fixture_hits"]) for r in cube_v2_rows),
        paired_new_clean_old_fail_count=paired_wins,
        paired_old_clean_new_fail_count=paired_losses,
        paired_both_clean_count=paired_both_clean,
        paired_both_fail_count=paired_both_fail,
    )


def audit_cmc_power_loss(
    rig, inertials, spec: ObliqueBallSpec, *, cad, mode: str, t_power_loss: float | None = None
) -> dict:
    """Audit 1000 Hz thumb_cmc sag under actuators-free (t=0) or mid-hold/mid-raise power loss,
    explicitly distinguishing the 60 deg planning guard from the 65 deg physical model limit.

    No powered-stop claim: reports drop outcome and both guard/limit crossings explicitly.
    """
    tr = spec.trial
    grasp.check(rig, tr)
    tree, app_axis = build_tilted_sphere_scene(rig, inertials, spec, off_kw=None, mu=None, cad=cad)
    m = mj.MjModel.from_xml_string(xml(tree))
    dt = 0.001
    m.opt.timestep = dt
    if mode == "actuators_free_t0":
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints = rig.sk.JOINTS
    pre, grip = np.deg2rad(np.ravel(tr.pre)), np.deg2rad(np.ravel(tr.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt

    u_close = _ramp(t, CLOSE, PRELOAD)
    u_coupled = np.power(np.clip(u_close, 0.0, 1.0), spec.early_power) if abs(spec.early_power - 1.0) > 1e-6 else u_close
    f_finger = monotone_lead_ramp(u_coupled, -0.5 * spec.th_lead)
    f_thumb = monotone_lead_ramp(u_coupled, +0.5 * spec.th_lead)
    scale = np.empty((n, 20), dtype=float)
    scale[:, :16] = f_finger[:, None]
    scale[:, 16:] = f_thumb[:, None]
    targets = pre[None, :] + scale * (grip - pre)[None, :]

    stage_xyz = (
        -APPROACH * _ramp(t, START, CLOSE)[:, None] * app_axis[None, :]
        + LIFT * _ramp(t, RAISE, HOLD)[:, None] * np.array([[0.0, 0.0, 1.0]])
    )
    controls = np.column_stack((targets, stage_xyz))
    obj = m.body("object").id
    mj.mj_forward(m, d)
    obj0_z = float(d.xpos[obj][2])

    cmc_deg = np.empty(n)
    power_cut_done = False
    for i, ctrl in enumerate(controls):
        if t_power_loss is not None and not power_cut_done and t[i] >= t_power_loss:
            # Cut torque on the 20 hand servos only; external carriage keeps its path
            m.actuator_gainprm[:20, :] = 0.0
            m.actuator_biasprm[:20, :] = 0.0
            power_cut_done = True
        d.ctrl[:] = ctrl
        cmc_deg[i] = float(np.rad2deg(d.qpos[hand_q[17]]))
        mj.mj_step(m, d)

    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{mode}: MuJoCo warning or reset {d.warning.number}")
    final_cmc = float(np.rad2deg(d.qpos[hand_q[17]]))
    end_lift_mm = float((d.xpos[obj][2] - obj0_z) / MM)
    if t_power_loss is not None:
        pre_mask = t < t_power_loss
        post_mask = t >= t_power_loss
        pre_max = float(cmc_deg[pre_mask].max())
        post_max = float(max(cmc_deg[post_mask].max(), final_cmc))
        post_min = float(min(cmc_deg[post_mask].min(), final_cmc))
    else:
        pre_max = float(max(cmc_deg.max(), final_cmc))
        post_max = pre_max
        post_min = float(min(cmc_deg.min(), final_cmc))
    overall_max = float(max(cmc_deg.max(), final_cmc))
    return dict(
        mode=mode,
        t_power_loss_s=t_power_loss,
        planning_guard_deg=CMC_RESERVE_MAX_DEG,
        physical_model_limit_deg=PHYSICAL_CMC_LIMIT_DEG,
        commanded_pre_cmc_deg=float(tr.pre[4][1]),
        pre_loss_max_cmc_deg=pre_max,
        post_loss_max_cmc_deg=post_max,
        post_loss_min_cmc_deg=post_min,
        overall_max_cmc_deg=overall_max,
        exceeds_60deg_planning_guard=bool(overall_max > CMC_RESERVE_MAX_DEG),
        hits_65deg_model_limit=bool(overall_max >= PHYSICAL_CMC_LIMIT_DEG - 0.1),
        end_lift_mm=end_lift_mm,
        ball_dropped_after_cut=bool(end_lift_mm < 15.0),
    )


def _write_csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _save_json(out_dir: Path, name: str, obj: dict) -> tuple[str, str]:
    pth = out_dir / name
    pth.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n")
    return name, sha256(pth.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plate-manifest", type=Path, required=True, help="strict Plate mechanical/manifest.json")
    p.add_argument("--ball191-summary", type=Path, default=None, help="optional ball191_summary.json overriding the R120 specification")
    p.add_argument("--ball188-v2-summary", type=Path, default=None, help="optional v2 summary overriding the R120 horizontal control")
    p.add_argument("--allow-cross-manifest", action="store_true", help="explicitly permit testing a candidate against a different Plate manifest SHA")
    p.add_argument("--run-label", default="ball_stress", help="filename/calibration prefix")
    p.add_argument("--qualification", default="research_only_non_publishable", help="research tag (publishable stays False)")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scratch", type=Path, required=True)
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.plate_manifest, provisional=False)
    minfo = _validate_manifest_header(args.plate_manifest, data)
    cal_key = f"{args.run_label}_{minfo['manifest_sha256'][:16]}"
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))

    w_src_manifest = None
    if args.ball191_summary is not None:
        raw_b191 = json.loads(args.ball191_summary.read_text())
        w_src_manifest = raw_b191.get("plate_manifest_sha256")
        b191 = raw_b191["frozen_winner"]
        w_spec = ObliqueBallSpec(
            name=b191["candidate_id"],
            trial=_trial_from_dict(b191["trial"]),
            tilt_x_deg=float(b191["tilt_x_deg"]),
            early_power=float(b191["early_power"]),
            th_lead=float(b191["th_lead"]),
        )
        w_fp = b191["fingerprint_sha256"]
    else:
        w_spec, w_fp = default_winner_spec()

    v2_src_manifest = None
    if args.ball188_v2_summary is not None:
        raw_v2 = json.loads(args.ball188_v2_summary.read_text())
        v2_src_manifest = raw_v2.get("plate_manifest_sha256")
        b188_v2 = raw_v2["frozen_winner"]
        v2_spec = ObliqueBallSpec(
            name=b188_v2["candidate_id"],
            trial=_trial_from_dict(b188_v2["trial"]),
            tilt_x_deg=0.0,
            early_power=1.0,
            th_lead=float(b188_v2["th_lead"]),
        )
        v2_fp = b188_v2["fingerprint_sha256"]
    else:
        v2_spec, v2_fp = default_v2_spec()

    w_prov = validate_candidate_provenance(
        rig, w_spec, w_fp,
        expected_is_oblique_fp=True,
        manifest_sha256=minfo["manifest_sha256"],
        source_manifest_sha256=w_src_manifest,
        allow_cross_manifest=args.allow_cross_manifest,
    )
    v2_prov = validate_candidate_provenance(
        rig, v2_spec, v2_fp,
        expected_is_oblique_fp=args.ball188_v2_summary is None,
        manifest_sha256=minfo["manifest_sha256"],
        source_manifest_sha256=v2_src_manifest,
        allow_cross_manifest=args.allow_cross_manifest,
    )

    args.out.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)
    print(f"{args.run_label.upper()} START | cube32_sha={CUBE32_SHA256[:16]} | winner={w_spec.name} vs v2={v2_spec.name} | manifest={minfo['manifest_sha256'][:16]}", flush=True)

    # 1. Paired blinded 32-placement evaluation at nominal material (32 g, mu=0.25)
    cube_w_rows, cube_v2_rows = [], []
    for clbl, kw in CUBE32_PLACEMENTS:
        rw, _, _ = simulate_oblique_ball(rig, inert, data, w_spec, cad=cad, solids=solids, off_kw=kw, case_label=clbl)
        rw.update(split="cube32_nominal_winner", stratum=_stratify(rw), **kw)
        cube_w_rows.append(rw)

        rv, _, _ = simulate_oblique_ball(rig, inert, data, v2_spec, cad=cad, solids=solids, off_kw=kw, case_label=clbl)
        rv.update(split="cube32_nominal_v2_control", stratum=_stratify(rv), **kw)
        cube_v2_rows.append(rv)

    paired_cmp = summarize_paired_cube32(cube_w_rows, cube_v2_rows)
    print(
        f"Cube-32 Nominal: winner={paired_cmp['winner_soft_clean']}/32 clean ({paired_cmp['winner_mere_lift']}/32 lift) | "
        f"v2_ctrl={paired_cmp['v2_soft_clean']}/32 clean ({paired_cmp['v2_mere_lift']}/32 lift)",
        flush=True,
    )

    # 2. Matching half_step (dt=0.0005 s) for EVERY nominal failure of winner on Cube-32
    kw_map = dict(CUBE32_PLACEMENTS)
    nom_fail_cases = [r["case"] for r in cube_w_rows if not r["clean_whole_pickup_full_soft"]]
    hs_fail_rows = []
    for clbl in nom_fail_cases:
        rh, _, _ = simulate_oblique_ball(
            rig, inert, data, w_spec, cad=cad, solids=solids, off_kw=kw_map[clbl], dt=0.0005, case_label=f"{clbl}_halfstep"
        )
        rh.update(split="nominal_failure_halfstep", stratum=_stratify(rh), **kw_map[clbl])
        hs_fail_rows.append(rh)

    # 3. Mass (0.75x, 1.25x) & Friction (0.18, 0.14, 0.10) stress sweep on balanced 8-octant subset
    stress_conditions = [
        ("mass_0.75x_24g_mu0.25", 24.0, 0.25),
        ("mass_1.25x_40g_mu0.25", 40.0, 0.25),
        ("mass_1.00x_32g_mu0.18", 32.0, 0.18),
        ("mass_1.00x_32g_mu0.14", 32.0, 0.14),
        ("mass_1.00x_32g_mu0.10", 32.0, 0.10),
    ]
    stress_rows = []
    nom8 = cube_w_rows[:8]
    stress_summary = {
        "mass_1.00x_32g_mu0.25_nom8": dict(
            mass_g=32.0, mu=0.25, total=8,
            soft_clean=sum(r["stratum"] == "soft_clean" for r in nom8),
            mere_lift_threshold_fail=sum(r["stratum"] == "mere_lift_threshold_fail" for r in nom8),
            dropped_fail=sum(r["stratum"] == "dropped_fail" for r in nom8),
            fixture_hits=sum(r["fixture_hits"] for r in nom8),
            max_actual_cmc_deg=max(r["max_actual_thumb_cmc_deg"] for r in nom8),
        )
    }
    for cond_lbl, mass_g, mu_val in stress_conditions:
        sp_c = replace(w_spec, trial=replace(w_spec.trial, mass_g=mass_g))
        sub = []
        for clbl, kw in OCTANT8_PLACEMENTS:
            rs, _, _ = simulate_oblique_ball(
                rig, inert, data, sp_c, cad=cad, solids=solids, off_kw=kw, mu=mu_val, case_label=f"{cond_lbl}_{clbl}"
            )
            rs.update(condition=cond_lbl, mass_g=mass_g, mu=mu_val, base_case=clbl, stratum=_stratify(rs), **kw)
            sub.append(rs)
            stress_rows.append(rs)
        stress_summary[cond_lbl] = dict(
            mass_g=mass_g, mu=mu_val, total=8,
            soft_clean=sum(r["stratum"] == "soft_clean" for r in sub),
            mere_lift_threshold_fail=sum(r["stratum"] == "mere_lift_threshold_fail" for r in sub),
            dropped_fail=sum(r["stratum"] == "dropped_fail" for r in sub),
            fixture_hits=sum(r["fixture_hits"] for r in sub),
            max_actual_cmc_deg=max(r["max_actual_thumb_cmc_deg"] for r in sub),
        )

    # 4. CMC sag & mid-hold/mid-raise power-loss audit
    cmc_audits = [
        audit_cmc_power_loss(rig, inert, w_spec, cad=cad, mode="actuators_free_t0", t_power_loss=None),
        audit_cmc_power_loss(rig, inert, w_spec, cad=cad, mode="power_loss_mid_hold_3.0s", t_power_loss=3.0),
        audit_cmc_power_loss(rig, inert, w_spec, cad=cad, mode="power_loss_mid_raise_2.1s", t_power_loss=2.1),
    ]

    # 5. Paired same-scene replay + 1000Hz effort sidecars + nominal failure replay
    v2_by = {r["case"]: r for r in cube_v2_rows}
    paired_cases = [r["case"] for r in cube_w_rows if r["clean_whole_pickup_full_soft"] and not v2_by[r["case"]]["clean_whole_pickup_full_soft"]]
    paired_case = paired_cases[0] if paired_cases else cube_w_rows[0]["case"]
    artifacts = {"paired_clean_vs_failed": bool(paired_cases)}
    first = "paired_new_clean" if paired_cases else "paired_oblique"
    second = "paired_v2_fail" if paired_cases else "paired_horizontal"

    _, rep_p_new, eff_p_new = simulate_oblique_ball(
        rig, inert, data, w_spec, cad=cad, solids=solids, off_kw=kw_map[paired_case],
        case_label=f"{first}_{paired_case}", record_frames=True, record_effort_1000hz=True,
        calibration_key=cal_key, qualification=args.qualification, fps=30,
    )
    _, rep_p_v2, eff_p_v2 = simulate_oblique_ball(
        rig, inert, data, v2_spec, cad=cad, solids=solids, off_kw=kw_map[paired_case],
        case_label=f"{second}_{paired_case}", record_frames=True, record_effort_1000hz=True,
        calibration_key=cal_key, qualification=args.qualification, fps=30,
    )
    artifacts["paired_same_scene_case"] = paired_case
    artifacts["paired_same_scene_offset_mm"] = kw_map[paired_case]
    artifacts[first + "_replay"] = _save_json(args.out, first + ".replay.json", rep_p_new)
    artifacts[first + "_effort_1000hz"] = _save_json(args.out, first + "_effort_1000hz.json", eff_p_new)
    artifacts[second + "_replay"] = _save_json(args.out, second + ".replay.json", rep_p_v2)
    artifacts[second + "_effort_1000hz"] = _save_json(args.out, second + "_effort_1000hz.json", eff_p_v2)

    if nom_fail_cases:
        fc = nom_fail_cases[0]
        _, rep_nf, eff_nf = simulate_oblique_ball(
            rig, inert, data, w_spec, cad=cad, solids=solids, off_kw=kw_map[fc],
            case_label=f"nominal_new_fail_{fc}", record_frames=True, record_effort_1000hz=True,
            calibration_key=cal_key, qualification=args.qualification, fps=30,
        )
        artifacts["nominal_failure_case"] = fc
        artifacts["nominal_failure_offset_mm"] = kw_map[fc]
        artifacts["nominal_failure_replay"] = _save_json(args.out, "nominal_new_failure.replay.json", rep_nf)
        artifacts["nominal_failure_effort_1000hz"] = _save_json(args.out, "nominal_new_failure_effort_1000hz.json", eff_nf)

    _write_csv(args.out / "cube32_nominal_winner.csv", cube_w_rows)
    _write_csv(args.out / "cube32_nominal_v2_control.csv", cube_v2_rows)
    _write_csv(args.out / "cube32_nominal_failure_halfstep.csv", hs_fail_rows)
    _write_csv(args.out / "stress_mass_friction_oct8.csv", stress_rows)

    summary = dict(
        schema="hand20.slim.ball_stress.v0.2",
        qualification=args.qualification,
        calibration_key=cal_key,
        publishable=False,
        research_only_no_release_or_hardware_claim=True,
        wall_s=round(monotonic() - t0, 2),
        jobs=1,
        plate_manifest_sha256=minfo["manifest_sha256"],
        geometry_id=rig.geometry_id(),
        cube32_seed=CUBE32_SEED,
        cube32_sha256=CUBE32_SHA256,
        frozen_winner=dict(
            candidate_id=w_spec.name,
            fingerprint_sha256=w_fp,
            tilt_x_deg=w_spec.tilt_x_deg,
            early_power=w_spec.early_power,
            provenance=w_prov,
        ),
        paired_v2_control=dict(
            candidate_id=v2_spec.name,
            fingerprint_sha256=v2_fp,
            th_lead=v2_spec.th_lead,
            provenance=v2_prov,
        ),
        cube32_nominal_comparison=paired_cmp,
        nominal_failure_halfstep_cases=len(hs_fail_rows),
        nominal_failure_halfstep_clean=sum(r["clean_whole_pickup_full_soft"] for r in hs_fail_rows),
        stress_sweep_oct8=stress_summary,
        stress_interpretation_note=(
            "Discrete mu points (0.25, 0.18, 0.14, 0.10) only bracket the simulated slip transition "
            "on these 8 octant placements; do not overclaim a universal mu threshold or physical friction."
        ),
        cmc_power_loss_audit=cmc_audits,
        power_loss_interpretation_note=(
            "Use the measured drop, planning-guard and model-limit flags for each power cut. "
            "Passive motion does not demonstrate a powered stop."
        ),
        serialized_artifacts=artifacts,
    )
    (args.out / f"{args.run_label}_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(
        f"{args.run_label.upper()} COMPLETE in {summary['wall_s']}s | "
        f"cube32: winner={paired_cmp['winner_soft_clean']}/32 vs v2={paired_cmp['v2_soft_clean']}/32 "
        f"(paired_wins={paired_cmp['paired_new_clean_old_fail_count']}, "
        f"paired_losses={paired_cmp['paired_old_clean_new_fail_count']})",
        flush=True,
    )


if __name__ == "__main__":
    main()
