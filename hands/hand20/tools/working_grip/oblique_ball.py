"""Standalone guarded replay module for the locked `ball232` oblique ball close (`eq_du0.0_dd0.0_sqA`).

Analysis-only simulation (`analysis_only_simulation: true`, `research_only: true`,
`no_certification: true`, `no_bench_or_hardware_claim: true`, `no_deformable_wire_claim: true`).
Not a full solution: improves blind `h32` from `28/32` (`grip224` baseline) to `30/32`
(two remaining clean drops: `h32_20_o4`, `h32_30_o6`), and earlier `BLIND32_BALL_GRIP224`
regression from `30/32` to `32/32`. Retains locked `grip224` (`tools.working_grip.locked`)
completely untouched.

Applies a small constant differential final squeeze on index and thumb (`index_pip +1.5 deg`,
`index_dip +1.0 deg`, `thumb_mcp +1.0 deg`, `thumb_ip +1.0 deg`) with zero wrist shift,
zero phase lead (`th_lead = 0.0`), and identical `pre`, `center_mm`, `tilt_x_deg = 18.0`,
`mu = 0.25`, `0.21 N*m` servo cap, `CMC <= 60 deg`, `2.2 mm` curl guard, and 55-body reference
wire clearance checks against a verified 416-part `tools.working_hand` export.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import numpy as np

from slim.architecture import motion_guard
from slim.simulation import audit as audits, grasp, inertia, replay as sim_replay, rig as rigs
from slim.simulation.grasp import RAISE, Trial, _tuple, dump
from slim.simulation.rig import CONTACT
from slim.simulation.search.ball_oblique.search import (
    ObliqueBallSpec,
    simulate_oblique_ball,
    spec_fingerprint,
)
from slim.simulation.search.geometry import object_fcl
from slim.simulation.search.robustness import build_reference_loom_fcl

from .locked import (
    BLIND32_BALL_GRIP224,
    CMC_RESERVE_MAX_DEG,
    LOCKED_GEOMETRY_ID,
    SELF_CURL_MIN_MM,
    build_locked_ball_spec,
)
from .manifest import EXPECTED_REFERENCE_PARTS, load_verified_working_416
from .replay import (
    _motion_sample_pairs,
    build_ref_loom_bounds,
    compute_motion_min_ref_clearances_mm,
    evaluate_safety_and_clean,
    measure_trajectory_curl_gaps,
)

OBLIQUE_BALL_SCHEMA = "hand20.working_grip.oblique_ball_replay.v0.1"
CANDIDATE_ID = "eq_du0.0_dd0.0_sqA"
LOCKED_OBLIQUE_FINGERPRINT_SHA256 = "317bc10cf766039f6b184c651b597df7842a771f3be645442b226d47b4793a38"
UNTOUCHED_BALL231_HOLDOUT32_REF_SHA256 = "a6f40fbd1bb559acecba089097bf680cecdb6d3643a43095821e04ebe520e8ca"

# Separate diagnostic soft-pad force screen (N) — not a certification or hardware claim
PAD_LIMIT_LITTLE_N = 2.0
PAD_LIMIT_OTHER_N = 5.0

# Locked object & fixture invariants (fail closed if mutated)
EXPECTED_SPHERE_RADIUS_MM = 20
EXPECTED_SPHERE_MASS_G = 32
EXPECTED_STAND_MM = 95
EXPECTED_TILT_X_DEG = 18.0
EXPECTED_TH_LEAD = 0.0

DISCLAIMER = dict(
    analysis_only_simulation=True,
    research_only=True,
    eligible_or_publishable=False,
    not_a_full_solution=True,
    no_certification=True,
    no_bench_or_hardware_claim=True,
    no_deformable_wire_claim=True,
    note=(
        "Simulation-only MuJoCo + rigid neutral reference-mesh replay on a verified 416-part export. "
        "Improves blind h32 from 28/32 to 30/32 (2 drops remain: h32_20_o4, h32_30_o6) and earlier "
        "BLIND32 regression from 30/32 to 32/32. Not bench-tested hardware, not motor commands, "
        "and not a deformable moving-wire proof."
    ),
)

# Exact locked ball232 winner (`eq_du0.0_dd0.0_sqA`, fp = 317bc10cf766039f...)
LOCKED_OBLIQUE_RECIPE: dict = {
    "name": "sphere",
    "shape": "sphere",
    "size_mm": [EXPECTED_SPHERE_RADIUS_MM],
    "mass_g": EXPECTED_SPHERE_MASS_G,
    "center_mm": [-24.994, 85.707, -78.152],
    "pre": [
        [-11.735, 47.402, 31.507, 10.303],
        [-1.907, 44.254, 43.978, 2.057],
        [-2.633, 5.102, 5.976, 7.772],
        [0.058, 6.567, 16.273, 0.0],
        [10.309, 58.5, 39.524, 0.405],
    ],
    "grip": [
        [-4.464, 57.709, 34.711, 9.677],
        [-4.503, 54.164, 52.254, 1.964],
        [-1.46, 5.102, 5.976, 7.772],
        [0.032, 6.567, 16.273, 0.0],
        [18.498, 54.228, 50.487, 4.248],
    ],
    "digits": ["index", "middle", "thumb"],
    "across": True,
    "stand_mm": EXPECTED_STAND_MM,
    "geometry_id": LOCKED_GEOMETRY_ID,
}

# Exact untouched `ball231` 32-case holdout array (`h32_00_o0` .. `h32_31_o7`)
HOLDOUT32_BALL231: tuple[tuple[str, dict[str, float]], ...] = (
    ("h32_00_o0", dict(up=0.24, along=0.65, depth=0.71)),
    ("h32_01_o1", dict(up=0.88, along=0.26, depth=-0.83)),
    ("h32_02_o2", dict(up=1.31, along=-1.52, depth=1.18)),
    ("h32_03_o3", dict(up=1.11, along=-1.69, depth=-0.6)),
    ("h32_04_o4", dict(up=-0.42, along=0.58, depth=1.21)),
    ("h32_05_o5", dict(up=-1.18, along=1.77, depth=-0.35)),
    ("h32_06_o6", dict(up=-0.88, along=-1.38, depth=0.69)),
    ("h32_07_o7", dict(up=-1.35, along=-0.93, depth=-0.53)),
    ("h32_08_o0", dict(up=1.23, along=1.66, depth=0.66)),
    ("h32_09_o1", dict(up=1.52, along=0.65, depth=-1.26)),
    ("h32_10_o2", dict(up=0.8, along=-1.67, depth=1.75)),
    ("h32_11_o3", dict(up=0.92, along=-0.8, depth=-1.79)),
    ("h32_12_o4", dict(up=-0.89, along=1.62, depth=1.28)),
    ("h32_13_o5", dict(up=-1.92, along=1.28, depth=-1.14)),
    ("h32_14_o6", dict(up=-0.55, along=-1.07, depth=0.67)),
    ("h32_15_o7", dict(up=-1.72, along=-1.08, depth=-0.32)),
    ("h32_16_o0", dict(up=1.63, along=0.61, depth=0.45)),
    ("h32_17_o1", dict(up=1.64, along=0.81, depth=-1.81)),
    ("h32_18_o2", dict(up=1.04, along=-1.58, depth=0.45)),
    ("h32_19_o3", dict(up=0.41, along=-0.77, depth=-1.3)),
    ("h32_20_o4", dict(up=-2.03, along=0.82, depth=1.82)),
    ("h32_21_o5", dict(up=-0.49, along=1.39, depth=-1.82)),
    ("h32_22_o6", dict(up=-1.1, along=-1.39, depth=0.99)),
    ("h32_23_o7", dict(up=-1.87, along=-0.61, depth=-1.49)),
    ("h32_24_o0", dict(up=0.66, along=0.97, depth=0.85)),
    ("h32_25_o1", dict(up=1.94, along=0.55, depth=-1.99)),
    ("h32_26_o2", dict(up=1.42, along=-2.08, depth=0.81)),
    ("h32_27_o3", dict(up=1.53, along=-0.12, depth=-0.26)),
    ("h32_28_o4", dict(up=-1.29, along=1.86, depth=1.68)),
    ("h32_29_o5", dict(up=-1.37, along=0.92, depth=-1.01)),
    ("h32_30_o6", dict(up=-1.9, along=-0.94, depth=1.65)),
    ("h32_31_o7", dict(up=-1.58, along=-0.46, depth=-0.56)),
)
HOLDOUT32_CANONICAL_SHA256 = sha256(
    json.dumps(HOLDOUT32_BALL231, sort_keys=True, separators=(",", ":")).encode("utf-8")
).hexdigest()

# Representative cases for Mac equivalence & replay owner handoff
REPRESENTATIVE_RECOVERED_CASE = "h32_22_o6"
REPRESENTATIVE_STILL_DROPPING_CASE = "h32_30_o6"
REMAINING_H32_DROPS: tuple[str, ...] = ("h32_20_o4", "h32_30_o6")
H32_RECOVERED_WINS: tuple[str, ...] = ("h32_22_o6", "h32_28_o4")

PRIOR_BALL232_REFERENCE = dict(
    candidate_id=CANDIDATE_ID,
    fingerprint_sha256=LOCKED_OBLIQUE_FINGERPRINT_SHA256,
    untouched_ball231_holdout32_ref_sha256=UNTOUCHED_BALL231_HOLDOUT32_REF_SHA256,
    holdout32_new="30/32",
    holdout32_baseline_grip224="28/32",
    holdout32_wins=list(H32_RECOVERED_WINS),
    holdout32_remaining_drops=list(REMAINING_H32_DROPS),
    prior_blind32_new="32/32",
    prior_blind32_baseline_grip224="30/32",
    controls_pass="6/6",
)


def _validate_fixture_invariants(spec: ObliqueBallSpec) -> None:
    tr = spec.trial
    if tr.shape != "sphere" or tuple(tr.size_mm) != (EXPECTED_SPHERE_RADIUS_MM,):
        raise ValueError(f"Locked oblique ball object mismatch: shape={tr.shape!r}, size_mm={tr.size_mm!r}")
    if int(tr.mass_g) != EXPECTED_SPHERE_MASS_G:
        raise ValueError(f"Locked oblique ball mass mismatch: got {tr.mass_g} g, expected {EXPECTED_SPHERE_MASS_G} g")
    if int(tr.stand_mm) != EXPECTED_STAND_MM or not bool(tr.across):
        raise ValueError(f"Locked oblique ball fixture mismatch: stand_mm={tr.stand_mm}, across={tr.across}")
    if tr.geometry_id != LOCKED_GEOMETRY_ID:
        raise ValueError(f"Stale geometry_id {tr.geometry_id!r}, expected {LOCKED_GEOMETRY_ID!r}")
    if abs(float(spec.tilt_x_deg) - EXPECTED_TILT_X_DEG) > 1e-6 or abs(float(spec.th_lead) - EXPECTED_TH_LEAD) > 1e-6:
        raise ValueError(f"Locked oblique pose/lead mismatch: tilt_x={spec.tilt_x_deg}, th_lead={spec.th_lead}")
    if float(tr.pre[4][1]) > CMC_RESERVE_MAX_DEG or float(tr.grip[4][1]) > CMC_RESERVE_MAX_DEG:
        raise ValueError(f"CMC reserve violated in recipe: pre={tr.pre[4][1]}, grip={tr.grip[4][1]}")


def build_locked_oblique_ball_spec() -> ObliqueBallSpec:
    """Return the locked `ball232` (`eq_du0.0_dd0.0_sqA`, fp=317bc10cf766039f) ObliqueBallSpec."""
    tr = Trial(**{k: _tuple(v) for k, v in LOCKED_OBLIQUE_RECIPE.items()})
    spec = replace(
        build_locked_ball_spec(),
        name=CANDIDATE_ID,
        trial=tr,
        th_lead=EXPECTED_TH_LEAD,
        tilt_x_deg=EXPECTED_TILT_X_DEG,
    )
    _validate_fixture_invariants(spec)
    return spec


def verify_oblique_ball_integrity(holdout32_lock_path: Path | None = None) -> tuple[tuple[str, dict[str, float]], ...]:
    """Fail closed if the locked `ball232` recipe, baseline parity, or `h32` holdout array drifted."""
    spec = build_locked_oblique_ball_spec()
    fp = spec_fingerprint(spec)
    if fp != LOCKED_OBLIQUE_FINGERPRINT_SHA256:
        raise ValueError(f"ball232 fingerprint mismatch: got {fp}, expected {LOCKED_OBLIQUE_FINGERPRINT_SHA256}")

    base = build_locked_ball_spec()
    if spec.trial.pre != base.trial.pre or spec.trial.center_mm != base.trial.center_mm:
        raise ValueError("ball232 winner must preserve exact grip224 pre angles and center_mm")
    dg = np.ravel(spec.trial.grip) - np.ravel(base.trial.grip)
    expected_dg = np.zeros(20, dtype=float)
    expected_dg[2] = 1.5
    expected_dg[3] = 1.0
    expected_dg[18] = 1.0
    expected_dg[19] = 1.0
    if not np.allclose(dg, expected_dg, atol=1e-6):
        raise ValueError(f"ball232 grip delta vs grip224 drifted: {dg.tolist()}")

    if len(HOLDOUT32_BALL231) != 32:
        raise ValueError(f"Expected 32 embedded h32 cases, got {len(HOLDOUT32_BALL231)}")

    if holdout32_lock_path is not None:
        raw = json.loads(Path(holdout32_lock_path).read_text(encoding="utf-8"))
        cases = tuple(
            (c["case"], dict(up=float(c["up"]), along=float(c["along"]), depth=float(c["depth"])))
            for c in (raw.get("holdout32_cases") or [])
        )
        if raw.get("holdout32_sha256") != UNTOUCHED_BALL231_HOLDOUT32_REF_SHA256 or cases != HOLDOUT32_BALL231:
            raise ValueError("Tampered or mismatched ball231 holdout32 lock file")
        return cases

    return HOLDOUT32_BALL231


def _pad_peaks_from_replay(rep: dict) -> dict[str, float]:
    """Compute per-finger soft-pad peak normal force (N) during lift+hold (t_s >= RAISE)."""
    peaks = dict(index=0.0, middle=0.0, ring=0.0, little=0.0, thumb=0.0)
    for fr in rep.get("frames", []):
        if float(fr["t_s"]) < RAISE:
            continue
        frame_sum = dict(index=0.0, middle=0.0, ring=0.0, little=0.0, thumb=0.0)
        for c in fr.get("contacts", []):
            if c.get("bucket") == "soft_elastomer_pad":
                b = str(c.get("body", "")).split("_")[0]
                if b in frame_sum:
                    frame_sum[b] += float(c.get("normal_N", 0.0))
        for k in peaks:
            if frame_sum[k] > peaks[k]:
                peaks[k] = frame_sum[k]
    return {k: round(v, 3) for k, v in peaks.items()}


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    fieldnames: list[str] = []
    seen: set[str] = set()
    for r in rows:
        for k in r.keys():
            if k not in seen:
                seen.add(k)
                fieldnames.append(k)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _decorate_replay_metadata(
    rep: dict,
    *,
    spec: ObliqueBallSpec,
    case_label: str,
    offset_mm: dict[str, float] | None,
    manifest_sha256: str,
    skeleton_sha256: str,
    wire_stamp: str | None,
    outcome_summary: dict,
) -> dict:
    """Attach exact fixture, coordinates, provenance, and simulation-only disclaimer for replay owner."""
    off = offset_mm or dict(up=0.0, along=0.0, depth=0.0)
    out = dict(rep)
    out["oblique_ball_handoff"] = dict(
        schema=OBLIQUE_BALL_SCHEMA,
        disclaimer=DISCLAIMER,
        candidate_id=spec.name,
        fingerprint_sha256=spec_fingerprint(spec),
        case=case_label,
        fixture=dict(
            shape=spec.trial.shape,
            radius_mm=EXPECTED_SPHERE_RADIUS_MM,
            mass_g=EXPECTED_SPHERE_MASS_G,
            stand_mm=EXPECTED_STAND_MM,
            across=bool(spec.trial.across),
            tilt_x_deg=float(spec.tilt_x_deg),
            th_lead=float(spec.th_lead),
            base_center_mm=list(spec.trial.center_mm),
            offset_mm=dict(up=float(off["up"]), along=float(off["along"]), depth=float(off["depth"])),
        ),
        provenance=dict(
            working_manifest_sha256=manifest_sha256,
            skeleton_sha256=skeleton_sha256,
            wire_stamp=wire_stamp,
        ),
        outcome=dict(
            clean_working_416=bool(outcome_summary["clean_working_416"]),
            sim_retained=bool(outcome_summary["sim_retained"]),
            safety_contact_failure=bool(outcome_summary["safety_contact_failure"]),
            end_lift_mm=outcome_summary["end_lift_mm"],
            peak_torque_Nm=outcome_summary["peak_torque_Nm"],
            motion_min_loom_mm=outcome_summary["motion_min_loom_mm"],
            wire_stand_min_mm=outcome_summary["wire_stand_min_mm"],
            wire_table_min_mm=outcome_summary["wire_table_min_mm"],
        ),
    )
    return out


def run_oblique_ball_replay(
    manifest_path: Path,
    *,
    expected_manifest_sha256: str,
    out_dir: Path,
    mode: str = "equivalence",
    holdout32_lock_path: Path | None = None,
    expected_skeleton_sha256: str | None = None,
    expected_wire_stamp: str | None = None,
    bare_parent: Path | None = None,
    bare_sha256: str | None = None,
    plate_parent: Path | None = None,
    plate_sha256: str | None = None,
) -> dict:
    """Run guarded `ball232` oblique ball replay (`equivalence`, `controls`, or `full`) on a verified 416 export."""
    if mode not in ("equivalence", "controls", "full"):
        raise ValueError(f"Unsupported mode {mode!r}; expected 'equivalence', 'controls', or 'full'")

    t0 = monotonic()
    h32_cases = verify_oblique_ball_integrity(holdout32_lock_path)
    h32_map = dict(h32_cases)

    rig = rigs.load("slim")
    data416, pieces416, cov416, proof = load_verified_working_416(
        rig,
        manifest_path,
        expected_manifest_sha256=expected_manifest_sha256,
        expected_skeleton_sha256=expected_skeleton_sha256,
        expected_wire_stamp=expected_wire_stamp,
        bare_parent=bare_parent,
        bare_sha256=bare_sha256,
        plate_parent=plate_parent,
        plate_sha256=plate_sha256,
    )
    inert416 = inertia.resolve(rig, data416)
    solids416 = audits.Solids(data416)
    cad416 = sim_replay.contacts(rig, pieces416)

    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data416)
    if len(ref_names) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(f"Expected {EXPECTED_REFERENCE_PARTS} reference bodies, got {len(ref_names)}")
    ref_bounds = build_ref_loom_bounds(data416, ref_names)

    w_spec = build_locked_oblique_ball_spec()
    base_spec = build_locked_ball_spec()
    ball_fcl = object_fcl(w_spec.trial)
    ball_r_mm = float(w_spec.trial.size_mm[0])
    active_skel = proof.get("parents", {}).get("skeleton_sha256") or motion_guard.profile_sha()
    active_wire = proof.get("parents", {}).get("wire_stamp")
    cal_key = f"working416_manifest{expected_manifest_sha256[:8]}_wire_{active_wire}"

    def eval_one(spec: ObliqueBallSpec, clbl: str, off_kw=None, return_replay: bool = False, **kw):
        _validate_fixture_invariants(spec)
        kin: dict = {}
        rb, rep, _ = simulate_oblique_ball(
            rig, inert416, data416, spec, cad=cad416, solids=solids416,
            off_kw=off_kw or None, case_label=clbl, record_frames=True,
            calibration_key=cal_key, kinematics_out=kin, **kw,
        )
        curl = measure_trajectory_curl_gaps(
            rig, np.asarray(spec.trial.pre), np.asarray(spec.trial.grip),
            kin["targets"], kin["q"], kin["q_final"], float(kin["dt"]),
        )
        wire_clr = compute_motion_min_ref_clearances_mm(
            rig, ref_names, ref_bodies, ref_bvhs, ref_bounds, ball_fcl, ball_r_mm,
            kin["q"], kin["wrist"], kin["palm_quat"], kin["center"], kin["rotation"],
            _motion_sample_pairs(len(kin["q"]), float(kin["dt"])),
            stand_mm=float(spec.trial.stand_mm),
        )
        forb_peak = (
            float(rb["hood_peak_N"]) + float(rb["stator_peak_N"])
            + float(rb["nail_peak_N"]) + float(rb["metal_peak_N"])
        )
        safety_fail, clean_416 = evaluate_safety_and_clean(
            clean_whole_pickup_full_soft=bool(rb["clean_whole_pickup_full_soft"]),
            within_60deg_cmc=bool(rb["within_60deg_cmc"]),
            curl_rule_2_2mm_ok=bool(curl["curl_rule_2_2mm_ok"]),
            forb_peak_N=forb_peak,
            fixture_hits=int(rb["fixture_hits"]),
            self_hits=int(rb["self_hits"]),
            motion_min_loom_mm=float(wire_clr["motion_min_loom_mm"]),
            wire_table_min_mm=float(wire_clr["wire_table_min_mm"]),
            wire_stand_min_mm=wire_clr["wire_stand_min_mm"],
        )
        pks = _pad_peaks_from_replay(rep)
        max_other = max(pks["index"], pks["middle"], pks["ring"], pks["thumb"])
        pad_screen_ok = bool(pks["little"] <= PAD_LIMIT_LITTLE_N and max_other <= PAD_LIMIT_OTHER_N)
        rb.update(
            forb_peak_N=round(forb_peak, 4),
            safety_contact_failure=safety_fail,
            clean_working_416=clean_416,
            pk_pad_index_N=pks["index"],
            pk_pad_middle_N=pks["middle"],
            pk_pad_ring_N=pks["ring"],
            pk_pad_little_N=pks["little"],
            pk_pad_thumb_N=pks["thumb"],
            pad_force_screen_2N_5N_ok=pad_screen_ok,
        )
        rb.update(curl)
        rb.update(wire_clr)
        return (rb, rep) if return_replay else rb

    out_dir.mkdir(parents=True, exist_ok=True)
    replays_emitted: dict[str, str] = {}

    def save_replay(fname: str, rep: dict, spec: ObliqueBallSpec, clbl: str, off_kw: dict | None, row: dict) -> None:
        decorated = _decorate_replay_metadata(
            rep, spec=spec, case_label=clbl, offset_mm=off_kw,
            manifest_sha256=expected_manifest_sha256,
            skeleton_sha256=active_skel, wire_stamp=active_wire,
            outcome_summary=row,
        )
        (out_dir / fname).write_text(json.dumps(decorated, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        replays_emitted[clbl] = fname

    rows: list[dict] = []

    # 1. Nominal lift/hold (winner + baseline)
    nom_w, rep_nom = eval_one(w_spec, "nominal", None, return_replay=True)
    nom_w["split"] = "nominal"
    save_replay("ball232_nominal.replay.json", rep_nom, w_spec, "nominal", None, nom_w)
    rows.append(nom_w)

    if mode == "equivalence":
        # Representative former drop now recovered (`h32_22_o6`): paired baseline (drops) vs winner (recovers)
        kw_rec = h32_map[REPRESENTATIVE_RECOVERED_CASE]
        r_rec_base = eval_one(base_spec, REPRESENTATIVE_RECOVERED_CASE, kw_rec)
        r_rec_base.update(split="equivalence_recovered_baseline", **kw_rec)
        rows.append(r_rec_base)

        r_rec_w, rep_rec = eval_one(w_spec, REPRESENTATIVE_RECOVERED_CASE, kw_rec, return_replay=True)
        r_rec_w.update(split="equivalence_recovered_winner", **kw_rec)
        save_replay(f"ball232_{REPRESENTATIVE_RECOVERED_CASE}_recovered.replay.json", rep_rec, w_spec, REPRESENTATIVE_RECOVERED_CASE, kw_rec, r_rec_w)
        rows.append(r_rec_w)

        # Representative case still dropping on h32 (`h32_30_o6`): honest failure proof + replay JSON
        kw_drop = h32_map[REPRESENTATIVE_STILL_DROPPING_CASE]
        r_drop_w, rep_drop = eval_one(w_spec, REPRESENTATIVE_STILL_DROPPING_CASE, kw_drop, return_replay=True)
        r_drop_w.update(split="equivalence_still_dropping_winner", **kw_drop)
        save_replay(f"ball232_{REPRESENTATIVE_STILL_DROPPING_CASE}_drop.replay.json", rep_drop, w_spec, REPRESENTATIVE_STILL_DROPPING_CASE, kw_drop, r_drop_w)
        rows.append(r_drop_w)

        # Deliberately failed negative control (`unpowered_limp`)
        r_limp = eval_one(w_spec, "unpowered_limp", None, unpowered=True)
        r_limp["split"] = "control_negative"
        rows.append(r_limp)

        _write_csv(out_dir / "oblique_ball_equivalence.csv", rows)

    elif mode == "controls":
        w_open = replace(w_spec, trial=replace(w_spec.trial, grip=w_spec.trial.pre))
        for clbl, sp_c, kw_c in (
            ("held_open", w_open, {}),
            ("unpowered_limp", w_spec, dict(unpowered=True)),
            ("release", w_spec, dict(release=True)),
            ("zero_friction_mu0.001", w_spec, dict(mu=0.001)),
            ("slick_mu0.08", w_spec, dict(mu=CONTACT["slick_friction"])),
            ("half_step_dt0.0005", w_spec, dict(dt=0.0005)),
        ):
            rc = eval_one(sp_c, clbl, None, **kw_c)
            rc["split"] = "control"
            rows.append(rc)
        _write_csv(out_dir / "oblique_ball_controls.csv", rows)

    else:  # full: paired h32 + prior BLIND32 + all 6 controls
        h_new, h_base, p_new, ctrl_rows = [], [], [], []
        for clbl, kw in h32_cases:
            rn, rep = eval_one(w_spec, clbl, kw, return_replay=True)
            rn.update(split="holdout32_new", **kw)
            h_new.append(rn)
            if clbl == REPRESENTATIVE_RECOVERED_CASE:
                save_replay(f"ball232_{clbl}_recovered.replay.json", rep, w_spec, clbl, kw, rn)
            elif clbl == REPRESENTATIVE_STILL_DROPPING_CASE:
                save_replay(f"ball232_{clbl}_drop.replay.json", rep, w_spec, clbl, kw, rn)
            rb = eval_one(base_spec, clbl, kw)
            rb.update(split="holdout32_baseline", **kw)
            h_base.append(rb)
        for clbl, kw in BLIND32_BALL_GRIP224:
            rp = eval_one(w_spec, clbl, kw)
            rp.update(split="prior_blind32_new", **kw)
            p_new.append(rp)
        w_open = replace(w_spec, trial=replace(w_spec.trial, grip=w_spec.trial.pre))
        for clbl, sp_c, kw_c in (
            ("held_open", w_open, {}),
            ("unpowered_limp", w_spec, dict(unpowered=True)),
            ("release", w_spec, dict(release=True)),
            ("zero_friction_mu0.001", w_spec, dict(mu=0.001)),
            ("slick_mu0.08", w_spec, dict(mu=CONTACT["slick_friction"])),
            ("half_step_dt0.0005", w_spec, dict(dt=0.0005)),
        ):
            rc = eval_one(sp_c, clbl, None, **kw_c)
            rc["split"] = "control"
            ctrl_rows.append(rc)
        _write_csv(out_dir / "holdout32_new.csv", h_new)
        _write_csv(out_dir / "holdout32_baseline.csv", h_base)
        _write_csv(out_dir / "prior_blind32_new.csv", p_new)
        _write_csv(out_dir / "oblique_ball_controls.csv", ctrl_rows)
        rows.extend(h_new + h_base + p_new + ctrl_rows)

    recipe_out = dict(
        candidate_id=CANDIDATE_ID,
        fingerprint_sha256=LOCKED_OBLIQUE_FINGERPRINT_SHA256,
        th_lead=EXPECTED_TH_LEAD,
        tilt_x_deg=EXPECTED_TILT_X_DEG,
        trial=dump(w_spec.trial),
        not_a_full_solution=True,
        prior_ball232_reference=PRIOR_BALL232_REFERENCE,
    )
    (out_dir / "oblique_ball_recipe.json").write_text(json.dumps(recipe_out, indent=2) + "\n", encoding="utf-8")

    summary = dict(
        schema=OBLIQUE_BALL_SCHEMA,
        disclaimer=DISCLAIMER,
        mode=mode,
        candidate_id=CANDIDATE_ID,
        fingerprint_sha256=LOCKED_OBLIQUE_FINGERPRINT_SHA256,
        verified_inputs=dict(
            working_manifest_sha256=expected_manifest_sha256,
            bare_parent_sha256=bare_sha256,
            plate_parent_sha256=plate_sha256,
            skeleton_sha256=active_skel,
            wire_stamp=active_wire,
            total_parts=cov416["total_manifest_parts"],
            solid_parts=cov416["solid_part_count"],
            reference_parts=cov416["omitted_reference_count"],
        ),
        holdout32_canonical_sha256=HOLDOUT32_CANONICAL_SHA256,
        prior_ball232_reference=PRIOR_BALL232_REFERENCE,
        replays=replays_emitted,
        wall_s=round(monotonic() - t0, 2),
        results=rows,
    )
    (out_dir / "oblique_ball_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return summary


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--manifest", type=Path, required=True, help="Path to verified 416 working manifest.json")
    ap.add_argument("--expected-manifest-sha256", type=str, required=True, help="Full 64-hex SHA-256 of manifest.json")
    ap.add_argument("--expected-skeleton-sha256", type=str, default=None, help="Optional expected skeleton SHA-256")
    ap.add_argument("--expected-wire-stamp", type=str, default=None, help="Optional expected wire bank stamp")
    ap.add_argument("--bare-parent", type=Path, default=None, help="Optional bare 412 parent directory for full verify")
    ap.add_argument("--bare-sha256", type=str, default=None, help="Optional bare 412 manifest SHA-256")
    ap.add_argument("--plate-parent", type=Path, default=None, help="Optional Plate 443 parent directory for full verify")
    ap.add_argument("--plate-sha256", type=str, default=None, help="Optional Plate 443 manifest SHA-256")
    ap.add_argument("--holdout32-lock", type=Path, default=None, help="Optional ball231_holdout32_lock.json to verify against embedded array")
    ap.add_argument("--mode", choices=("equivalence", "controls", "full"), default="equivalence", help="Replay scope (default: equivalence)")
    ap.add_argument("--out-dir", type=Path, required=True, help="Output directory for JSON/CSV/replay files")
    return ap


def main(argv: list[str] | None = None) -> None:
    args = build_arg_parser().parse_args(argv)
    summary = run_oblique_ball_replay(
        args.manifest,
        expected_manifest_sha256=args.expected_manifest_sha256,
        out_dir=args.out_dir,
        mode=args.mode,
        holdout32_lock_path=args.holdout32_lock,
        expected_skeleton_sha256=args.expected_skeleton_sha256,
        expected_wire_stamp=args.expected_wire_stamp,
        bare_parent=args.bare_parent,
        bare_sha256=args.bare_sha256,
        plate_parent=args.plate_parent,
        plate_sha256=args.plate_sha256,
    )
    print(f"OBLIQUE_BALL ({summary['mode']}) complete in {summary['wall_s']} s -> {args.out_dir}")


if __name__ == "__main__":
    main()
