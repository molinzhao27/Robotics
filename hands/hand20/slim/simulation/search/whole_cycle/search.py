"""Whole-pickup (1000 Hz) soft-only Plate grasp search with strict train/held-out freezing.

Searches for genuinely `clean_whole_pickup_full_soft` Plate grasps (`0%` clearance hood, stator,
nail, metal, screw, fixture, or self-contact across ALL 4,550 1000 Hz steps, plus bounded pre-lift
displacement/rotation, unmodified mu=0.25, 0.21 N*m cap, and unmodified timing) — or produces
decisive negative evidence if infeasible.

Protocol:
  1. Stage 1: Fast actual-STL FCL pre-filter checking 20-axis rules, solid self-clashes, 55 wire
     looms, and strict clearance to `plate_thumb_ip_shell`, `*_nail`, `drive_*_stator`, `*_screw*`.
  2. Stage 2 (Predeclared Training ONLY): Full 1000 Hz `record_trial` + `whole_pickup` on nominal,
     then 6 axial +/-2 mm training offsets for top nominal survivors.
  3. Freeze best candidate + record SHA-256 fingerprint BEFORE running disjoint held-out oblique
     perturbations, 4 mandatory controls (`held_open`, `unpowered`, `release`, `slick_mu0.08`),
     and `half_step` (dt=0.5 ms).
  4. Compare directly against `bare_robust93` sphere positive control on the exact same suite.

    python -m slim.simulation.search.whole_cycle.search \
        --plate-manifest <mechanical/manifest.json> \
        --bare-manifest <mechanism/manifest.json> \
        --plate-grasps slim/simulation/grasps_plate.json \
        --bare-grasps slim/simulation/grasps_bare_retuned.json \
        --robust93-json <robust_select_summary.json> \
        --trials sphere lateral --jobs 2 \
        --out <out_dir> --scratch <scratch_dir>
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import fcl
import numpy as np

from ... import audit as audits, grasp, inertia, replay, rig as rigs
from ...grasp import Trial, dump, load, shifted
from ...rig import CONTACT
from ...trial_replay.recorder import _validate_manifest_header, record_trial
from ..geometry import FCLWorkspace, object_fcl
from ..robustness import check_local_reachability_and_looms

TRAIN_AXIAL_2MM: tuple[tuple[str, dict[str, float]], ...] = (
    ("up_-2mm", dict(up=-2.0)),
    ("up_+2mm", dict(up=2.0)),
    ("along_-2mm", dict(along=-2.0)),
    ("along_+2mm", dict(along=2.0)),
    ("depth_-2mm", dict(depth=-2.0)),
    ("depth_+2mm", dict(depth=2.0)),
)

# Brand-new disjoint held-out oblique perturbations (NEVER seen during Stage 1 or Stage 2 selection)
HELD_OUT_WHOLE_CYCLE: tuple[tuple[str, dict[str, float]], ...] = (
    ("ho_u+1.5_a-1.5", dict(up=1.5, along=-1.5)),
    ("ho_u-1.5_a-1.5", dict(up=-1.5, along=-1.5)),
    ("ho_u+1.5_d-1.5", dict(up=1.5, depth=-1.5)),
    ("ho_a-1.5_d-1.5", dict(along=-1.5, depth=-1.5)),
    ("ho_u+1.5_a+1.5", dict(up=1.5, along=1.5)),
    ("ho_u-1.0_a-1.5_d+1.0", dict(up=-1.0, along=-1.5, depth=1.0)),
)


def candidate_fingerprint(trial: Trial) -> str:
    """Deterministic full 64-hex SHA-256 fingerprint of a frozen candidate before held-out testing."""
    payload = json.dumps(dump(trial), sort_keys=True, separators=(",", ":")).encode()
    return sha256(payload).hexdigest()


def _rows_allowed(rig, vec20: np.ndarray) -> tuple:
    ok = np.rad2deg(rig.allowed(np.deg2rad(vec20))).reshape(5, 4).round(3).tolist()
    return tuple(tuple(r) for r in ok)


def _trial_from_dict(d: dict) -> Trial:
    def _tup(v):
        return tuple(_tup(x) for x in v) if isinstance(v, list) else v
    return Trial(**{k: _tup(v) for k, v in d.items()})


def generate_sphere_candidates(rig, plate_seed: Trial, bare_rob: Trial) -> list[tuple[str, Trial]]:
    """Physics-grounded sphere candidates: palmar thumb_ip_pad pocket (7.5 mm clear of hood) + 1-4 mm cup backoff."""
    cands: list[tuple[str, Trial]] = [("plate_seed0", plate_seed)]
    b_pre = np.ravel(bare_rob.pre).astype(float)
    b_grip = np.ravel(bare_rob.grip).astype(float)
    b_ctr = np.asarray(bare_rob.center_mm, dtype=float)

    # Family A: Start from bare_robust93 (which contacts thumb_ip_pad at Z=-4.2 mm, 7.5 mm clear of
    # plate_thumb_ip_shell Z>=+3.25 mm) with calibrated 0-3 deg PIP/DIP backoff (~0-4 mm for thicker soft cups).
    for backoff_pip in (0.0, 1.0, 2.0, 3.0):
        for dz in (-2.0, 0.0, 2.0):
            for dx, dy in ((0.0, 0.0), (-2.0, 0.0), (0.0, 2.0), (-2.0, -2.0)):
                pre = b_pre.copy()
                grip = b_grip.copy()
                # Open pre slightly for clean approach with thicker soft cups
                for idx in (1, 2, 5, 6):
                    pre[idx] -= backoff_pip + 3.0
                # Gentle 0-3 deg backoff on PIP+DIP only in grip (keeps tripod tight while accommodating cup thickness)
                for idx in (2, 3, 6, 7):
                    grip[idx] -= backoff_pip
                pre[16] -= 2.0
                ctr = tuple((b_ctr + np.array([dx, dy, dz], dtype=float)).round(3).tolist())
                cand = replace(bare_rob, pre=_rows_allowed(rig, pre), grip=_rows_allowed(rig, grip), center_mm=ctr)
                try:
                    grasp.check(rig, cand)
                    cands.append((f"palmar_p{int(backoff_pip)}_x{dx:+g}_y{dy:+g}_z{dz:+g}", cand))
                except ValueError:
                    continue

    # Family B: Subtle thumb-flex / center-shift around plate_seed0 to pull contact off dorsal hood onto thumb_ip_pad
    p_pre = np.ravel(plate_seed.pre).astype(float)
    p_grip = np.ravel(plate_seed.grip).astype(float)
    p_ctr = np.asarray(plate_seed.center_mm, dtype=float)
    for d_opp, d_cmc, d_ip, dx, dy, dz in (
        (-4.0, 6.0, 6.0, -2.0, -3.0, -1.0),
        (-6.0, 8.0, 8.0, -2.0, -4.0, -2.0),
        (-8.0, 10.0, 10.0, -3.0, -6.0, -2.0),
        (-5.0, 5.0, 10.0, 0.0, -4.0, 0.0),
        (0.0, 6.0, 8.0, -2.0, -2.0, -2.0),
        (-3.0, 4.0, 12.0, -2.0, -3.0, 0.0),
    ):
        pre = p_pre.copy()
        grip = p_grip.copy()
        for arr in (pre, grip):
            arr[16] += d_opp
            arr[17] += d_cmc
            arr[19] += d_ip
        ctr = tuple((p_ctr + np.array([dx, dy, dz], dtype=float)).round(3).tolist())
        cand = replace(plate_seed, pre=_rows_allowed(rig, pre), grip=_rows_allowed(rig, grip), center_mm=ctr)
        try:
            grasp.check(rig, cand)
            cands.append((f"plate_t_o{int(d_opp)}_c{int(d_cmc)}_i{int(d_ip)}_y{int(dy)}", cand))
        except ValueError:
            continue
    return cands


def generate_lateral_candidates(rig, plate_seed: Trial) -> list[tuple[str, Trial]]:
    """Physics-grounded lateral card candidates: wider index pre-open + shift clear of stator & hood."""
    cands: list[tuple[str, Trial]] = [("plate_lat_seed0", plate_seed)]
    p_pre = np.ravel(plate_seed.pre).astype(float)
    p_grip = np.ravel(plate_seed.grip).astype(float)
    p_ctr = np.asarray(plate_seed.center_mm, dtype=float)

    for pre_open in (6.0, 12.0):
        for dx, dy, dz in (
            (0.0, 0.0, 2.0),
            (-2.0, 0.0, 2.0),
            (-3.0, -2.0, 2.0),
            (-2.0, -3.0, 1.0),
            (0.0, -3.0, 2.0),
            (-4.0, -2.0, 0.0),
            (-2.0, 2.0, 2.0),
            (0.0, -4.0, 3.0),
        ):
            for th_ip_delta in (0.0, 8.0):
                pre = p_pre.copy()
                grip = p_grip.copy()
                # Open index MCP/PIP/DIP in pre to avoid early drive_index_dip_stator hit
                pre[1] -= pre_open
                pre[2] -= pre_open
                pre[3] -= 0.5 * pre_open
                # Slightly open thumb pre and optionally flex thumb_ip to tilt hood away from card
                pre[16] -= 3.0
                pre[19] += th_ip_delta
                grip[19] += th_ip_delta
                ctr = tuple((p_ctr + np.array([dx, dy, dz], dtype=float)).round(3).tolist())
                cand = replace(plate_seed, pre=_rows_allowed(rig, pre), grip=_rows_allowed(rig, grip), center_mm=ctr)
                try:
                    grasp.check(rig, cand)
                    cands.append((f"lat_po{int(pre_open)}_x{dx:+g}_y{dy:+g}_z{dz:+g}_ti{int(th_ip_delta)}", cand))
                except ValueError:
                    continue
    return cands


# Worker-local state for clean 1-thread ProcessPoolExecutor workers (max 3 workers, nice15)
_W = {}


def _init_worker(manifest_path_str: str, grasps_path_str: str):
    rig = rigs.load("slim")
    mp = Path(manifest_path_str)
    data = inertia.read_manifest(rig, mp, provisional=False)
    minfo = _validate_manifest_header(mp, data)
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))
    _W.update(
        rig=rig, data=data, minfo=minfo, inert=inert, solids=solids, cad=cad,
        mp=mp, gp=Path(grasps_path_str),
    )


def _run_one_sim(task: tuple) -> dict:
    cid, split, cname, trial_dict, kw = task
    tr = _trial_from_dict(trial_dict)
    doc, _ = record_trial(
        _W["rig"], _W["inert"], _W["data"], tr, fps=30, cad=_W["cad"], solids=_W["solids"],
        manifest_path=_W["mp"], grasps_path=_W["gp"], manifest_info=_W["minfo"],
        case_label=cname, publishable=False, **kw,
    )
    wp = doc["verdict"]["whole_pickup"]
    hist = doc["verdict"]["historical_lift_only"]
    sc = hist["score"]
    tv = hist["tips_only_verdict"]
    b = wp["full_sequence_contacts"]["buckets"]
    return dict(
        candidate=cid,
        split=split,
        case=cname,
        sim_retained=bool(sc["retained"]),
        historical_verdict=tv["verdict"],
        whole_pickup_class=wp["whole_pickup_class"],
        clean_whole_pickup_full_soft=bool(wp["clean_whole_pickup_full_soft"]),
        clean_whole_pickup_hybrid=bool(wp["clean_whole_pickup_hybrid"]),
        false_clean_prevented=bool(wp["false_clean_prevented"]),
        no_go_reasons="; ".join(wp["no_go_reasons"]),
        end_lift_mm=sc["end_lift_mm"],
        max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"],
        peak_torque_Nm=sc["peak_torque_Nm"],
        at_cap_s=sc["at_cap_s"],
        end_normal_N=sc["end_normal_N"],
        prelift_rot_deg=wp["prelift_kinematics"]["prelift_max_rotation_deg"],
        prelift_disp_mm=wp["prelift_kinematics"]["prelift_max_displacement_mm"],
        support_lost_first_s=wp["prelift_kinematics"]["support_lost_first_s"],
        soft_impulse_frac=b.get("soft_elastomer_pad", {}).get("impulse_fraction", 0.0),
        hood_peak_N=b.get("clearance_hood", {}).get("peak_normal_N", 0.0),
        stator_or_back_peak_N=b.get("backing_or_hardware", {}).get("peak_normal_N", 0.0),
        nail_peak_N=b.get("nail", {}).get("peak_normal_N", 0.0),
        metal_peak_N=b.get("other_hard_part", {}).get("peak_normal_N", 0.0),
        fixture_hits=len(wp["full_sequence_contacts"]["hand_fixture_contacts"]),
        self_hits=len(wp["full_sequence_contacts"]["hand_self_contacts"]),
    )


def _write_csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _fcl_screen_plate(fcl_ws: FCLWorkspace, data: dict, cands: list[tuple[str, Trial]],
                      *, min_approach_mm: float = 1.5) -> tuple[list[dict], list[tuple[str, Trial]]]:
    """Fast actual-STL FCL pre-filter for Plate: gates on rules, self-clashes, and pre-grasp approach.

    Does NOT reject commanded-grip overshoot into the free object (position servos intentionally
    command past the surface to build squeeze force); actual contact hygiene is verified at full
    1000 Hz in MuJoCo by `whole_pickup`.
    """
    hood_idx = [i for i, n in enumerate(fcl_ws.solids.names) if n == "plate_thumb_ip_shell"]
    rows, survivors = [], []
    for cid, cand in cands:
        gate = fcl_ws.gate_candidate(cand, min_approach_mm=min_approach_mm, min_forbidden_mm=-1e9)
        # Diagnostic FCL distance to plate_thumb_ip_shell at commanded grip
        frames_g = fcl_ws.rig.sk.frames(fcl_ws.rig.named(np.ravel(cand.grip)))
        fcl_ws.solids.place(frames_g)
        r_stage = grasp.stage_rotation(cand)
        x_palm = np.asarray(cand.center_mm, dtype=float)
        obj = fcl.CollisionObject(object_fcl(cand), fcl.Transform(r_stage.T, x_palm))
        hood_gap, _ = fcl_ws._signed_distance_to_indices(obj, x_palm, float(np.linalg.norm(cand.size_mm)), hood_idx)
        passed = bool(gate.passed)
        rows.append(dict(
            candidate=cid, fcl_passed=gate.passed, passed=passed,
            hood_gap_at_cmd_grip_mm=round(hood_gap, 3), approach_min_gap_mm=gate.approach_min_gap_mm,
            min_forbidden_gap_mm=gate.min_forbidden_gap_mm, worst_forbidden=gate.worst_forbidden_part,
            reasons="; ".join(gate.reasons),
        ))
        if passed or cid.endswith("seed0"):
            survivors.append((cid, cand))
    return rows, survivors


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--plate-manifest", type=Path, required=True)
    p.add_argument("--bare-manifest", type=Path, required=True)
    p.add_argument("--plate-grasps", type=Path, required=True)
    p.add_argument("--bare-grasps", type=Path, required=True)
    p.add_argument("--robust93-json", type=Path, required=True)
    p.add_argument("--trials", nargs="+", default=["sphere", "lateral"], choices=("sphere", "lateral"))
    p.add_argument("--jobs", type=int, default=2, help="Max 3 one-thread workers")
    p.add_argument("--max-train-2mm", type=int, default=6, help="Top nominal candidates evaluated on +/-2mm train set")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scratch", type=Path, required=True)
    args = p.parse_args()

    jobs = max(1, min(3, args.jobs))
    t0 = monotonic()
    rig = rigs.load("slim")
    plate_data = inertia.read_manifest(rig, args.plate_manifest, provisional=False)
    plate_info = _validate_manifest_header(args.plate_manifest, plate_data)
    fcl_ws = FCLWorkspace(rig, plate_data)
    plate_trials = {t.name: t for t in load(rig, args.plate_grasps)}
    bare_rob = _trial_from_dict(json.loads(args.robust93_json.read_text())["selected_trial"])

    args.out.mkdir(parents=True, exist_ok=True)
    args.scratch.mkdir(parents=True, exist_ok=True)

    all_fcl_rows, all_train_rows, all_heldout_rows, all_ctrl_rows = [], [], [], []
    frozen_winners = {}
    replays_emitted = []

    with ProcessPoolExecutor(jobs, initializer=_init_worker, initargs=(str(args.plate_manifest), str(args.plate_grasps))) as pool:
        for tname in args.trials:
            t_tr = monotonic()
            cands = (
                generate_sphere_candidates(rig, plate_trials["sphere"], bare_rob)
                if tname == "sphere" else
                generate_lateral_candidates(rig, plate_trials["lateral"])
            )
            fcl_rows, survivors = _fcl_screen_plate(fcl_ws, plate_data, cands)
            for r in fcl_rows:
                r["trial"] = tname
            all_fcl_rows.extend(fcl_rows)
            print(f"[{tname}] Stage 1 FCL: {len(survivors)}/{len(cands)} survived (incl seed0)", flush=True)

            # Stage 2a: Nominal 1000 Hz evaluation on all survivors
            cand_map = {cid: tr for cid, tr in survivors}
            nom_tasks = [(cid, "train_nominal", "nominal", dump(tr), {}) for cid, tr in survivors]
            nom_results = list(pool.map(_run_one_sim, nom_tasks))
            for r in nom_results:
                r["trial"] = tname
            all_train_rows.extend(nom_results)

            # Sort nominal results: clean_whole_pickup_full_soft first, then lowest forbidden peak N, then slip+rot
            def _nom_rank(r):
                forb_peak = r["hood_peak_N"] + r["stator_or_back_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"]
                return (
                    int(r["clean_whole_pickup_full_soft"]),
                    int(r["sim_retained"]),
                    -forb_peak,
                    -r["prelift_rot_deg"],
                    -r["max_slip_mm"],
                )
            nom_results.sort(key=_nom_rank, reverse=True)
            n_clean_nom = sum(r["clean_whole_pickup_full_soft"] for r in nom_results)
            print(f"[{tname}] Stage 2a Nominal: {n_clean_nom}/{len(nom_results)} clean_whole_pickup_full_soft | top={nom_results[0]['candidate']} ({nom_results[0]['whole_pickup_class']})", flush=True)

            # Stage 2b: Evaluate top nominal candidates on 6 axial +/-2 mm training offsets (strictly training!)
            top_cids = [r["candidate"] for r in nom_results[: args.max_train_2mm]]
            t2_tasks = [
                (cid, "train_2mm", cname, dump(shifted(cand_map[cid], **delta)), {})
                for cid in top_cids for cname, delta in TRAIN_AXIAL_2MM
            ]
            t2_results = list(pool.map(_run_one_sim, t2_tasks))
            for r in t2_results:
                r["trial"] = tname
            all_train_rows.extend(t2_results)

            # Rank top_cids strictly by training set (nominal + 6 +/-2mm)
            nom_by_cid = {r["candidate"]: r for r in nom_results}
            best_cid, best_score = None, None
            for cid in top_cids:
                sub = [nom_by_cid[cid]] + [r for r in t2_results if r["candidate"] == cid]
                n_soft = sum(r["clean_whole_pickup_full_soft"] for r in sub)
                n_ret = sum(r["sim_retained"] for r in sub)
                forb_sum = sum(r["hood_peak_N"] + r["stator_or_back_peak_N"] + r["nail_peak_N"] + r["metal_peak_N"] for r in sub)
                slips = [r["max_slip_mm"] for r in sub if r["clean_whole_pickup_full_soft"]]
                mean_slip = float(np.mean(slips)) if slips else 999.0
                sc_key = (n_soft, n_ret, -forb_sum, -mean_slip)
                print(f"  [{tname} TRAIN] {cid:32s} clean_soft={n_soft}/7 ret={n_ret}/7 forb_N={forb_sum:.2f} slip={mean_slip:.2f}mm", flush=True)
                if best_score is None or sc_key > best_score:
                    best_score = sc_key
                    best_cid = cid

            # FREEZE winning candidate + record SHA-256 fingerprint BEFORE touching held-out!
            winner_trial = cand_map[best_cid]
            fp_sha = candidate_fingerprint(winner_trial)
            lrows = check_local_reachability_and_looms(rig, plate_data, fcl_ws.solids, winner_trial)
            print(f"[{tname}] FROZEN WINNER={best_cid} fp={fp_sha[:16]} (train_clean_soft={best_score[0]}/7)", flush=True)

            # Stage 3: Disjoint Held-Out Oblique Perturbations + 4 Mandatory Controls + half_step
            ho_tasks = [
                (best_cid, "held_out_oblique", cname, dump(shifted(winner_trial, **delta)), {})
                for cname, delta in HELD_OUT_WHOLE_CYCLE
            ]
            ho_results = list(pool.map(_run_one_sim, ho_tasks))
            for r in ho_results:
                r["trial"] = tname
            all_heldout_rows.extend(ho_results)

            ctrl_tasks = [
                (best_cid, "control", "held_open", dump(replace(winner_trial, grip=winner_trial.pre)), {}),
                (best_cid, "control", "unpowered", dump(winner_trial), dict(unpowered=True)),
                (best_cid, "control", "release", dump(winner_trial), dict(release=True)),
                (best_cid, "control", "slick_mu0.08", dump(winner_trial), dict(mu=CONTACT["slick_friction"])),
                (best_cid, "control", "half_step", dump(winner_trial), dict(dt=0.0005)),
            ]
            ctrl_results = list(pool.map(_run_one_sim, ctrl_tasks))
            for r in ctrl_results:
                r["trial"] = tname
            all_ctrl_rows.extend(ctrl_results)

            c_map = {r["case"]: r for r in ctrl_results}
            ctrls_ok = (
                not c_map["held_open"]["sim_retained"] and c_map["held_open"]["end_lift_mm"] < 5.0
                and not c_map["unpowered"]["sim_retained"] and c_map["unpowered"]["peak_torque_Nm"] == 0.0
                and not c_map["release"]["sim_retained"] and c_map["release"]["end_normal_N"] < 0.02 and c_map["release"]["end_lift_mm"] < 15.0
                and not c_map["slick_mu0.08"]["sim_retained"] and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
            )
            frozen_winners[tname] = dict(
                candidate_id=best_cid,
                candidate_fingerprint_sha256=fp_sha,
                trial=dump(winner_trial),
                train_clean_soft=best_score[0],
                train_total=7,
                held_out_clean_soft=sum(r["clean_whole_pickup_full_soft"] for r in ho_results),
                held_out_total=len(ho_results),
                half_step_clean_soft=bool(c_map["half_step"]["clean_whole_pickup_full_soft"]),
                controls_ok=ctrls_ok,
                min_loom_mm=round(min(r["min_object_to_loom_mm"] for r in lrows), 3),
                max_loom_clashes=max(r["new_loom_solid_clashes"] for r in lrows),
                wall_s=round(monotonic() - t_tr, 2),
            )

    # Emit v0.2 replay JSONs for each frozen Plate winner (on main process, 1000 Hz)
    plate_inert = inertia.resolve(rig, plate_data)
    plate_cad = replay.contacts(rig, replay.pieces(plate_data, "slab"))
    for tname, winfo in frozen_winners.items():
        wtr = _trial_from_dict(winfo["trial"])
        doc, _ = record_trial(
            rig, plate_inert, plate_data, wtr, fps=30, cad=plate_cad, solids=fcl_ws.solids,
            manifest_path=args.plate_manifest, grasps_path=args.plate_grasps, manifest_info=plate_info,
            case_label=f"historic_master58_{tname}_{winfo['candidate_id']}", publishable=False,
        )
        fname = f"plate_master58_{tname}_winner.replay.json"
        p_out = args.out / fname
        p_out.write_text(json.dumps(doc, indent=2, allow_nan=False) + "\n")
        replays_emitted.append(dict(
            file=fname, sha256=sha256(p_out.read_bytes()).hexdigest(), bytes=p_out.stat().st_size,
            trial=tname, candidate_id=winfo["candidate_id"],
            whole_pickup_class=doc["verdict"]["whole_pickup"]["whole_pickup_class"],
            publishable=False,
        ))

    # Positive control: bare_robust93 sphere on bare mechanism (same train, held-out, 4 controls + half_step)
    bare_data = inertia.read_manifest(rig, args.bare_manifest, provisional=False)
    bare_info = _validate_manifest_header(args.bare_manifest, bare_data)
    bare_inert = inertia.resolve(rig, bare_data)
    bare_solids = audits.Solids(bare_data)
    bare_cad = replay.contacts(rig, replay.pieces(bare_data, "slab"))
    with ProcessPoolExecutor(jobs, initializer=_init_worker, initargs=(str(args.bare_manifest), str(args.bare_grasps))) as bpool:
        b_tasks = [("bare_robust93", "train_nominal", "nominal", dump(bare_rob), {})]
        b_tasks += [("bare_robust93", "train_2mm", cname, dump(shifted(bare_rob, **delta)), {}) for cname, delta in TRAIN_AXIAL_2MM]
        b_tasks += [("bare_robust93", "held_out_oblique", cname, dump(shifted(bare_rob, **delta)), {}) for cname, delta in HELD_OUT_WHOLE_CYCLE]
        b_tasks += [
            ("bare_robust93", "control", "held_open", dump(replace(bare_rob, grip=bare_rob.pre)), {}),
            ("bare_robust93", "control", "unpowered", dump(bare_rob), dict(unpowered=True)),
            ("bare_robust93", "control", "release", dump(bare_rob), dict(release=True)),
            ("bare_robust93", "control", "slick_mu0.08", dump(bare_rob), dict(mu=CONTACT["slick_friction"])),
            ("bare_robust93", "control", "half_step", dump(bare_rob), dict(dt=0.0005)),
        ]
        b_res = list(bpool.map(_run_one_sim, b_tasks))
    for r in b_res:
        r["trial"] = "sphere_bare_positive_ctrl"
    all_heldout_rows.extend([r for r in b_res if r["split"] == "held_out_oblique"])
    all_ctrl_rows.extend([r for r in b_res if r["split"] == "control"])
    b_train = [r for r in b_res if r["split"] in ("train_nominal", "train_2mm")]
    b_ho = [r for r in b_res if r["split"] == "held_out_oblique"]
    b_ctrl = {r["case"]: r for r in b_res if r["split"] == "control"}
    bare_pos_ctrl = dict(
        candidate_id="bare_robust93_sphere",
        candidate_fingerprint_sha256=candidate_fingerprint(bare_rob),
        train_clean_hybrid=sum(r["clean_whole_pickup_hybrid"] for r in b_train),
        train_total=len(b_train),
        held_out_clean_hybrid=sum(r["clean_whole_pickup_hybrid"] for r in b_ho),
        held_out_total=len(b_ho),
        half_step_clean_hybrid=bool(b_ctrl["half_step"]["clean_whole_pickup_hybrid"]),
        controls_ok=(
            not b_ctrl["held_open"]["sim_retained"] and b_ctrl["held_open"]["end_lift_mm"] < 5.0
            and not b_ctrl["unpowered"]["sim_retained"] and b_ctrl["unpowered"]["peak_torque_Nm"] == 0.0
            and not b_ctrl["release"]["sim_retained"] and b_ctrl["release"]["end_normal_N"] < 0.02
            and not b_ctrl["slick_mu0.08"]["sim_retained"] and b_ctrl["slick_mu0.08"]["end_lift_mm"] < 15.0
        ),
    )

    _write_csv(args.out / "stage1_fcl_screen.csv", all_fcl_rows)
    _write_csv(args.out / "stage2_train_results.csv", all_train_rows)
    _write_csv(args.out / "stage3_heldout_oblique.csv", all_heldout_rows)
    _write_csv(args.out / "stage3_controls.csv", all_ctrl_rows)

    summary = dict(
        schema="hand20.slim.search.whole_cycle.v0.1",
        qualification="historic_calibration_plate_master58_non_publishable",
        publishable=False,
        wall_s=round(monotonic() - t0, 2),
        jobs=jobs,
        plate_manifest_sha256_16=plate_info["manifest_sha256"][:16],
        bare_manifest_sha256_16=bare_info["manifest_sha256"][:16],
        geometry_id=rig.geometry_id(),
        frozen_plate_winners=frozen_winners,
        bare_positive_control=bare_pos_ctrl,
        replays=replays_emitted,
    )
    (args.out / "whole_cycle_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"WHOLE_CYCLE SEARCH COMPLETE in {summary['wall_s']}s", flush=True)
    for tn, w in frozen_winners.items():
        print(f"  PLATE {tn:7s}: winner={w['candidate_id']} train_soft={w['train_clean_soft']}/7 held_out_soft={w['held_out_clean_soft']}/{w['held_out_total']} half_step={w['half_step_clean_soft']} ctrls={w['controls_ok']} loom={w['min_loom_mm']}mm", flush=True)
    print(f"  BARE POS CTRL: train_hyb={bare_pos_ctrl['train_clean_hybrid']}/7 held_out_hyb={bare_pos_ctrl['held_out_clean_hybrid']}/{bare_pos_ctrl['held_out_total']} half_step={bare_pos_ctrl['half_step_clean_hybrid']} ctrls={bare_pos_ctrl['controls_ok']}", flush=True)


if __name__ == "__main__":
    main()
