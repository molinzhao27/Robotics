"""Portable locked-recipe replay runner for interim/new CAD manifests (`short_card`).

Replays locked `short_card` recipes verbatim against a target mechanical manifest (e.g. interim
`preplate179` on `base186`) with unchanged MuJoCo physics, unchanged `whole_pickup` + `score.score`
gates, unchanged `TRAIN_WORLD_2MM` and `NEW_HELD_OUT_SHORTCARD177` splits, 4 mandatory physics
controls, `half_step`, 30 fps replay JSON, exact `1000 Hz` effort sidecar, and strict `thumb_cmc`
command/actual bound enforcement.

Keeps interim evidence strictly distinct from historic `master58` outputs.
"""
from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path
from time import monotonic

import mujoco as mj

from .. import audit as audits, inertia, replay, rig as rigs
from ..rig import CONTACT
from ..trial_replay.recorder import _validate_manifest_header
from ..search.card_balance.search import _bs_from_dict, balanced_fingerprint
from ..search.card_oblique.search import TRAIN_WORLD_2MM
from .search import (
    NEW_HELD_OUT_SHORTCARD177,
    _emit_replay_and_sidecar,
    _row_from_sim,
    _write_csv,
    simulate_short_card,
    verify_locked_split,
)


def verify_locked_recipe_fingerprint(spec_dict: dict, expected_fingerprint: str) -> tuple[object, str]:
    """Deserialize a locked recipe and fail closed if its SHA-256 fingerprint does not match."""
    if not expected_fingerprint or not isinstance(expected_fingerprint, str):
        raise ValueError("Missing expected_fingerprint for locked recipe replay")
    spec = _bs_from_dict(spec_dict)
    fp = balanced_fingerprint(spec)
    if fp != expected_fingerprint:
        raise ValueError(
            f"Locked recipe fingerprint mismatch: computed {fp}, expected {expected_fingerprint}"
        )
    return spec, fp


def replay_one_locked(
    rig,
    inert,
    data: dict,
    minfo: dict,
    solids: audits.Solids,
    cad,
    spec_dict: dict,
    *,
    limit_deg: float,
    tag: str,
    qualification: str,
    out_dir: Path,
    expected_fingerprint: str,
) -> dict:
    t0 = monotonic()
    spec, fp = verify_locked_recipe_fingerprint(spec_dict, expected_fingerprint)

    # Nominal + 30 fps replay + 1000 Hz effort sidecar
    sc_n, wp_n, tm_n, ta_n, rec_n, eff_n = simulate_short_card(
        rig,
        inert,
        data,
        spec,
        cad=cad,
        solids=solids,
        limit_deg=limit_deg,
        case_label=f"{tag}_nominal",
        record_frames=True,
        fps=30,
        return_effort_arrays=True,
    )
    nom_row = _row_from_sim(spec, "train_nominal", "nominal", sc_n, wp_n, tm_n, ta_n)

    # Unchanged TRAIN_WORLD_2MM split
    train_rows = [nom_row]
    for cname, off in TRAIN_WORLD_2MM:
        sc, wp, tm, ta, _, _ = simulate_short_card(
            rig,
            inert,
            data,
            spec,
            cad=cad,
            solids=solids,
            limit_deg=limit_deg,
            world_offset_mm=off,
            case_label=cname,
        )
        train_rows.append(_row_from_sim(spec, "train_2mm", cname, sc, wp, tm, ta))
    _write_csv(out_dir / f"{tag}_train_results.csv", train_rows)

    # Unchanged NEW_HELD_OUT_SHORTCARD177 split
    ho_rows = []
    for cname, off in NEW_HELD_OUT_SHORTCARD177:
        sc, wp, tm, ta, _, _ = simulate_short_card(
            rig,
            inert,
            data,
            spec,
            cad=cad,
            solids=solids,
            limit_deg=limit_deg,
            world_offset_mm=off,
            case_label=cname,
        )
        ho_rows.append(_row_from_sim(spec, "held_out_new177", cname, sc, wp, tm, ta))
    _write_csv(out_dir / f"{tag}_heldout_new177.csv", ho_rows)

    # 4 mandatory controls + half_step
    w_open = replace(
        spec,
        oblique=replace(spec.oblique, trial=replace(spec.oblique.trial, grip=spec.oblique.trial.pre)),
    )
    ctrl_specs = [
        (w_open, "held_open", {}),
        (spec, "unpowered", dict(unpowered=True)),
        (spec, "release", dict(release=True)),
        (spec, "slick_mu0.08", dict(mu=CONTACT["slick_friction"])),
        (spec, "half_step", dict(dt=0.0005)),
    ]
    ctrl_rows = []
    for c_spec, cname, kw in ctrl_specs:
        sc, wp, tm, ta, _, _ = simulate_short_card(
            rig, inert, data, c_spec, cad=cad, solids=solids, limit_deg=limit_deg, case_label=cname, **kw
        )
        ctrl_rows.append(_row_from_sim(c_spec, "control", cname, sc, wp, tm, ta))
    _write_csv(out_dir / f"{tag}_controls.csv", ctrl_rows)

    artifacts = _emit_replay_and_sidecar(
        out_dir,
        f"{tag}_locked_replay",
        rig,
        data,
        minfo,
        spec,
        sc_n,
        wp_n,
        tm_n,
        ta_n,
        rec_n,
        eff_n,
        case_label=f"{tag}_{spec.oblique.name}",
        qualification=qualification,
    )

    c_map = {r["case"]: r for r in ctrl_rows}
    ctrls_ok = (
        not c_map["held_open"]["sim_retained"]
        and c_map["held_open"]["end_lift_mm"] < 5.0
        and not c_map["unpowered"]["sim_retained"]
        and c_map["unpowered"]["peak_torque_Nm"] == 0.0
        and not c_map["release"]["sim_retained"]
        and c_map["release"]["end_normal_N"] < 0.02
        and c_map["release"]["end_lift_mm"] < 15.0
        and not c_map["slick_mu0.08"]["sim_retained"]
        and c_map["slick_mu0.08"]["end_lift_mm"] < 15.0
    )

    res = dict(
        tag=tag,
        qualification=qualification,
        candidate_id=spec.oblique.name,
        fingerprint_sha256=fp,
        limit_deg=limit_deg,
        wall_s=round(monotonic() - t0, 2),
        nominal_clean_bounded_soft=bool(nom_row["clean_bounded_soft"]),
        nominal_whole_pickup_class=nom_row["whole_pickup_class"],
        nominal_end_lift_mm=nom_row["end_lift_mm"],
        nominal_max_slip_mm=nom_row["max_slip_mm"],
        nominal_prelift_rot_deg=nom_row["prelift_rot_deg"],
        nominal_no_go_reasons=nom_row["no_go_reasons"],
        nominal_thumb_cmc_audit=ta_n,
        contact_timing_nominal=tm_n,
        train_clean_bounded_soft=sum(r["clean_bounded_soft"] for r in train_rows),
        train_bounded_ok=sum(r["thumb_cmc_bounded_ok"] for r in train_rows),
        train_retained=sum(r["sim_retained"] for r in train_rows),
        train_total=len(train_rows),
        train_max_actual_thumb_cmc_deg=round(max(r["max_actual_thumb_cmc_deg"] for r in train_rows), 4),
        held_out_clean_bounded_soft=sum(r["clean_bounded_soft"] for r in ho_rows),
        held_out_bounded_ok=sum(r["thumb_cmc_bounded_ok"] for r in ho_rows),
        held_out_retained=sum(r["sim_retained"] for r in ho_rows),
        held_out_total=len(ho_rows),
        held_out_max_actual_thumb_cmc_deg=round(max(r["max_actual_thumb_cmc_deg"] for r in ho_rows), 4),
        half_step_clean_bounded_soft=bool(c_map["half_step"]["clean_bounded_soft"]),
        half_step_bounded_ok=bool(c_map["half_step"]["thumb_cmc_bounded_ok"]),
        half_step_max_actual_thumb_cmc_deg=c_map["half_step"]["max_actual_thumb_cmc_deg"],
        controls_ok=ctrls_ok,
        **artifacts,
    )
    print(
        f"[INTERIM {tag}] {spec.oblique.name} train={res['train_clean_bounded_soft']}/7 "
        f"ho={res['held_out_clean_bounded_soft']}/6 half={res['half_step_clean_bounded_soft']} "
        f"ctrls={ctrls_ok} max_act_train={res['train_max_actual_thumb_cmc_deg']}deg "
        f"max_act_ho={res['held_out_max_actual_thumb_cmc_deg']}deg",
        flush=True,
    )
    return res


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--source-summary", type=Path, required=True)
    p.add_argument("--study-keys", nargs="+", default=["limit_60deg", "limit_55deg"])
    p.add_argument("--qualification", default="interim_preplate179_non_publishable_distinct_from_historic")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()

    t_all = monotonic()
    split_sha = verify_locked_split()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.manifest, provisional=False)
    minfo = _validate_manifest_header(args.manifest, data)
    if minfo["variant"] != "mechanical" or minfo["part_count"] != 446 or minfo["provisional"]:
        raise SystemExit(f"Manifest failed strict 446 mechanical neutral gate: {minfo}")
    inert = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = replay.contacts(rig, replay.pieces(data, "slab"))

    src = json.loads(args.source_summary.read_text(encoding="utf-8"))
    args.out.mkdir(parents=True, exist_ok=True)

    replays = {}
    for skey in args.study_keys:
        st = src["studies"][skey]
        fw = st["frozen_winner"]
        replays[skey] = replay_one_locked(
            rig,
            inert,
            data,
            minfo,
            solids,
            cad,
            fw["spec"],
            limit_deg=float(st["limit_deg"]),
            tag=f"interim_{skey}",
            qualification=args.qualification,
            out_dir=args.out,
            expected_fingerprint=fw.get("fingerprint_sha256", ""),
        )

    src_manifest_sha = src.get("plate_manifest_sha256")
    src_geom_id = src.get("geometry_id")
    summary = dict(
        schema="hand20.slim.short_card.interim_replay.v0.1",
        qualification=args.qualification,
        eligible_or_publishable=False,
        publishable=False,
        distinct_from_historic_master58=True,
        locked_split_sha256=split_sha,
        source_manifest_sha256=src_manifest_sha,
        source_geometry_id=src_geom_id,
        cad_manifest_changed=(src_manifest_sha is not None and src_manifest_sha != minfo["manifest_sha256"]),
        wall_s=round(monotonic() - t_all, 2),
        manifest_info=minfo,
        geometry_id=rig.geometry_id(),
        mujoco_version=mj.__version__,
        replays=replays,
    )
    (args.out / "interim_preplate179_summary.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(f"INTERIM REPLAY COMPLETE in {summary['wall_s']}s", flush=True)


if __name__ == "__main__":
    main()
