"""Fixed R120 L8 sphere protocol. Simulation evidence only, never hardware qualification.

Run from the project root with python -m slim.simulation.search.ball_cmc60.r120
--out report.json. To replay a verified working export also supply
--working-manifest PATH --expected-manifest-sha256 SHA256.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from ... import audit, grasp, inertia, replay, rig as rigs
from ..ball_oblique.search import evaluate_controls_gate, simulate_oblique_ball
from .seeds import R120_SHA256, load_r120_spec


def _cases(spec):
    yield "nominal", spec, {}
    yield "held_open", replace(spec, trial=replace(spec.trial, grip=spec.trial.pre)), {}
    yield "unpowered", spec, {"unpowered": True}
    yield "release", spec, {"release": True, "withdraw_after_release": True}
    yield "slick_mu0.08", spec, {"mu": rigs.CONTACT["slick_friction"]}
    yield "half_step", spec, {"dt": 0.0005}
    yield "release_half_step", spec, {"release": True, "withdraw_after_release": True, "dt": 0.0005}
    yield "release_parked", spec, {"release": True}


def _release_summary(v, frames):
    # StepContactAccumulator intentionally stops at RELEASE_START. Measure
    # re-contact independently through END, including the very last sample.
    after = v["t"] >= grasp.RELEASE_END
    force = v["normal"].sum(axis=1)
    touch = np.flatnonzero(force > 1e-4)
    recontact = np.flatnonzero(after & (force > 1e-4))
    return dict(
        last_hand_contact_s=float(v["t"][touch[-1]]) if touch.size else None,
        first_post_open_contact_s=float(v["t"][recontact[0]]) if recontact.size else None,
        post_open_peak_N=float(force[after].max()),
        opening_and_withdrawal_fixture_steps=int(np.count_nonzero(v["table_touch"][v["t"] >= grasp.RELEASE_START])),
        opening_and_withdrawal_self_steps=int(np.count_nonzero(v["self_depth"][v["t"] >= grasp.RELEASE_START])),
        post_open_fixture_steps=int(np.count_nonzero(v["table_touch"][after])),
        post_open_self_steps=int(np.count_nonzero(v["self_depth"][after])),
        end_support_N=float(v["supported"][-1]),
        end_support_by_part_N=v["final_support"],
        lift_before_opening_mm=float(1e3 * (v["center"][v["t"].searchsorted(grasp.RELEASE_START), 2]
                                            - v["center"][0, 2])),
        end_hand_N={c["part"]: c["normal_N"] for c in frames[-1]["contacts"]},
        post_open_wrist_travel_mm=float(1e3 * np.linalg.norm(v["wrist"][-1] - v["wrist"][after][0])),
    )


def _released(row):
    r = row["release"]
    return (not row["sim_retained"] and row["end_normal_N"] < .02 and row["end_lift_mm"] < 15
            and r["lift_before_opening_mm"] >= 50 and r["post_open_peak_N"] < .02
            and not row["fixture_hits"] and not row["self_hits"]
            and not r["opening_and_withdrawal_fixture_steps"] and not r["opening_and_withdrawal_self_steps"]
            and row["within_60deg_cmc"])


def _coverage(data, pieces):
    """Check the actual collision set, including unexpected references."""
    coverage = replay.audit_collision_coverage(data, pieces)
    solids = {p["name"] for p in replay.solid_parts(data)}
    meshed = {name for name, *_ in pieces}
    if ((coverage["total_manifest_parts"], len(solids), coverage["omitted_reference_count"]) != (416, 361, 55)
            or solids != meshed):
        raise ValueError("Expected exactly 361 working solids and no reference collision meshes")
    coverage["reference_collision_meshes"] = sorted(set(coverage["omitted_reference_parts"]) & meshed)
    coverage["thumb_reference_sha256"] = {
        p["name"]: p["stl_sha256"] for p in data["parts"]
        if p["name"] in ("tap_thumb_cmc", "tap_thumb_mcp", "loom_thumb_mcp")
    }
    if (len(coverage["thumb_reference_sha256"]) != 3
            or not set(coverage["thumb_reference_sha256"]).issubset(coverage["omitted_reference_parts"])):
        raise ValueError("Expected reference-only thumb taps and MCP loom")
    return coverage


def run(rig, *, data=None, pieces=None):
    """Run all controls on the same scene. CAD requires every solid and its audit."""
    if (data is None) != (pieces is None):
        raise ValueError("CAD requires both manifest and contact pieces")
    spec = load_r120_spec(rig)
    if data is not None:
        if (data.get("skeleton_sha256") != inertia.active_skeleton_sha256(rig)
                or data.get("variant") != "working" or data.get("pose") != "neutral"
                or data.get("provisional") is not False or data.get("diagnostic")
                or data.get("standin") or data.get("errors")):
            raise ValueError("Expected a matching, clean working-416 neutral manifest")
    inertials = inertia.resolve(rig, data)
    coverage = cad = solids = None
    if data is not None:
        coverage = _coverage(data, pieces)
        cad = replay.contacts(rig, pieces)
        solids = audit.Solids(data)

    results = {}
    for label, candidate, opts in _cases(spec):
        v = {}
        row, document, _ = simulate_oblique_ball(
            rig, inertials, data, candidate, cad=cad, solids=solids, case_label=label,
            kinematics_out=v, record_frames=True, **opts,
        )
        sc = document["verdict"]["score"]
        row.update(dt_s=v["dt"], steps=len(v["t"]), failed=sc["failed"],
                   excess_deg=sc["excess_deg"], peak_rpm=sc["peak_rpm"],
                   wrist_lift_mm=sc["wrist_lift_mm"], initial_self_overlap_mm=sc["initial_self_overlap_mm"])
        if opts.get("release"):
            row["withdraw_after_release"] = opts.get("withdraw_after_release", False)
            row["release"] = _release_summary(v, document["frames"])
        results[label] = row

    controls = [results[k] for k in ("held_open", "unpowered", "release", "slick_mu0.08", "half_step")]
    gate = evaluate_controls_gate(controls, [results["nominal"], results["release_half_step"]])
    gate["parked_release_ok"] = _released(results["release_parked"])
    gate["withdrawal_ok"] = all(_released(results[k]) for k in ("release", "release_half_step"))
    gate["positive_pair_ok"] = all(
        results[k]["sim_retained"] and results[k]["initial_self_overlap_mm"] == 0
        and not results[k]["fixture_hits"] and not results[k]["self_hits"]
        and (data is None or results[k]["clean_whole_pickup_full_soft"])
        for k in ("nominal", "half_step")
    )
    passed = (gate["controls_ok"] and gate["withdrawal_ok"] and gate["all_powered_within_60deg"]
              and gate["positive_pair_ok"] and results["unpowered"]["end_lift_mm"] < 5
              and all(results[k]["wrist_lift_mm"] > 50 for k in ("held_open", "unpowered")))
    report = dict(
        schema="hand20.slim.r120.ballstop.v1", publishable=False,
        controller_or_hardware_claim=False, material_or_torque_claim=False,
        surface="working_416_slab" if data is not None else "proxy",
        provisional=inertials["info"]["provisional"], wire_clearance_evaluated=False,
        geometry_id=rig.geometry_id(), skeleton_sha256=inertia.active_skeleton_sha256(rig),
        manifest_sha256=inertials["info"].get("manifest_sha256"), seed_sha256=R120_SHA256,
        mujoco=mj.__version__, numpy=np.__version__, servo=rigs.SERVO, contact=rigs.CONTACT,
        spec=asdict(spec), release_motion=dict(distance_mm=1000 * grasp.APPROACH, start_s=grasp.RELEASE_END,
                                             duration_s=grasp.CLOSE - grasp.START, axis="reverse approach"),
        collision_coverage=coverage, cases=results, gates=gate, simulation_screen_passed=passed,
    )
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--working-manifest", type=Path)
    parser.add_argument("--expected-manifest-sha256")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    if bool(args.working_manifest) != bool(args.expected_manifest_sha256):
        parser.error("provide both the verified working manifest and its expected SHA-256")
    rig = rigs.load()
    data = pieces = proof = None
    if args.working_manifest:
        from slim.wiring import shapes, simulate
        from tools.working_grip.manifest import load_verified_working_416

        # stamp() alone cannot detect a bank built from a different source.
        shapes.world("neutral")
        data, pieces, _, proof = load_verified_working_416(
            rig, args.working_manifest, expected_manifest_sha256=args.expected_manifest_sha256,
            expected_wire_stamp=simulate.stamp(),
        )
    report = run(rig, data=data, pieces=pieces)
    if proof is not None:
        report["wire_stamp"] = proof["parents"]["wire_stamp"]
        report["parent_digests"] = proof["parents"]
        report["working_hand_proof"] = proof["proof"]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(report["gates"], sort_keys=True))
    return 0 if report["simulation_screen_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
