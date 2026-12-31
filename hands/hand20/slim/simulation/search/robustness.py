"""Adversarial robustness, material-truth, and wire/loom reachability audit for Slim grasp candidates.

Evaluates a candidate (and optional baseline) on untouched strict CAD (`slab` MuJoCo + actual-STL FCL)
without modifying geometry, projection, nominal control, friction, loads, or thresholds:

1. Contact-material & geometry audit:
   - Maps every held contact geom -> exact CAD part name -> manifest material & process.
   - Explicitly separates TRUE soft elastomer (`Polyurethane elastomer` / TPU / silicone) from
     bare rigid polymer tips (`PETG` `*_tip`), bare metal links (`7075-T6`), shells, screws,
     nails, and backing/stator hardware — preventing rigid tips from being mislabeled as soft pads.
   - Verifies zero proxy-geom leakage (`cad_*` only), convex-slab vs true-STL surface gap, and
     local link-frame contact coordinates + normal orientation (`sole` / `flank` / `dorsal`).
2. Full perturbation & sensitivity matrix (same axial +/-2 mm + held-out +/-3 mm & diagonal matrix
   as comparative/plate_retune, plus friction low/high, reduced servo torque cap, payload scaling,
   shake, half-step convergence, and release / held-open / unpowered controls).
3. Local reachability including reference electronics / wire looms (`loom_*`, `tap_*`, `wrist_loom_band`)
   which `replay.solid_parts` excludes from rigid MuJoCo solids.

    python -m slim.simulation.search.robustness \
        --manifest <mechanism/manifest.json> \
        --expect-variant mechanism \
        --candidate-json <search_summary.json> \
        --trial sphere \
        --baseline-grasps slim/simulation/grasps_bare_retuned.json \
        --out <out_dir>
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import fcl
import mujoco as mj
import numpy as np
import trimesh

from .. import audit as audits, grasp, inertia, replay, rig as rigs, score
from ..comparative import clean_grasp_verdict
from ..grasp import HOLD, RAISE, Trial, compiled, load, shifted, simulate
from ..plate_retune import HELD_OUT
from ..replay import SOFT, contacts, load_mesh, pieces, solid_parts
from ..rig import CONTACT, MM, SERVO
from .geometry import FCLWorkspace, object_fcl


def true_material_bucket(name: str, material: str | None) -> str:
    """Delegate directly to audit.classify_contact_part (single fail-closed source of truth)."""
    return audits.classify_contact_part(name, material)


def audit_contact_materials(data: dict, solids: audits.Solids, v: dict) -> dict:
    """Audit exact CAD part, manifest material, MuJoCo geom tag, surface gap, and orientation of held contacts."""
    part_meta = {p["name"]: p for p in data["parts"]}
    by_part = defaultdict(lambda: dict(geoms=set(), soft_flags=set(), points=[], forces=[], normals=[]))
    proxy_geoms = set()
    for t, geom, _link, force, point, outward, _ratio in v.get("touches", ()):
        if t < RAISE or force <= 1e-4:
            continue
        if not geom.startswith("cad_"):
            proxy_geoms.add(geom)
            continue
        part_name = audits.part_of(geom)
        rec = by_part[part_name]
        rec["geoms"].add(geom)
        rec["soft_flags"].add("_soft_" in geom)
        rec["points"].append(point)
        rec["forces"].append(float(force))
        rec["normals"].append(outward)

    total_f = sum(sum(r["forces"]) for r in by_part.values())
    bucket_shares = defaultdict(float)
    part_rows = []
    for name, rec in sorted(by_part.items()):
        meta = part_meta.get(name, {})
        mat = str(meta.get("material", "unknown"))
        proc = str(meta.get("process", "unknown"))
        body = str(meta.get("body", "unknown"))
        bucket = true_material_bucket(name, mat)
        pts = np.asarray(rec["points"], dtype=float)
        frc = np.asarray(rec["forces"], dtype=float)
        nrm = np.asarray(rec["normals"], dtype=float)
        share = float(frc.sum() / total_f) if total_f > 1e-9 else 0.0
        bucket_shares[bucket] += share

        # True STL surface gap (mm) to catch convex-slab bridging or interior artifacts
        _, gap_mm, _ = trimesh.proximity.closest_point(solids.mesh[name], pts)
        # Signed distance check: trimesh.contains checks if contact point lies strictly inside solid
        sole_s = float(frc[nrm[:, 2] < -0.5].sum() / frc.sum()) if frc.sum() > 0 else 0.0
        dorsal_s = float(frc[nrm[:, 2] > 0.5].sum() / frc.sum()) if frc.sum() > 0 else 0.0
        flank_s = max(0.0, 1.0 - sole_s - dorsal_s)
        w_center = (pts * frc[:, None]).sum(axis=0) / max(float(frc.sum()), 1e-9)
        part_rows.append(dict(
            part=name,
            body=body,
            process=proc,
            material=mat,
            true_bucket=bucket,
            mujoco_soft_tagged=any(rec["soft_flags"]),
            geom_count=len(rec["geoms"]),
            force_share=round(share, 4),
            mean_gap_mm=round(float(gap_mm.mean()), 4),
            max_gap_mm=round(float(gap_mm.max()), 4),
            on_real_surface_share=round(float(frc[gap_mm <= audits.ON_SURFACE_MM].sum() / frc.sum()), 4),
            sole_share=round(sole_s, 4),
            flank_share=round(flank_s, 4),
            dorsal_share=round(dorsal_s, 4),
            local_center_mm=[round(float(x), 3) for x in w_center],
        ))

    soft_share = round(bucket_shares["soft_elastomer_pad"], 4)
    rigid_tip_share = round(bucket_shares["intended_rigid_tip"], 4)
    other_hard_share = round(bucket_shares["other_hard_part"], 4)
    unknown_share = round(bucket_shares["unknown_material"], 4)
    return dict(
        proxy_geoms_touched=sorted(proxy_geoms),
        pure_soft_elastomer=(
            total_f > 1e-9
            and abs(soft_share - 1.0) < 1e-4
            and not proxy_geoms
            and unknown_share == 0.0
            and other_hard_share == 0.0
        ),
        soft_elastomer_share=soft_share,
        intended_rigid_tip_share=rigid_tip_share,
        other_hard_part_share=other_hard_share,
        unknown_material_share=unknown_share,
        bucket_shares={k: round(float(v), 4) for k, v in sorted(bucket_shares.items())},
        parts=part_rows,
    )


def build_reference_loom_fcl(data: dict) -> tuple[list[str], dict[str, str], dict[str, fcl.CollisionObject], dict[str, tuple[np.ndarray, float]]]:
    """Load all reference electronics/wire/loom/tap STLs excluded by replay.solid_parts."""
    names, bodies, bvhs, radii = [], {}, {}, {}
    for p in data["parts"]:
        if p["process"] == "reference" and p["group"] != "drive":
            mesh = load_mesh(data, p)
            if len(mesh.vertices) == 0 or len(mesh.faces) == 0:
                continue
            model = fcl.BVHModel()
            model.beginModel(len(mesh.vertices), len(mesh.faces))
            model.addSubModel(mesh.vertices, mesh.faces)
            model.endModel()
            name = p["name"]
            names.append(name)
            bodies[name] = p["body"]
            bvhs[name] = fcl.CollisionObject(model, fcl.Transform())
            radii[name] = (mesh.bounds.mean(axis=0), float(np.linalg.norm(mesh.extents) / 2.0))
    return names, bodies, bvhs, radii


def check_local_reachability_and_looms(rig, data: dict, solids: audits.Solids, trial: Trial) -> list[dict]:
    """Check 20-axis joint limits/warnings, solid self-clashes, AND reference wire/loom clearances along pre -> grip."""
    ref_names, ref_bodies, ref_bvhs, ref_radii = build_reference_loom_fcl(data)

    # Neutral baseline mating between reference looms and cross-link solids
    neutral_frames = rig.sk.frames()
    solids.place(neutral_frames)
    mated_solids = solids.meeting()

    def place_refs(frames):
        centres = {}
        for n in ref_names:
            t = frames[ref_bodies[n]]
            ref_bvhs[n].setTransform(fcl.Transform(t[:3, :3], t[:3, 3]))
            centres[n] = t[:3, :3] @ ref_radii[n][0] + t[:3, 3]
        return centres

    def ref_solid_clashes(frames):
        centres = place_refs(frames)
        hits = set()
        for rn in ref_names:
            rb = ref_bodies[rn]
            rc, rrad = centres[rn], ref_radii[rn][1]
            for i, sn in enumerate(solids.names):
                if solids.parts[sn] == rb:
                    continue
                if np.linalg.norm(rc - solids.centre[i]) >= rrad + solids.size[i]:
                    continue
                if fcl.collide(ref_bvhs[rn], solids.bvh[sn], fcl.CollisionRequest(), fcl.CollisionResult()):
                    hits.add((rn, sn))
        return hits, centres

    mated_ref_solid, _ = ref_solid_clashes(neutral_frames)
    pre = np.ravel(trial.pre).astype(float)
    grip = np.ravel(trial.grip).astype(float)
    r_stage = grasp.stage_rotation(trial)
    x_palm = np.asarray(trial.center_mm, dtype=float)
    obj = fcl.CollisionObject(object_fcl(trial), fcl.Transform(r_stage.T, x_palm))
    obj_reach = float(np.linalg.norm(trial.size_mm))

    rows = []
    req = fcl.DistanceRequest(enable_nearest_points=False)
    creq = fcl.CollisionRequest(num_max_contacts=8, enable_contact=True)
    for frac in (0.0, 0.25, 0.50, 0.75, 1.0):
        qf = (1.0 - frac) * pre + frac * grip
        warnings = list(rig.warnings(qf))
        # Margin to nearest joint limit (deg)
        limits_deg = np.rad2deg(rig.limits)
        min_limit_margin_deg = float(np.minimum(qf - limits_deg[:, 0], limits_deg[:, 1] - qf).min())
        frames = rig.sk.frames(rig.named(qf))
        solids.place(frames)
        new_solid_clashes = solids.meeting() - mated_solids
        cur_ref_clashes, ref_centres = ref_solid_clashes(frames)
        new_ref_clashes = sorted(f"{a} / {b}" for a, b in (cur_ref_clashes - mated_ref_solid))

        # Object distance to nearest reference loom/wire/electronics part
        min_loom_gap_mm, nearest_loom = float("inf"), ""
        for rn in ref_names:
            dres = fcl.DistanceResult()
            d = float(fcl.distance(ref_bvhs[rn], obj, req, dres))
            if d <= 0.0:
                cres = fcl.CollisionResult()
                fcl.collide(ref_bvhs[rn], obj, creq, cres)
                if cres.is_collision and cres.contacts:
                    d = -max(float(c.penetration_depth) for c in cres.contacts)
            if d < min_loom_gap_mm:
                min_loom_gap_mm, nearest_loom = d, rn

        rows.append(dict(
            frac=frac,
            rule_warnings=";".join(warnings),
            min_joint_limit_margin_deg=round(min_limit_margin_deg, 3),
            new_solid_clashes=len(new_solid_clashes),
            new_loom_solid_clashes=len(new_ref_clashes),
            loom_clash_sample=";".join(new_ref_clashes[:3]),
            min_object_to_loom_mm=round(min_loom_gap_mm, 3),
            nearest_loom_part=nearest_loom,
        ))
    return rows


def simulate_with_torque_scale(rig, inertials, trial: Trial, cad, *, torque_scale: float = 1.0, **sim_kw) -> dict:
    """Run unmodified slab simulate(), optionally scaling servo actuator forcerange by torque_scale."""
    if abs(torque_scale - 1.0) < 1e-9:
        return simulate(rig, inertials, trial, cad=cad, **sim_kw)
    m = compiled(rig, inertials, trial, cad=cad,
                 **{k: sim_kw[k] for k in ("mu", "torsion", "soft_mu", "solref_t") if k in sim_kw})
    cap = SERVO["torque_cap_Nm"] * float(torque_scale)
    for aid in range(m.nu):
        if m.actuator_group[aid] == 0:
            m.actuator_forcerange[aid] = [-cap, cap]
    return simulate(rig, inertials, trial, cad=cad, model=m, **sim_kw)


def build_perturbation_matrix(trial: Trial, *, include_sensitivity: bool = True) -> list[tuple[str, str, Trial, dict, float]]:
    """Return [(group, case_name, obj_trial, sim_kwargs, torque_scale)] covering nominal, +/-2, held-out +/-3, sensitivity, controls."""
    suite: list[tuple[str, str, Trial, dict, float]] = [
        ("nominal", "baseline", trial, dict(measure_loads=True), 1.0),
    ]
    # Standard +/-2 mm axial offsets (same as score.cases / comparative)
    for mm in (-2.0, 2.0):
        suite.append(("offset_2mm", f"up_{mm:+g}mm", shifted(trial, up=mm), {}, 1.0))
        suite.append(("offset_2mm", f"along_{mm:+g}mm", shifted(trial, along=mm), {}, 1.0))
        suite.append(("offset_2mm", f"depth_{mm:+g}mm", shifted(trial, depth=mm), {}, 1.0))
    # Held-out +/-3 mm axial + diagonal offsets (exact plate_retune.HELD_OUT — never used in search82)
    for name, delta in HELD_OUT:
        suite.append(("held_out_3mm", name, shifted(trial, **delta), {}, 1.0))

    if include_sensitivity:
        # Friction sweep: low / nominal-adjacent / high / elastomer-only
        for label, kw in (
            ("mu_0.15", dict(mu=0.15)),
            ("mu_0.20", dict(mu=0.20)),
            ("mu_0.35", dict(mu=0.35)),
            ("mu_0.50", dict(mu=0.50)),
            ("soft_pads_mu0.60", dict(soft_mu=CONTACT["elastomer_friction"])),
        ):
            suite.append(("friction", label, trial, kw, 1.0))
        # Reduced servo torque cap
        suite.append(("torque", "torque_75pct", trial, {}, 0.75))
        suite.append(("torque", "torque_50pct", trial, {}, 0.50))
        # Payload scaling, shake, and timestep convergence
        suite.append(("payload", "mass_1.5x", replace(trial, mass_g=round(1.5 * trial.mass_g, 2)), {}, 1.0))
        suite.append(("payload", "mass_2.0x", replace(trial, mass_g=round(2.0 * trial.mass_g, 2)), {}, 1.0))
        suite.append(("payload", "mass_3.0x", replace(trial, mass_g=round(3.0 * trial.mass_g, 2)), {}, 1.0))
        suite.append(("payload", "shake_2mps2", trial, dict(shake=2.0), 1.0))
        suite.append(("numerical", "half_step", trial, dict(dt=0.0005), 1.0))

    # Mandatory negative & release controls
    suite.extend([
        ("control", "held_open", replace(trial, grip=trial.pre), {}, 1.0),
        ("control", "unpowered", trial, dict(unpowered=True), 1.0),
        ("control", "release", trial, dict(release=True), 1.0),
        ("control", "slick_mu0.08", trial, dict(mu=CONTACT["slick_friction"]), 1.0),
    ])
    return suite


def evaluate_suite(rig, inertials, data: dict, solids: audits.Solids, cad, label: str, trial: Trial,
                   *, include_sensitivity: bool = True) -> tuple[list[dict], dict | None]:
    rows = []
    nominal_material_audit = None
    for group, case_name, obj_trial, sim_kw, t_scale in build_perturbation_matrix(trial, include_sensitivity=include_sensitivity):
        v = simulate_with_torque_scale(rig, inertials, obj_trial, cad, torque_scale=t_scale, **sim_kw)
        sc = score.score(rig, obj_trial, case_name, v)
        ta = audits.audit(rig, solids, obj_trial, v)
        mat_audit = audit_contact_materials(data, solids, v)
        if case_name == "baseline":
            nominal_material_audit = dict(
                contact_surface=ta["contact"],
                contact_hygiene=ta["contact_hygiene"],
                material_audit=mat_audit,
                friction_use=ta["friction_use"],
                path=ta["path"],
            )
        gv = clean_grasp_verdict(sc, ta)
        rows.append(dict(
            candidate=label,
            group=group,
            case=case_name,
            mass_g=obj_trial.mass_g,
            torque_scale=t_scale,
            retained=bool(sc["retained"]),
            clean_functional_grasp=bool(gv["clean_functional_grasp"]),
            clean_soft_pad_grasp=bool(gv["clean_soft_pad_grasp"]),
            contact_surface_class=gv["contact_surface_class"],
            clean_geom_verdict=bool(gv["clean_functional_grasp"]),
            pure_soft_elastomer=bool(mat_audit["pure_soft_elastomer"]),
            soft_elastomer_share=mat_audit["soft_elastomer_share"],
            intended_rigid_tip_share=mat_audit["intended_rigid_tip_share"],
            other_hard_part_share=mat_audit["other_hard_part_share"],
            unknown_material_share=mat_audit["unknown_material_share"],
            failed_criteria=sc["failed"],
            clean_reject_reasons=";".join(gv["reject_reasons"]),
            end_lift_mm=sc["end_lift_mm"],
            min_hold_clearance_mm=sc["min_hold_clearance_mm"],
            max_slip_mm=sc["max_slip_mm"],
            hold_slip_mm=sc["hold_slip_mm"],
            max_rotation_deg=sc["max_rotation_deg"],
            peak_torque_Nm=sc["peak_torque_Nm"],
            at_cap_s=sc["at_cap_s"],
            end_normal_N=sc["end_normal_N"],
            max_point_to_surface_mm=ta["contact"]["max_point_to_surface_mm"],
            new_clashes=len(ta["path"]["new_part_contacts"]),
            proxy_geoms_touched=len(mat_audit["proxy_geoms_touched"]),
            backing_parts=json.dumps(ta["contact_hygiene"]["backing_or_hardware_parts"], sort_keys=True),
            shell_parts=json.dumps(ta["contact_hygiene"]["flank_or_shell_parts"], sort_keys=True),
            screw_contact=bool(ta["contact_hygiene"]["screw_head_contact"]),
        ))
        print(
            f"[{label:10s}] {group:12s} {case_name:18s} ret={str(sc['retained']):5s} "
            f"cls={gv['contact_surface_class']:32s} soft={mat_audit['soft_elastomer_share']:.2f} "
            f"petg={mat_audit['intended_rigid_tip_share']:.2f} lift={sc['end_lift_mm']:6.2f}mm",
            flush=True,
        )
    return rows, nominal_material_audit


def _trial_from_dict(d: dict) -> Trial:
    def _tup(v):
        return tuple(_tup(x) for x in v) if isinstance(v, list) else v
    return Trial(**{k: _tup(v) for k, v in d.items()})


def _write_csv(path: Path, rows: list[dict]):
    if not rows:
        return
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--expect-variant", choices=("mechanism", "mechanical"), default="mechanism")
    p.add_argument("--candidate-json", type=Path, required=True, help="search_summary.json containing accepted_best")
    p.add_argument("--trial", default="sphere")
    p.add_argument("--baseline-grasps", type=Path, default=None, help="Optional baseline grasps JSON for direct comparison")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()

    t0 = monotonic()
    rig = rigs.load("slim")
    data = inertia.read_manifest(rig, args.manifest, provisional=False)
    if data["variant"] != args.expect_variant:
        raise SystemExit(f"Expected variant {args.expect_variant!r}, got {data['variant']!r}")
    inertials = inertia.resolve(rig, data)
    solids = audits.Solids(data)
    cad = contacts(rig, pieces(data, "slab"))

    cand_doc = json.loads(args.candidate_json.read_text())
    cand_entry = cand_doc["accepted_best"][args.trial]
    cand_id = cand_entry["candidate_id"]
    cand_trial = _trial_from_dict(cand_entry["trial"])
    grasp.check(rig, cand_trial)

    args.out.mkdir(parents=True, exist_ok=True)

    # 1. Local reachability & wire/loom FCL audit
    loom_rows = check_local_reachability_and_looms(rig, data, solids, cand_trial)
    _write_csv(args.out / "loom_reachability.csv", loom_rows)

    # 2. Candidate full adversarial matrix
    cand_rows, cand_mat = evaluate_suite(rig, inertials, data, solids, cad, cand_id, cand_trial, include_sensitivity=True)

    # 3. Optional baseline comparison on nominal + +/-2 mm + held-out +/-3 mm + controls
    base_rows, base_mat = [], None
    if args.baseline_grasps is not None:
        base_trials = {t.name: t for t in load(rig, args.baseline_grasps)}
        base_trial = base_trials[args.trial]
        base_rows, base_mat = evaluate_suite(rig, inertials, data, solids, cad, "baseline_seed0", base_trial, include_sensitivity=False)

    all_rows = cand_rows + base_rows
    _write_csv(args.out / "perturbation_matrix.csv", all_rows)
    if cand_mat:
        _write_csv(args.out / "contact_material_audit.csv", cand_mat["material_audit"]["parts"])

    # Aggregate group pass rates
    def group_stats(rows):
        out = {}
        for g in dict.fromkeys(r["group"] for r in rows):
            sub = [r for r in rows if r["group"] == g]
            out[g] = dict(
                total=len(sub),
                retained=sum(r["retained"] for r in sub),
                clean_geom=sum(r["clean_geom_verdict"] for r in sub),
                pure_soft=sum(r["pure_soft_elastomer"] for r in sub),
            )
        return out

    ctrl_rows = {r["case"]: r for r in cand_rows if r["group"] == "control"}
    controls_ok = (
        not ctrl_rows["held_open"]["retained"] and ctrl_rows["held_open"]["end_lift_mm"] < 5.0
        and not ctrl_rows["unpowered"]["retained"] and ctrl_rows["unpowered"]["peak_torque_Nm"] == 0.0
        and not ctrl_rows["release"]["retained"] and ctrl_rows["release"]["end_normal_N"] < 0.02 and ctrl_rows["release"]["end_lift_mm"] < 15.0
        and not ctrl_rows["slick_mu0.08"]["retained"] and ctrl_rows["slick_mu0.08"]["end_lift_mm"] < 15.0
    )

    summary = dict(
        schema="slim.simulation.search.robustness.v0.1",
        variant=data["variant"],
        manifest_sha256_16=sha256(args.manifest.read_bytes()).hexdigest()[:16],
        geometry_id=rig.geometry_id(),
        trial=args.trial,
        candidate_id=cand_id,
        wall_s=round(monotonic() - t0, 2),
        controls_ok=controls_ok,
        candidate_group_stats=group_stats(cand_rows),
        baseline_group_stats=group_stats(base_rows) if base_rows else {},
        nominal_material_audit=cand_mat,
        baseline_nominal_material_audit=base_mat,
        loom_reachability=loom_rows,
    )
    (args.out / "robustness_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"Done in {summary['wall_s']}s. controls_ok={controls_ok} stats={summary['candidate_group_stats']}", flush=True)


if __name__ == "__main__":
    main()
