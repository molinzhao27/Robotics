"""Compare thermal inputs with the five neutral exports and the R120 L8 load study.

Use the project Python with the matching slim.loads.statics and contact_rules.
This reads frozen evidence, validates the meshes and recomputes the needed
moments. There is no CAD rebuild, motion search or power test.
"""
import argparse
import csv
import json
from pathlib import Path

import slim_case as sc
import slim_exposed as se
from slim_exposed import HAND, digest, read, require, sha

GUARD = "slim/architecture/motion_guard.py"
TABLE = "slim/reach/results/waypoints.json"
CONTACTS = "slim/reach/results/contacts.json"
PROFILE = "slim/architecture/profile.json"


def check_motion(an, geo, files, table, routes):
    src, exports = an["sources"], an["exports"]
    require(geo["released"] is False and geo["wire_stamp"] == an["wiring_stamp"]
            and geo["skeleton_sha256"] == an["skeleton_digest"]
            and geo["guard_sha256"] == src[GUARD] and geo["waypoints_sha256"] == src[TABLE]
            and geo["contacts_sha256"] == src[CONTACTS] and geo["key"] == table["geometry_key"]
            and all(files[k] == geo[k + "_sha256"] for k in ("contacts", "verify", "landing", "support")),
            "reach, contacts, wiring or program mismatch")
    for key, value in an["production_sources"].items():
        require(geo["source_sha256"].get(key, value) == value, f"reach source differs for {key}")
    for name in se.VARIANTS:
        row = geo["exports"][name]
        require(row["manifest_sha256"] == exports[name]["manifest_sha256"]
                and row["parts"] == exports[name]["parts"], f"{name} differs from reach export")
    ids = [r["id"] for r in routes]
    require(len(set(ids)) == len(ids) == 44 and ids == [r["id"] for r in table["paths"]]
            and all(r["ok"] is True and r["forward_ok"] and r["reverse_ok"]
                    and r["waypoints"] == len(t["waypoints"])
                    and set(r["lag"]["signed"]) == {"thumb_lags", "fingers_lag"}
                    and all(x["clear"] is True for x in r["lag"]["signed"].values())
                    for r, t in zip(routes, table["paths"])), "missing or held staged route")
    ring = {key for key in ids if "contact_ring" in key}
    for name in ("working", "plate"):
        audit = geo["motion_audits"][name]
        require(audit["parts"] == exports[name]["parts"] and audit["moves_clear"] == audit["moves"] == 44
                and audit["hinges_clear"] == 20 and not audit["held"] and not audit["hinges_held"]
                and len(ring) == 10 and ring == audit["ring_routes"].keys()
                and all(r["verdict"] == "clear" for r in audit["ring_routes"].values()),
                f"incomplete {name} motion evidence")


def moments(model, contacts, support, landing):
    """Rebuild only the five gravity vectors and eight contact arms per pinch."""
    import numpy as np
    from slim import profile as P
    from slim.loads import statics

    gravity, surface = {}, {}
    for pose in ("neutral", *sc.PINCHES):
        rc = contacts.get(pose)
        q = rc["pose_q"] if rc else P.pose("neutral")
        gravity[pose] = {}
        arms, ceilings = {}, []
        for d in sc.DIGITS:
            chain = statics.chain(d, q, model)
            g = statics.G * np.linalg.norm(np.cross(chain["a"], chain["h"]), axis=1)
            gravity[pose].update({j: float(f"{v:.5g}") for j, v in zip(chain["names"], g)})
            if not rc or d not in ("thumb", pose.removeprefix("pinch_")):
                continue
            offset = rc["witness_m"][int(d == "thumb")] - chain["o"]
            # Magnitudes for the two opposite forces. Keep the native table's precision.
            arm = abs(np.cross(chain["a"], offset) @ rc["normal_ft"])
            arms.update({j: round(float(v) * 1000, 3) for j, v in zip(chain["names"], arm)})
            ceilings.append(statics.ceiling(chain["names"], g, arm, statics.RATED)[0])
        if rc:
            digit = pose.removeprefix("pinch_")
            require(rc["exact_gap_mm"] == support["poses"][digit]["gap_mm"] > 0 and len(arms) == 8,
                    f"surface record mismatch for {pose}")
            surface[pose] = dict(arms_mm=arms, rated_N=float(f"{min(ceilings):.5g}"),
                                 exact_gap_mm=rc["exact_gap_mm"], contact_mode=rc["contact_mode"],
                                 working_mesh_gap_mm=landing["poses"][digit]["gap_mm"])
    return gravity, surface


def check_statics(summary, rows, expected, gravity, surface, contacts, dense_g):
    require(all(summary.get(k) == v for k, v in expected.items())
            and summary["released"] is False and summary["live_cad_checked"] is True
            and summary["reach_pinch_status"] == "complete" and not summary["rejected_reach_pinches"]
            and set(summary["pinch_surface"]) == set(summary["pinch"]) == set(sc.PINCHES)
            and summary["massed_parts"] == 357 and summary["unweighed_reference_parts"] == 55
            and summary["total_mass_g"] == float(f"{dense_g:.5g}"), "stale or unqualified statics")
    for pose, vector in gravity.items():
        selected = [r for r in rows if r["pose"] == pose]
        require(len(selected) == len(vector) == 20
                and {r["joint"]: float(r["gravity_Nm"]) for r in selected} == vector,
                f"gravity mismatch for {pose}")
    for pose, row in surface.items():
        contact, loaded = contacts[pose], summary["pinch_surface"][pose]
        fields = ("pair", "world_witness_mm", "normal_finger_to_thumb", "exact_gap_mm", "contact_mode")
        arms = loaded["moment_arms_mm"]
        require(all(loaded[k] == contact[k] for k in fields)
                and set(arms) == {"thumb", pose.removeprefix("pinch_")}
                and all(set(values) == set(sc.joint_names(d)) for d, values in arms.items())
                and {k: v for group in arms.values() for k, v in group.items()} == row["arms_mm"]
                and loaded["limiting"]["rated_N"] == row["rated_N"], f"contact load mismatch for {pose}")


def pickup_context(an, folder, proof):
    """Retain replay evidence separately. A peak or a digit statistic is not a heating history."""
    from slim.loads import ledger

    hashes = {}

    def record(name):
        hashes[name] = sha(proof / name)
        return read(proof / name)

    inputs, model = record("inputs.json"), record("model.json")
    stamp = an["wiring_stamp"]
    work = an["exports"]["working"]["manifest_sha256"]
    sources = {**an["production_sources"], **an["sources"]}
    require(all(inputs[k] == an["exports"][k]["manifest_sha256"] for k in se.VARIANTS)
            and inputs["skeleton"] == an["skeleton_digest"] and inputs["wire_stamp"] == stamp
            and model["manifest_sha256"] == work and model["wire_stamp"] == stamp
            and model["meshes_verified"] == 416 and model["reference_count"] == 55
            and all(sources[k] == v for k, v in model["source_sha256"].items()),
            "unmatched Working pickup model")
    # The simulator distinguishes plain steel from stainless. Verify the difference by material.
    mass = model["inertia"]
    plain = [r for r in read(folder / "manifest.json")["parts"] if r["material"] == "Steel"]
    volume = sum(r["volume_mm3"] for r in plain)
    rho, sim_rho = ledger.grams(plain[0])[1], mass["density_g_cm3"]["buy/Steel"]
    delta = volume * (rho - sim_rho) / 1000
    require(abs(an["dense_g"]["working"] - mass["total_g"] - delta) <= 0.0001,
            "unexplained difference in Working mass")

    def trial(recipe, grams, mode):
        data = record(f"full/{recipe}_{grams}_{mode}.json")
        require((data["name"], data["mass_g"], data["mode"]) == (recipe, grams, mode)
                and data["manifest_sha256"] == work and data["wire_stamp"] == stamp, "wrong pickup trial")
        return data["result"]

    blocks = {}
    for g in (95, 105):
        on, off = trial("fit_stop", g, "nominal"), trial("fit_stop", g, "unpowered")
        require(on["clean_whole_pickup_full_soft"] and on["motion_min_loom_mm"] > 0
                and on["motion_min_loom_part"] == off["approach_min_loom_part"] == "tap_index_dip"
                and off["approach_min_loom_mm"] < 0 and off["safety_contact_failure"]
                and all(k in off["no_go_reasons"] for k in ("drive_", "_yoke")), "review block approach")
        blocks[str(g)] = dict(peak_Nm=on["peak_torque_Nm"], nominal_min_gap_mm=on["motion_min_loom_mm"],
                              unpowered_approach_gap_mm=off["approach_min_loom_mm"],
                              unpowered_cmc_deg=off["max_actual_thumb_cmc_deg"])
    wrap = trial("fit_strip", 32, "nominal")
    require(wrap["power_wrap_safe_retained"] and not wrap["pad_only_clean"]
            and wrap["structural_wrap_contact_count"] > 0, "review cylinder wrap")
    return dict(sha256=hashes, used_as_load=False, working_g=mass["total_g"], steel_mm3=round(volume, 4),
                ledger_steel_g_cm3=rho, simulation_steel_g_cm3=sim_rho, blocks_g=blocks,
                cylinder_32g=dict(peak_Nm=wrap["peak_torque_Nm"], pad_share=wrap["pad_load_share"],
                                  structural_contacts=wrap["structural_wrap_contact_count"]))


def extract(folders, reach, loads, pickup):
    from slim.loads import statics
    from slim.reach import load_table

    an, model = se.refresh(folders)
    files = {k: sha(reach / (k + ".json")) for k in ("geometry", "verify", "contacts", "support", "landing")}
    geo, routes = read(reach / "geometry.json"), read(reach / "verify.json")
    table = load_table(HAND / TABLE)
    check_motion(an, geo, files, table, routes)
    support, landing = read(reach / "support.json"), read(reach / "landing.json")
    require(support["verify_sha256"] == landing["source"]["verify_sha256"] == files["verify"]
            and landing["source"]["manifest_sha256"] == an["exports"]["working"]["manifest_sha256"]
            and landing["source"]["wire_stamp"] == an["wiring_stamp"], "unmatched contact evidence")
    contacts, blocked, key = statics.reach_pinch_contacts_detailed(reach, strict=True)
    require(key == geo["key"] and not blocked and set(contacts) == set(sc.PINCHES), "unverified contact")
    gravity, surface = moments(model, contacts, support, landing)
    summary, csv_path = loads / "summary.json", loads / "joints.csv"
    expected = dict(manifest_sha256=an["exports"]["bare"]["manifest_sha256"],
                    profile_sha256=an["production_sources"][PROFILE], skeleton_sha256=an["skeleton_digest"],
                    reach_binding_sha256=files["geometry"], reach_geometry_key=key,
                    reach_verify_sha256=files["verify"], reach_contacts_sha256=files["contacts"],
                    waypoints_sha256=an["sources"][TABLE], wire_stamp=an["wiring_stamp"])
    files.update(summary=sha(summary), joints=sha(csv_path))
    with csv_path.open(newline="") as f:
        check_statics(read(summary), list(csv.DictReader(f)), expected, gravity, surface, contacts, an["dense_g"]["bare"])
    native = {path: sha(HAND / path) for path in
              ("slim/loads/statics.py", "slim/reach/contact_rules.py", "slim/reach/paths.py")}
    for name in files:
        path = ("slim/loads/results/" + ("joints.csv" if name == "joints" else "summary.json")
                if name in ("joints", "summary") else "slim/reach/results/" + name + ".json")
        require(sha(HAND / path) == files[name], f"project copy differs from {path}")
        native[path] = files[name]
    sim = read(HAND / "slim/simulation/assumptions.json")
    require(sim["output_servo"]["torque_cap_Nm"] == statics.CAPS["60pct"]
            and statics.RATED == sc.m.F["rated_torque_Nm"] and statics.PROBE == 2., "torque convention changed")
    evidence = dict(schema="hand20.thermal.loads.v2", neutral_digest=digest(an), evidence_sha256=files,
                    native_sha256=native, wire_stamp=an["wiring_stamp"], reach_key=key, routes=len(routes),
                    statics_live_checked=True, released=False, gravity_Nm=gravity,
                    surface=surface, pickup=pickup_context(an, folders["working"], pickup),
                    sim_cap_Nm=statics.CAPS["60pct"])
    return an, evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in se.SPECS:
        parser.add_argument("--" + key, type=Path, required=True, help="neutral directory with manifest, STEP and STLs")
    parser.add_argument("--reach", type=Path, required=True, help="verified reach results directory")
    parser.add_argument("--loads", type=Path, required=True, help="matching statics results directory")
    parser.add_argument("--pickup", type=Path, required=True, help="Working pickup evidence with full trial records")
    parser.add_argument("--out", type=Path, help="write candidate extracts here for review")
    args = parser.parse_args()
    an, evidence = extract({k: getattr(args, k) for k in se.SPECS}, args.reach, args.loads, args.pickup)
    for path, result in ((se.ANCHORS, an), (sc.ANCHORS, evidence)):
        if args.out:
            args.out.mkdir(parents=True, exist_ok=True)
            target = args.out / path.name
            target.write_text(json.dumps(result, indent=1, allow_nan=False) + "\n", encoding="utf8")
            print(sha(target), target.name)
        else:
            require(result == read(path), f"review changed input {path.name}")
    if not args.out:
        sc.load_anchors()
    print("Five neutral exports and four contact calculations checked.")
    print("Frozen statics verified. Pickup trials retained separately.")


if __name__ == "__main__":
    main()
