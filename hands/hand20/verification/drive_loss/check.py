"""Audit the two saved drive-loss records with Python's standard library."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
EVIDENCE = HERE / "evidence"
# This receipt names only the six original evidence files. The source has moved.
RECEIPT_SHA256 = "fd470ffdc5a8fd6d3880c696b76307ed791c58e9cdf3abbfb6ccfcab0d8d04a8"
WORKING = "270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d"
WIRE = "0ba8aacb2a20a409"
CASES = (("fit_stop", 75, "index", "middle_spread", -7),
         ("fit_strip", 32, "middle", "index_spread", 2))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as src:
        for chunk in iter(lambda: src.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def contacts(row, block):
    """Reconstruct opposition from the recorded per-part normal forces."""
    loads = json.loads(row["parts"])
    require(all(math.isfinite(f) and f > 0 for f in loads.values()), "invalid contact force")
    # The recorder omits individual contributions at or below 0.0001 N.
    require(abs(sum(loads.values()) - float(row["normal_N"])) < .001, "contact sum")
    thumb = loads.get("thumb_ip_pad", 0.) > .02
    if block:
        paired = thumb and loads.get("plate_index_dip_cup", 0.) > .02
    else:
        fingers = [loads.get("index_mcp_cheek", 0.),
                   loads.get("plate_middle_dip_cup", 0.) + loads.get("middle_mcp_cheek", 0.),
                   loads.get("little_mcp_link", 0.)]
        paired = thumb and sum(f > .02 for f in fingers) >= 2
    require(row["opposed"] == str(paired), f"contact disagreement at {row['ms']} ms")
    return paired


def analyze(folder, name, grams, peer, joint, limit):
    key = f"{name}_{grams}_nominal"
    block = name == "fit_stop"
    record = read(folder / (key + ".json"))
    history = folder / (key + ".csv")
    require(record["case"] == key and record["mass_g"] == grams and record["peer_tip"] == peer
            and record["manifest_sha256"] == WORKING and record["wire_stamp"] == WIRE, "case identity")
    require(record["restored_twice"] and record["state_size"] == 285 and
            record["verified_powered_steps"] == 4550 and len(record["integration_state_sha256"]) == 64,
            "incomplete comparison")
    require(record["native_pickup_checks"] is (not block), "initial evidence type")
    pre = record["prior_250ms"]
    require(pre["steps"] == 250 and pre["clear_of_table"] and pre["continuously_opposed"]
            and pre["min_clearance_mm"] >= 50 and pre["max_motion_to_fork_mm"] < .1
            and math.isclose(pre["weight_N"], grams * .00981)
            and abs(pre["mean_up_N"] / pre["weight_N"] - 1) < .05
            and abs(record["start_supported"]["table_N"] / pre["weight_N"] - 1) < .05, "pre-load")
    with history.open(encoding="utf-8", newline="") as source:
        rows = list(csv.DictReader(source))
    require(rows[0]["branch"] == "before" and rows[0]["ms"] == "-1"
            and float(rows[0]["active_Nm"]) > 0 and contacts(rows[0], block), "prior step")
    powered, off = rows[1:1002], rows[1002:]
    require(len(powered) == 1001 and len(off) >= 2, "branch length")
    for branch, samples in (("powered", powered), ("hand_off", off)):
        for i, row in enumerate(samples):
            require(row["branch"] == branch and int(row["ms"]) == i, "time grid")
            require(float(row["stage_N"]) > 0., "carriage disabled")
    for field in ("dz_mm", "center_motion_mm", "tips_relative_mm", "wrist_motion_mm",
                  "opening_mm", "min_reserve_deg", "angle_deg", "table_gap_mm", "peak_rpm", "thumb_cmc_deg"):
        require(powered[0][field] == off[0][field], "different starting position or speed")
    require(all(float(r["active_Nm"]) == float(r["generalized_Nm"]) == 0. for r in off),
            "residual hand torque")

    # Keep only the boundary diagnosis from the first out-of-range sample.
    bad = off.pop()
    boundary = int(bad["ms"])
    require(bad["issues"] and bad["nearest_joint"] == joint and float(bad["min_reserve_deg"]) < 0
            and (float(bad["angle_deg"]) - limit) * limit > 0, "first limit violation")
    for row in powered + off:
        require(not row["issues"] and float(row["min_reserve_deg"]) >= 0, "premature limit")
        require(row["table_touch"] == "False" and float(row["support_N"]) == 0
                and float(row["table_gap_mm"]) > 0, "table contact")
    require(all(contacts(r, block) and 0 < float(r["active_Nm"]) < .21
                and float(r["table_gap_mm"]) >= 50 and float(r["slip_since_lift_mm"]) < 5
                for r in powered), "powered hold")
    gap = min(float(r["table_gap_mm"]) for r in powered)
    require(abs(gap - record["powered"]["min_clearance_mm"]) < 1e-8, "powered clearance")
    paired = [contacts(r, block) for r in off]
    require(False in paired and paired[0], "loss undetected")
    loss = paired.index(False)
    require(not any(paired[loss:]), "opposition returned")
    require(all(set(json.loads(r["parts"])) <= set(json.loads(rows[0]["parts"])) for r in off),
            "unexpected new load-bearing part")
    zero = next((i for i,r in enumerate(off) if float(r["normal_N"]) == 0.), None)
    require(zero is not None and zero >= loss, "contact loss timing")
    again = [r for r in off[zero+1:] if float(r["normal_N"]) > 0.]
    require(all(len(json.loads(r["parts"])) == 1 and float(r["hand_up_N"]) < pre["weight_N"]
                for r in again), "regrasp")
    end = off[-1]
    last = int(end["ms"])
    result = record["hand_off"]
    require(result["first_unopposed_ms"] == loss and result["valid_until_ms"] == last
            and result["first_bound"]["ms"] == boundary and result["sample_count"] == len(off)
            and result["active_peak_Nm"] == result["generalized_peak_Nm"] == 0., "fault mismatch")
    require(result["last"]["dz_mm"] == float(end["dz_mm"]) and
            record["powered_at_last_valid_off"]["ms"] == last, "wrong comparison horizon")
    require(digest(history) == record["history_sha256"], "history changed")
    return dict(case=key, initial_native_checks=record["native_pickup_checks"],
        finger_pair=["thumb", peer], first_unopposed_ms=loss,
        first_zero_normal_ms=zero, opposition_returned=False,
        single_pad_recontacts=[dict(ms=int(r["ms"]), normal_by_part_N=json.loads(r["parts"]),
                                    upward_N=float(r["hand_up_N"])) for r in again],
        last_in_range_ms=last, object_descent_mm=-float(end["dz_mm"]),
        motion_relative_to_tip_midpoint_mm=float(end["tips_relative_mm"]),
        same_time_powered_relative_mm=float(powered[last]["tips_relative_mm"]),
        last_in_range_table_gap_mm=float(end["table_gap_mm"]), table_return_observed=False,
        first_out_of_range_ms=boundary, joint=joint, limit_deg=limit, observed_deg=float(bad["angle_deg"]),
        continued_hold_ms=1000, continued_hold_min_table_gap_mm=record["powered"]["min_clearance_mm"])


def verify(folder=EVIDENCE):
    meta = read(folder / "inputs.json")
    require(meta["matching_native_hashes"] == 31 and meta["state_kind"] == "mjSTATE_INTEGRATION"
            and meta["dt_s"] == .001 and meta["cut_step"] == 3550 and meta["end_step"] == 4550
            and meta["wire_stamp"] == WIRE and meta["manifest_sha256"] == WORKING
            and meta["nominal_control_identical"] and not meta["new_native_clearance_replay"]
            and not meta["hardware_rating"], "model or scope mismatch")
    summary = read(folder / "summary.json")
    require(summary["simulation_only"] and not summary["motor_or_safety_approval"], "approval mismatch")
    results = [analyze(folder, *case) for case in CASES]
    require(results == summary["trials"], "derived summary changed")
    receipt = HERE / "SHA256SUMS"
    require(digest(receipt) == RECEIPT_SHA256, "receipt changed")
    for line in receipt.read_text(encoding="ascii").splitlines():
        expected, relative = line.split("  ", 1)
        require(digest(folder / Path(relative).name) == expected, f"changed record {relative}")
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path, default=EVIDENCE, help="copy of the six original records")
    args = parser.parse_args()
    try:
        results = verify(args.evidence)
    except (OSError, ValueError, KeyError, IndexError, TypeError, csv.Error) as error:
        parser.exit(1, f"Rejected drive-loss evidence — {error}\n")
    for row in results:
        print(f"{row['case']} lost opposition at {row['first_unopposed_ms']} ms. "
              f"Last in-range sample {row['last_in_range_ms']} ms. "
              f"First {row['joint']} violation {row['first_out_of_range_ms']} ms.")
    print("Verified six original files and two powered holds. Table return remains unknown.")


if __name__ == "__main__":
    main()
