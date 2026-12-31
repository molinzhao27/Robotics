"""Sensitivity cases and published 28-34 AWG bounds. All drive currents are hypothetical DC inputs."""
import argparse
import csv
import io
import json
from math import exp, sqrt

from design import LENGTHS_MM, ROOT, output, rows

VOLTS = 24
BUSES = 5
# Hirose DF57H-4P-1.2V(21) / UL File E52653 binding limits (29 V governs over 50 V socket sheet).
UL_VOLTAGE_MAX_V = 29.0
UL_TEMP_MAX_C = 75.0
COPPER_ALPHA_PER_K = 0.00393  # Annealed copper TCR at 20 C
HOT_TEMP_C = 75.0
HOT_FACTOR = 1.0 + COPPER_ALPHA_PER_K * (HOT_TEMP_C - 20.0)
# Hirose ELC-343906-21-01 / ELC-322918-00-00 mated contact resistance limits (mated interface only).
CONTACT_INIT_OHM = 0.010
CONTACT_EOL_OHM = 0.020
# Prior study hypothetical comparison brackets (NOT real 28-34 AWG wire specs; preserved unchanged).
# ohm per m of ONE wire, ohm per mated pole, ohm shared path, ohm per tap loop
PATHS = {"low_R": (.13, .015, .05, .01), "high_R": (.18, .04, .12, .04)}
CASES = {
    "quiet": (.04,)*4,
    "one_distal": (.04, .04, .04, .55),
    "four_light": (.20,)*4,
    "four_moderate": (.60,)*4,
    "if_1.5A_is_DC": (1.50,)*4,
}
# Published 20 C single-conductor DC resistances (ohm/m) from primary datasheets (2026-12-30 audit).
# (tag, awg, wire_ohm_m, tether_ohm_m, contact_ohm, shared_ohm, tap_ohm, df57_4pos_max_A, temp_C, source)
AWG_PATHS = (
    ("legacy_low_R_hyp", "hyp", 0.130, 0.130, 0.015, 0.050, 0.010, 1.5, 20, "prior_study_hypothetical"),
    ("legacy_high_R_hyp", "hyp", 0.180, 0.180, 0.040, 0.120, 0.040, 1.5, 20, "prior_study_hypothetical"),
    ("awg28_cu_20C", "28", 0.197, 0.197, CONTACT_EOL_OHM, 0.050, 0.010, 1.5, 20, "Cooner_CZ1105_0.06ohm_ft"),
    ("awg28_p24_20C", "28", 0.224, 0.224, CONTACT_EOL_OHM, 0.080, 0.020, 1.5, 20, "Fisk_Percon24_90IACS_max"),
    ("awg28_p28_20C", "28", 0.238, 0.238, CONTACT_EOL_OHM, 0.120, 0.040, 1.5, 20, "Fisk_Percon28_85IACS_max"),
    ("awg28_p28_75C", "28", round(0.238 * HOT_FACTOR, 4), round(0.238 * HOT_FACTOR, 4),
     CONTACT_EOL_OHM, 0.120, 0.040, 1.5, 75, "Fisk_Percon28_at_75C_UL_cap"),
    ("awg28_detached_S0_20C", "22/28", 0.238, 0.053, CONTACT_EOL_OHM, 0.050, 0.010, 1.5, 20,
     "detached_22AWG_S0_plus_28AWG_Percon28_hand"),
    ("awg30_p24_20C", "30", 0.349, 0.349, CONTACT_EOL_OHM, 0.080, 0.020, 1.0, 20, "Fisk_Percon24_90IACS_max"),
    ("awg30_cu_20C", "30", 0.361, 0.361, CONTACT_EOL_OHM, 0.080, 0.020, 1.0, 20, "Cooner_CZ1320_0.110ohm_ft"),
    ("awg30_p28_20C", "30", 0.371, 0.371, CONTACT_EOL_OHM, 0.120, 0.040, 1.0, 20, "Fisk_Percon28_85IACS_max"),
    ("awg32_cu_20C", "32", 0.558, 0.558, CONTACT_EOL_OHM, 0.080, 0.020, 0.8, 20, "Cooner_CZ1322_0.170ohm_ft"),
    ("awg32_p28_20C", "32", 0.598, 0.598, CONTACT_EOL_OHM, 0.120, 0.040, 0.8, 20, "Fisk_Percon28_85IACS_max"),
    ("awg34_cu_20C", "34", 0.886, 0.886, CONTACT_EOL_OHM, 0.080, 0.020, 0.5, 20, "Cooner_CZ1321_0.270ohm_ft"),
    ("awg34_p28_20C", "34", 0.952, 0.952, CONTACT_EOL_OHM, 0.120, 0.040, 0.5, 20, "Fisk_Percon28_85IACS_max"),
)
# Slim R120 L8 Option C pose-aware loom centerline radii (mm) from slim/wiring/summary.json (stamp 0ba8aacb2a20a409, profile 065c7ac1, skeleton f73037e5, palm 661e74ac, 0.63 mm OD):
# - Moving crossings: thumb_cmc 5.5554 (R120 L8 wire256, fully inside OUTER_X at -10.680 mm; T19 physical landing row reversed, loose net IDs fixed at T18), thumb_opposition 6.2482 (converged 2.5 deg step), little_pip 7.1275.
#   Note: confirmed 5/15 crossings remain outside strict OUTER_X = -10.85 mm (index/middle/ring/little_spread + thumb_opposition; G1 excesses +0.33379/+0.05931/+0.09366/+0.30097/+0.46408 mm); HOLD maintained.
#   B1-S3 free design lengths 53.281922/55.271130/57.294061/59.347933 mm; shapes._tails adds 2x2.600 mm visible tail once (neutral CAD 58.47-64.54 mm includes 0 deg interp); solder prep unknown; never reuse archived jig.py (3.20 mm/end) or old T19 order.
# - Static fixed-install feeds (separate from moving joints): SLIM_STATIC_RADII_MM below (widened wrist duct Y=-5..+1, all 10 static spans >= 4x provisional screen at nominal).
# - Historical / superseded sensitivity screens preserved for reference: 3.18 / 4.30 mm (coarse-step/early-feed), 5.79 / 3.30 mm (prior 5 deg provisional).
SLIM_SUMMARY_STAMP = "0ba8aacb2a20a409"
SLIM_PROFILE_SHA256 = "065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5"
SLIM_SKELETON_SHA256 = "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"
SLIM_PALM_SHA256 = "661e74ac8016be14eecaf2ace075d9b3901c4c00dd033c3158d5e64a51bf4956"
SLIM_WIRE_OD_MM = 0.63
SLIM_MOVING_RADII_MM = (5.5554, 6.2482, 7.1275)
# Static centerline radii (mm) by span, three readings of the same released route:
#   solver   summary.json. For S0 it covers the wrist run to J1..J5.
#   exported tightest arc of the nominal CAD wires, whole span (slim.electronics._arcs).
#   stored   three-point fit at the stored wire nodes, whole span (slim.wiring.shapes).
# None of them is a measurement of a real wire. test_static_bend.py recomputes all three.
SLIM_STATIC_RADII_MM = {
    "B1-S0": (3.47, 3.36, 3.47), "B1-S1": (4.63, 4.63, 4.63),
    "B2-S0": (11.11, 10.86, 11.11), "B2-S1": (5.48, 5.41, 5.48),
    "B3-S0": (18.89, 18.79, 18.89), "B3-S1": (4.82, 4.87, 4.82),
    "B4-S0": (15.07, 14.73, 15.11), "B4-S1": (3.63, 3.61, 3.64),
    "B5-S0": (4.33, 4.37, 4.33), "B5-S1": (4.17, 4.18, 4.18),
}
_wrist = [r for span, r in SLIM_STATIC_RADII_MM.items() if span.endswith("S0")]
_feed = [r for span, r in SLIM_STATIC_RADII_MM.items() if span.endswith("S1")]
SLIM_WRIST_HEADER_FAN_RADIUS_MM, SLIM_WRIST_EXPORTED_RADIUS_MM, SLIM_WRIST_STORED_RADIUS_MM = map(min, zip(*_wrist))
SLIM_STATIC_FEED_MIN_RADIUS_MM, SLIM_STATIC_FEED_EXPORTED_RADIUS_MM, _ = map(min, zip(*_feed))
# Our own provisional screen for fixed bends, inner radius over OD. NOT a supplier or standard limit.
# No wire is chosen, so no supplier figure exists yet. Passing it approves nothing.
STATIC_SCREEN_RATIO = 4.0
HISTORICAL_STRESS_RADII_MM = (3.18, 4.30)
PRIOR_PROVISIONAL_RADII_MM = (5.79, 3.30)
# Seven PIP/DIP drives validated at 3.60 mm nominal rear-pad-to-PETG-cheek clearance on integrated p58 CAD (412 parts).
NEAR_PETG_DRIVES = (
    "index_pip", "index_dip", "middle_pip", "middle_dip", "ring_pip", "ring_dip", "little_pip",
)
NEAR_PETG_CLEARANCE_MM = 3.60


def feed_detail(amps, wire, contact, shared, tap, lengths_mm=LENGTHS_MM, tether_wire=None):
    """One repeated branch with separated wire, contact, tap/shared losses and return drop."""
    s0_wire = wire if tether_wire is None else tether_wire
    wire_per_seg = [s0_wire] + [wire] * (len(lengths_mm) - 1)
    voltage = float(VOLTS)
    return_drop = 0.0
    wire_loss = 0.0
    contact_loss = 0.0
    other_loss = 0.0
    nodes = []
    for i, (mm, w_ohm) in enumerate(zip(lengths_mm, wire_per_seg, strict=True)):
        current = sum(amps[max(0, i - 1):])
        r_wire_loop = 2.0 * mm / 1000.0 * w_ohm
        r_contact_loop = (4.0 * contact) if i == 0 else 0.0
        r_other_loop = shared if i == 0 else tap
        r_total = r_wire_loop + r_contact_loop + r_other_loop
        voltage -= current * r_total
        # Symmetric supply/return legs: return-side voltage rise relative to box star ground.
        return_drop += current * (0.5 * r_total)
        wire_loss += current**2 * r_wire_loop
        contact_loss += current**2 * r_contact_loop
        other_loss += current**2 * r_other_loop
        if i:
            nodes.append(voltage)
    total_loss = wire_loss + contact_loss + other_loss
    return {
        "nodes_V": nodes,
        "distal_V": nodes[-1],
        "loop_drop_V": VOLTS - nodes[-1],
        "return_drop_V": return_drop,
        "wire_loss_W": wire_loss,
        "contact_loss_W": contact_loss,
        "other_loss_W": other_loss,
        "total_loss_W": total_loss,
    }


def feed(amps, path):
    """One repeated branch. Model tap resistance on the through path before each node."""
    wire, contact, shared, tap = path
    d = feed_detail(amps, wire, contact, shared, tap)
    return d["nodes_V"], d["total_loss_W"]


def inner_bend_ratio(centerline_radius_mm, wire_od_mm):
    """Industry bend-radius multiplier R_inner / d, where R_inner = R_c - d/2."""
    return (centerline_radius_mm - 0.5 * wire_od_mm) / wire_od_mm


def bend_columns(span, solver_mm):
    """Schedule columns for one span. min_Rc_mm is always the tightest known reading."""
    static = SLIM_STATIC_RADII_MM.get(span)
    if static is None:                      # moving crossing, solver minimum over the whole travel
        tightest, exported, stored = solver_mm, "not_compared", "not_compared"
        status = "HOLD_moving_flex_unqualified"
    else:
        assert static[0] == solver_mm, span
        tightest, exported, stored = min(static), f"{static[1]:.2f}", f"{static[2]:.2f}"
        low = inner_bend_ratio(tightest, SLIM_WIRE_OD_MM) < STATIC_SCREEN_RATIO
        status = "HOLD_below_provisional_4x_screen" if low else "HOLD_passes_provisional_4x_screen_only"
    return {
        "solver_Rc_mm": f"{solver_mm:.2f}", "exported_arc_Rc_mm": exported, "stored_point_Rc_mm": stored,
        "min_Rc_mm": f"{tightest:.2f}",
        "inner_R_over_0.63mm_OD": f"{inner_bend_ratio(tightest, SLIM_WIRE_OD_MM):.2f}",
        "bend_status": status,
    }


def _load_verified_summary():
    """Load slim/wiring/summary.json when present and fail closed on any source or stamp drift."""
    summary_path = ROOT.parent / "slim" / "wiring" / "summary.json"
    if not summary_path.exists():
        return None
    summary = json.loads(summary_path.read_text(encoding="utf8"))
    assert summary.get("stamp") == SLIM_SUMMARY_STAMP, f"summary stamp changed: {summary.get('stamp')}"
    sources = summary.get("sources", {})
    assert sources.get("profile_sha256") == SLIM_PROFILE_SHA256, f"profile_sha256 mismatch: {sources}"
    assert sources.get("skeleton_sha256") == SLIM_SKELETON_SHA256, f"skeleton_sha256 mismatch: {sources}"
    assert sources.get("palm_sha256") == SLIM_PALM_SHA256, f"palm_sha256 mismatch: {sources}"
    return summary


def schedule():
    """Regenerate fabricator_schedule.csv lengths, solver radii, motion/slack notes, and bend columns.

    When slim/wiring/summary.json is present, verifies its stamp and source hashes fail-closed
    and recomputes cad_len_{min,max}_mm, solver_Rc_mm, motion_context, and crossing slack/skew
    directly from summary.json so partial regeneration cannot leave stale lengths behind.
    """
    with (ROOT / "fabricator_schedule.csv").open(encoding="utf8", newline="") as f:
        table = list(csv.DictReader(f))
    summary = _load_verified_summary()
    out = io.StringIO()
    writer = csv.DictWriter(out, table[0], lineterminator="\n")
    writer.writeheader()
    for row in table:
        updated = dict(row)
        span = row["span"]
        digit = row["digit"]
        if summary is not None:
            if span.endswith("-S0"):
                w = summary["fixed"][f"{digit}.wrist"]
                updated["cad_len_min_mm"] = f"{min(w['lengths']):.1f}"
                updated["cad_len_max_mm"] = f"{max(w['lengths']):.1f}"
                updated["slack_and_tolerance_note"] = (
                    "cut_tol_pm0.20mm_J1_J5_only_strap_flush_Y1p00_reject_0.10mm_feeler_bench_tether_TBD"
                )
                solver_mm = round(float(w["min_radius"]), 2)
            elif span.endswith("-S1"):
                fd = summary["fixed"][f"{digit}.feed"]
                updated["cad_len_min_mm"] = f"{min(fd['lengths']):.1f}"
                updated["cad_len_max_mm"] = f"{max(fd['lengths']):.1f}"
                solver_mm = round(float(fd["min_radius"]), 2)
            else:
                joint = row["ordered_axes"].split("->")[0].split(":")[1]
                c = summary["crossings"][joint]
                updated["cad_len_min_mm"] = f"{min(c['lengths']):.2f}"
                updated["cad_len_max_mm"] = f"{max(c['lengths']):.2f}"
                solver_mm = round(float(c["min_radius"]), 2)
                updated["motion_context"] = f"moving_at_{float(c['at']):.1f}deg"
                layout = c["layout"]
                if joint == "thumb_cmc":
                    updated["slack_and_tolerance_note"] = (
                        f"route_slack_{float(layout[-2]):.2f}mm_skew_{float(layout[-1]):+.2f}mm_per_mm"
                        "_cut_tol_+0.05_to_+0.20mm_nom+0.125pm0.075_reject_lt_+0.05_bench_le_12.30mm"
                        "_T19_physical_row_reversed_verify_continuity_no_vendor_lead_inference"
                    )
                elif joint in ("index_spread", "middle_spread", "ring_spread", "little_spread"):
                    updated["slack_and_tolerance_note"] = (
                        f"route_slack_{float(layout[-2]):.2f}mm_skew_{float(layout[-1]):+.2f}mm_per_mm"
                        "_cut_tol_pm0.10mm_4_unique_lines_current_limits_only_sample_little_first"
                    )
                else:
                    updated["slack_and_tolerance_note"] = (
                        f"route_slack_{float(layout[-2]):.2f}mm_skew_{float(layout[-1]):+.2f}mm_per_mm_cut_tol_pm0.5mm_study"
                    )
        else:
            solver_mm = float(row["solver_Rc_mm"])
        writer.writerow({**updated, **bend_columns(span, solver_mm)})
    return out.getvalue()


def poll_us(baud, axes=4, request=16, reply=24, bits=10, gaps_us=100):
    return axes * ((request + reply) * bits * 1e6 / baud + gaps_us)


def rise(watts, kelvin_per_watt, seconds, joule_per_kelvin=12):
    return watts * kelvin_per_watt * (1 - exp(-seconds / (kelvin_per_watt * joule_per_kelvin)))


def capacitor_voltage(energy_J, capacitance_F, initial_V=VOLTS):
    return sqrt(initial_V**2 + 2 * energy_J / capacitance_F)


def energy_to_voltage(target_V, capacitance_F, initial_V=VOLTS):
    return 0.5 * capacitance_F * (target_V**2 - initial_V**2)


def reports():
    power, awg_bounds, link, thermal = [], [], [], []
    for name, loads in CASES.items():
        for tag, path in PATHS.items():
            amps = sum(loads)
            nodes, heat = feed(loads, path)
            power.append((name, tag, *loads, round(amps, 3), round(amps*BUSES, 3),
                          round(VOLTS*amps*BUSES, 3), round(nodes[-1], 4),
                          round(heat, 4), round(amps**2 * 4 * path[1], 4),
                          "reject" if amps > .8 else "study_only"))
    # Detailed 28-34 AWG published 20 C (and 75 C hot) bounds across non-simultaneous & screen cases.
    for case_name in ("quiet", "one_distal", "four_light"):
        loads = CASES[case_name]
        amps = sum(loads)
        for tag, awg, wire_r, tether_r, contact_r, shared_r, tap_r, max_a, temp_c, src in AWG_PATHS:
            d = feed_detail(loads, wire_r, contact_r, shared_r, tap_r, tether_wire=tether_r)
            if amps > max_a:
                screen = "exceeds_df57_pin_rating"
            elif tag.startswith("legacy_"):
                screen = "hypothetical_prior_ref"
            elif amps > 0.8:
                screen = "reject"
            else:
                screen = "study_only"
            awg_bounds.append((
                case_name, tag, awg, temp_c, wire_r, tether_r, round(contact_r * 1000, 1),
                round(amps, 3), max_a, round(d["distal_V"], 4), round(d["loop_drop_V"], 4),
                round(d["return_drop_V"], 4), round(d["wire_loss_W"], 4),
                round(d["contact_loss_W"], 4), round(d["contact_loss_W"] * BUSES, 4),
                round(d["other_loss_W"], 4), round(d["total_loss_W"], 4), screen, src,
            ))
    for baud in (115200, 500000, 1000000, 2000000, 3000000):
        for count in (4, 20):
            scan = poll_us(baud, count)
            link.append((baud, count, round(scan, 1), round(1e6/scan, 2),
                         round(.7e6/scan, 2), round(scan/100, 2)))
    # Preserve legacy 10 & 30 K/W rows; add 45 K/W (covered finger quarter) & 75 K/W (bare drive still air).
    for watts in (.5, 1, 2, 4.8):
        for theta in (10, 30, 45, 75):
            thermal.append((watts, 20*watts, theta, 12, round(rise(watts, theta, 60), 3),
                            round(rise(watts, theta, 600), 3), watts*theta))
    return {
        "power.csv": rows("case path base_A bend1_A bend2_A tip_A branch_A hand_A "
                          "source_W distal_V path_loss_W_per_digit palm_contacts_W_per_digit screen", power),
        "awg_bounds.csv": rows("case path awg temp_C wire_ohm_per_m tether_ohm_per_m contact_mOhm "
                               "branch_A df57_4pos_max_A distal_V loop_drop_V return_drop_V "
                               "wire_loss_W contact_loss_W hand_10plug_contact_W other_loss_W "
                               "total_loss_W screen source", awg_bounds),
        "timing.csv": rows("baud nodes_per_bus scan_us ideal_Hz at_70pct_Hz load_at_100Hz_pct", link),
        "heat.csv": rows("loss_W_per_drive loss_W_hand assumed_K_per_W assumed_J_per_K "
                         "rise_60s_K rise_600s_K rise_steady_K", thermal),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    output({**reports(), "fabricator_schedule.csv": schedule()}, parser.parse_args().write)
    e_29v = energy_to_voltage(UL_VOLTAGE_MAX_V, 0.00047) * 1000
    print(f"Example only: 50 mJ into 470 uF at 24 V gives {capacitor_voltage(.05, .00047):.2f} V "
          f"(UL 29 V cap reached at {e_29v:.1f} mJ)")
