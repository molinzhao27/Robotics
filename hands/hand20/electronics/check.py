"""Offline consistency checks. --pcb also parses the KiCad board with kiutils."""
import argparse
import csv
import hashlib
import io
import json
import math
import sys
from collections import Counter
from itertools import combinations
from pathlib import Path

import budget
import design


def check_tables():
    tables = design.tables()
    design.output({**tables, "interposer.kicad_pcb": design.pcb(), **budget.reports(),
                   "fabricator_schedule.csv": budget.schedule()}, False)
    def read(name):
        return list(csv.DictReader(io.StringIO(tables[name + ".csv"])))

    ports, axes, nets, harness = map(read, ("ports", "axes", "nets", "harness"))
    assert len(set(row[k] for row in ports for k in ("rx", "tx", "de"))) == 15
    assert len({a["joint"] for a in axes}) == 20
    assert sorted(int(a["logical_id"]) for a in axes) == list(range(1, 21))
    assert all(a[k] == "TBD" for a in axes for k in ("vendor_address", "serial", "motor_pin_map"))
    assert len(harness) == 100 and len(nets) == 20
    assert len({net["net"] for net in nets}) == 20
    for channel in ports:
        lane = channel["bus"]
        ordered = [a for a in axes if a["bus"] == lane]
        assert len(ordered) == 4 and all(a["joint"].startswith(channel["digit"] + "_") for a in ordered)
        for role in design.NETS:
            name = lane + "_" + role
            net, = [n for n in nets if n["net"] == name]
            assert net["in_ref"] == channel["input"] and net["out_ref"] == channel["output"]
            path = [w for w in harness if w["net"] == name]
            assert [w["end"] for w in path] == [channel["input"]+"."+net["in_pin"]] + [a["tap"] for a in ordered]
            assert [w["origin"] for w in path] == ["BOX"+lane[1:], channel["output"]+"."+net["out_pin"]] + [
                a["tap"] for a in ordered[:-1]]
            assert tuple(int(w["allowance_mm"]) for w in path) == design.LENGTHS_MM
    with (design.ROOT / "bom.csv").open(encoding="utf8") as f:
        items = list(csv.DictReader(f))
    assert all(len(row) == 6 and all(row.values()) for row in items)
    qty = {row["item"]: float(row["qty"]) for row in items}
    assert qty["contacts"] == len(nets)*2 and qty["stator interface"] == len(axes)
    assert qty["J1-J10"] == qty["plugs"] == len(ports)*2
    for pair, stock, cores in (("power", "wrist and digit power", 1), ("twist", "wrist and digit data", 2)):
        total = sum(int(w["allowance_mm"]) for w in harness if w["pair"] == pair)
        assert math.isclose(total / (1000 * cores), qty[stock])
    print("5 channels, 20 logical axes, 20 interposer nets and 100 wire segments checked")
    return nets


def check_math():
    for amps in budget.CASES.values():
        for path in budget.PATHS.values():
            nodes, heat = budget.feed(amps, path)
            assert all(a > b > 0 for a, b in zip([budget.VOLTS]+nodes, nodes))
            delivered = sum(i*v for i, v in zip(amps, nodes, strict=True))
            assert math.isclose(delivered + heat, budget.VOLTS * sum(amps))
    assert budget.feed((0,)*4, budget.PATHS["high_R"]) == ([24]*4, 0.)
    nodes, heat = budget.feed((0, 0, 0, 1), (1, 0, 0, 0))
    assert math.isclose(heat, 2 * .84) and math.isclose(nodes[-1], 24-1.68)
    # New 28-34 AWG published-resistance, return-drop, split-tether, hot-wire and bend-ratio checks
    for case_name in ("quiet", "one_distal", "four_light"):
        amps = budget.CASES[case_name]
        for tag, awg, wire_r, tether_r, contact_r, shared_r, tap_r, max_a, temp_c, _ in budget.AWG_PATHS:
            d = budget.feed_detail(amps, wire_r, contact_r, shared_r, tap_r, tether_wire=tether_r)
            assert all(a > b > 0 for a, b in zip([budget.VOLTS] + d["nodes_V"], d["nodes_V"]))
            delivered = sum(i * v for i, v in zip(amps, d["nodes_V"], strict=True))
            assert math.isclose(delivered + d["total_loss_W"], budget.VOLTS * sum(amps))
            assert math.isclose(d["wire_loss_W"] + d["contact_loss_W"] + d["other_loss_W"], d["total_loss_W"])
            assert math.isclose(2 * d["return_drop_V"], d["loop_drop_V"])
            if not tag.startswith("legacy_"):
                assert wire_r > budget.PATHS["high_R"][0], f"{tag} must exceed legacy high_R 0.18 ohm/m"
    # Verify detached 22 AWG tether reduces drop and wire heat vs uniform 28 AWG Percon 28
    by_tag = {row[0]: row for row in budget.AWG_PATHS}
    d_unif = budget.feed_detail(budget.CASES["four_light"], by_tag["awg28_p28_20C"][2],
                                by_tag["awg28_p28_20C"][4], by_tag["awg28_p28_20C"][5], by_tag["awg28_p28_20C"][6])
    d_det = budget.feed_detail(budget.CASES["four_light"], by_tag["awg28_detached_S0_20C"][2],
                               by_tag["awg28_detached_S0_20C"][4], by_tag["awg28_detached_S0_20C"][5],
                               by_tag["awg28_detached_S0_20C"][6], tether_wire=by_tag["awg28_detached_S0_20C"][3])
    assert d_det["loop_drop_V"] < d_unif["loop_drop_V"] and d_det["wire_loss_W"] < 0.5 * d_unif["wire_loss_W"]
    # Verify 75 C hot-conductor factor (~+21.6% over 20 C)
    assert math.isclose(budget.HOT_FACTOR, 1.21615, abs_tol=1e-5)
    assert by_tag["awg28_p28_75C"][2] > by_tag["awg28_p28_20C"][2] * 1.21
    # Verify 34 AWG DF57 0.5 A/pin limit is flagged on one_distal (0.67 A) and four_light (0.80 A)
    awg_rows = list(csv.DictReader(io.StringIO(budget.reports()["awg_bounds.csv"])))
    flagged_34 = [r for r in awg_rows if r["awg"] == "34" and r["case"] in ("one_distal", "four_light")]
    assert len(flagged_34) == 4 and all(r["screen"] == "exceeds_df57_pin_rating" for r in flagged_34)
    # Verify Slim inner-surface bend ratios R_inner / d (Option C wire211, stamp d3426053e83318b7):
    # 1) Pose-aware moving crossings: thumb_cmc 5.7508, thumb_opposition 6.2482 (2.5 deg conv.), little_pip 7.1275 mm
    r_cmc, r_opp, r_lpip = budget.SLIM_MOVING_RADII_MM
    assert math.isclose(budget.inner_bend_ratio(r_cmc, 0.63), (r_cmc - 0.315) / 0.63, abs_tol=1e-6)
    assert budget.inner_bend_ratio(r_cmc, 0.63) >= 8.0   # 8.63x d at 0.63 mm max DF57-2830SCF OD
    assert budget.inner_bend_ratio(r_opp, 0.63) >= 8.2   # 9.42x d at 0.63 mm OD (2.5 deg converged)
    assert budget.inner_bend_ratio(r_cmc, 0.61) >= 8.2   # 8.93x d at 0.61 mm Cooner CZ 1105 nom OD
    assert budget.inner_bend_ratio(r_lpip, 0.63) >= 10.8  # 10.81x d little_pip moving crossing
    # 2) Separate static fixed-install feeds (non-moving, post-brace Option C widened wrist duct).
    # All 5 wrist runs now clear our own provisional 4x screen at 0.63 mm OD (tightest B1-S0: 3.47 solver, 3.36 exported, 3.47 stored).
    assert budget.SLIM_WRIST_HEADER_FAN_RADIUS_MM == 3.47
    assert budget.SLIM_WRIST_EXPORTED_RADIUS_MM == 3.36 and budget.SLIM_WRIST_STORED_RADIUS_MM == 3.47
    assert 4.8 <= budget.inner_bend_ratio(budget.SLIM_WRIST_EXPORTED_RADIUS_MM, 0.63) < 5.1   # 4.83x d exported
    assert 4.9 <= budget.inner_bend_ratio(budget.SLIM_WRIST_STORED_RADIUS_MM, 0.63) < 5.2     # 5.01x d stored/solver
    assert budget.inner_bend_ratio(budget.SLIM_WRIST_EXPORTED_RADIUS_MM, 0.80) < budget.STATIC_SCREEN_RATIO  # 3.70x at 0.80 ceiling
    assert 5.0 <= budget.inner_bend_ratio(budget.SLIM_STATIC_FEED_MIN_RADIUS_MM, 0.63) < 5.5  # 5.26x d ring.feed
    assert 5.0 <= budget.inner_bend_ratio(budget.SLIM_STATIC_FEED_EXPORTED_RADIUS_MM, 0.63) < 5.5  # 5.23x d exported
    # 3) Preserved historical stress-case radii (3.18 mm, 4.30 mm)
    assert math.isclose(budget.inner_bend_ratio(3.18, 0.61), (3.18 - 0.305) / 0.61, abs_tol=1e-6)
    assert budget.inner_bend_ratio(3.18, 0.61) < 5.0  # historical stress case: below 8x swinging
    assert budget.inner_bend_ratio(3.18, 0.80) < 4.0  # historical stress case: below our provisional 4x screen
    assert budget.inner_bend_ratio(4.30, 0.61) < 7.0  # historical stress case: below 8x swinging
    # Verify timing, thermal (including still-air 45/75 K/W), and UL 29 V regeneration cap
    assert budget.poll_us(1000000) == 2000 and budget.poll_us(1000000, 20) == 10000
    assert math.isclose(budget.rise(1, 10, 120), 10*(1-1/math.e))
    heat_rows = list(csv.DictReader(io.StringIO(budget.reports()["heat.csv"])))
    assert {int(r["assumed_K_per_W"]) for r in heat_rows} == {10, 30, 45, 75}
    assert round(budget.capacitor_voltage(.05, .00047), 2) == 28.08
    e_29v = budget.energy_to_voltage(budget.UL_VOLTAGE_MAX_V, .00047)
    assert math.isclose(budget.capacitor_voltage(e_29v, .00047), budget.UL_VOLTAGE_MAX_V, abs_tol=1e-9)
    assert math.isclose(e_29v * 1000, 62.275, abs_tol=1e-3)
    print("DC energy balance, 28-34 AWG bounds, return drop, bend ratios, scan time and thermal / UL 29 V regen checked")


def check_board(nets):
    from kiutils.board import Board
    board = Board.from_file(str(design.ROOT / "interposer.kicad_pcb"))
    edge, = [g for g in board.graphicItems if g.layer == "Edge.Cuts"]
    assert (edge.start.X, edge.start.Y, edge.end.X, edge.end.Y) == (77, 61, 123, 91)
    assert board.general.thickness == 1.2 and len(board.footprints) == 14
    pads, holes, bodies = [], [], []
    for fp in board.footprints:
        ref = fp.graphicItems[0].text
        x, y = fp.position.X-100, 100-fp.position.Y
        if ref.startswith("H"):
            holes.append((x, y))
            p, = fp.pads
            assert p.type == "np_thru_hole" and p.drill.diameter == 2.4
            assert abs(x)+2.5 < 23 and 11.5 < y < 36.5
            continue
        n = int(ref[1:])
        assert x == ((n-1)%5-2)*8 and y == (12.5 if n <= 5 else 35.5)
        assert fp.position.angle == (0 if n <= 5 else 180)
        assert abs(x)+3.7 < 23 and 12 < y < 36
        bodies.append((x, y))
        assert len(fp.pads) == 6
        for pad in fp.pads:
            assert "F.Paste" not in pad.layers
            if pad.net:
                pads.append((ref, pad.number, pad.net.name))
    assert set(holes) == set(design.HOLES)
    for x, y in bodies:
        for hx, hy in holes:
            assert math.hypot(max(0, abs(x-hx)-3.7), max(0, abs(y-hy)-3)) > 2.5
    for (x, y), (u, v) in combinations(bodies, 2):
        assert abs(x-u) > 7.4 or abs(y-v) > 6
    assert Counter(pads) == Counter((net[end+"_ref"], net[end+"_pin"], net["net"])
                                    for net in nets for end in ("in", "out"))
    print("Parsed placement, fastener clearances, 40 connected pads and CSV agreement checked")


def check_assembly():
    from handcad.electronics import build
    from handcad.skeleton import JOINTS
    rows = csv.DictReader(io.StringIO(design.tables()["axes.csv"]))
    assert tuple(r["joint"] for r in sorted(rows, key=lambda a: int(a["logical_id"]))) == JOINTS
    parts = {p.name: p for p in build()}
    board = parts["wrist_interposer"]
    assert set(map(tuple, board.meta["mount_xy_mm"])) == set(design.HOLES)
    assert math.isclose(board.shape.Volume(), (46*30 - 4*math.pi*1.2**2)*1.2)
    for n, (digit, first, *_) in enumerate(design.PORTS, 1):
        for index, y in ((n, 12.5), (n+5, 35.5)):
            conn = parts[f"interposer_j{index}"]
            assert conn.meta["digit"] == digit
            box = conn.shape.BoundingBox()
            for got, expected in zip((*conn.shape.Center().toTuple(), box.xlen, box.ylen, box.zlen),
                                     (8*n-24, y, 12.7, 7.4, 6, 3), strict=True):
                assert math.isclose(got, expected, abs_tol=1e-5)
        chain = JOINTS[first-1:first+3]
        for a, b in zip(("wrist", f"J{n+5}", *chain[:-1]), (f"J{n}", *chain), strict=True):
            loom = parts[f"loom_{b.lower()}"]
            assert loom.meta["source"] == a and loom.meta["destination"] == b
    print("Assembly board, ten connectors, joint order and 25 loom endpoints agree")


def check_slim_wiring():
    """Verify electronics bounds & fabricator_schedule.csv against slim/wiring/summary.json when present."""
    summary_path = design.ROOT.parent / "slim" / "wiring" / "summary.json"
    if not summary_path.exists():
        return
    summary = json.loads(summary_path.read_text(encoding="utf8"))
    assert summary["stamp"] == budget.SLIM_SUMMARY_STAMP, f"summary stamp changed: {summary['stamp']}"
    sources = summary.get("sources", {})
    assert sources.get("profile_sha256") == budget.SLIM_PROFILE_SHA256, f"profile_sha256 mismatch: {sources}"
    assert sources.get("skeleton_sha256") == budget.SLIM_SKELETON_SHA256, f"skeleton_sha256 mismatch: {sources}"
    assert sources.get("palm_sha256") == budget.SLIM_PALM_SHA256, f"palm_sha256 mismatch: {sources}"
    profile_path = design.ROOT.parent / "slim" / "architecture" / "profile.json"
    if profile_path.exists():
        assert hashlib.sha256(profile_path.read_bytes()).hexdigest() == budget.SLIM_PROFILE_SHA256
    assert math.isclose(summary["wire_od"], budget.SLIM_WIRE_OD_MM, abs_tol=1e-6)
    assert math.isclose(summary["pitch"], 0.75, abs_tol=1e-6)
    crossings, fixed = summary["crossings"], summary["fixed"]
    # Verify converged 2.5 deg thumb_opposition step and critical moving radii
    opp = crossings["thumb_opposition"]
    assert len(opp["angles"]) == 43 and math.isclose(opp["angles"][1] - opp["angles"][0], 2.5, abs_tol=1e-6)
    assert math.isclose(crossings["thumb_cmc"]["min_radius"], budget.SLIM_MOVING_RADII_MM[0], abs_tol=1e-4)
    assert math.isclose(opp["min_radius"], budget.SLIM_MOVING_RADII_MM[1], abs_tol=1e-4)
    assert math.isclose(crossings["little_pip"]["min_radius"], budget.SLIM_MOVING_RADII_MM[2], abs_tol=1e-4)
    # Verify the solver radii. The wrist value covers the header fan only, see budget.SLIM_STATIC_RADII_MM
    min_wrist = min(v["min_radius"] for k, v in fixed.items() if k.endswith(".wrist"))
    min_feed = min(v["min_radius"] for k, v in fixed.items() if k.endswith(".feed"))
    assert math.isclose(min_wrist, budget.SLIM_WRIST_HEADER_FAN_RADIUS_MM, abs_tol=1e-4)
    assert math.isclose(min_feed, budget.SLIM_STATIC_FEED_MIN_RADIUS_MM, abs_tol=1e-4)
    # Verify fabricator_schedule.csv agrees with summary.json and stays within study allowances
    sched_path = design.ROOT / "fabricator_schedule.csv"
    assert sched_path.exists(), "missing fabricator_schedule.csv"
    with sched_path.open(encoding="utf8") as fh:
        sched = list(csv.DictReader(fh))
    assert len(sched) == 25
    by_span = {r["span"]: r for r in sched}
    tables = design.tables()
    axes = list(csv.DictReader(io.StringIO(tables["axes.csv"])))
    for n, (digit, *_) in enumerate(design.PORTS, 1):
        bus = f"B{n}"
        w = fixed[f"{digit}.wrist"]
        r0 = by_span[f"{bus}-S0"]
        assert math.isclose(float(r0["cad_len_min_mm"]), min(w["lengths"]), abs_tol=0.05)
        assert math.isclose(float(r0["cad_len_max_mm"]), max(w["lengths"]), abs_tol=0.05)
        assert math.isclose(float(r0["solver_Rc_mm"]), w["min_radius"], abs_tol=0.01)
        f = fixed[f"{digit}.feed"]
        r1 = by_span[f"{bus}-S1"]
        assert math.isclose(float(r1["cad_len_max_mm"]), max(f["lengths"]), abs_tol=0.05)
        assert math.isclose(float(r1["solver_Rc_mm"]), f["min_radius"], abs_tol=0.01)
        assert float(r1["cad_len_max_mm"]) < design.LENGTHS_MM[1]
        for r in (r0, r1):
            readings = [float(r[k]) for k in ("solver_Rc_mm", "exported_arc_Rc_mm", "stored_point_Rc_mm")]
            assert float(r["min_Rc_mm"]) == min(readings), r["span"]
        d_axes = [a for a in axes if a["bus"] == bus]
        in_hand_max = max(f["lengths"])
        for k in range(3):
            c = crossings[d_axes[k]["joint"]]
            rk = by_span[f"{bus}-S{k+2}"]
            assert math.isclose(float(rk["cad_len_max_mm"]), max(c["lengths"]), abs_tol=0.05)
            assert math.isclose(float(rk["min_Rc_mm"]), c["min_radius"], abs_tol=0.01)
            assert float(rk["cad_len_max_mm"]) < design.LENGTHS_MM[k + 2]
            in_hand_max += max(c["lengths"])
        assert in_hand_max < sum(design.LENGTHS_MM[1:]) * 0.55, f"{digit} in-hand max {in_hand_max}"
    assert all(r["motor_pinout_status"] == "TBD_pinout_unassigned" for r in sched)
    assert all(r["bend_status"].startswith("HOLD_") for r in sched)
    below = {r["span"] for r in sched if r["bend_status"] == "HOLD_below_provisional_4x_screen"}
    assert below == set(), f"unexpected static spans below 4x screen: {below}"
    # Machine-readable cut-tolerance separation guard (rejects stale/contradictory generic tolerances):
    wrist_spans = {f"B{n}-S0" for n in range(1, 6)}
    spread_spans = {"B2-S2", "B3-S2", "B4-S2", "B5-S2"}
    cmc_span = "B1-S3"
    for sp, row in by_span.items():
        note = row["slack_and_tolerance_note"]
        if sp in wrist_spans:
            assert "pm0.20mm_J1_J5_only" in note and "0.10mm_feeler" in note and "pm0.5mm" not in note, sp
        elif sp == cmc_span:
            assert "+0.05_to_+0.20mm_nom+0.125pm0.075_reject_lt_+0.05" in note and "12.30mm" in note and "pm0.5mm" not in note, sp
        elif sp in spread_spans:
            assert "pm0.10mm_4_unique_lines_current_limits_only" in note and "sample_little_first" in note and "pm0.5mm" not in note, sp
        else:
            assert "pm0.10mm" not in note and "+0.05_to_+0.20mm" not in note and "pm0.20mm_J1_J5_only" not in note, sp
    axis_names = {a["joint"] for a in axes}
    assert len(budget.NEAR_PETG_DRIVES) == 7 and set(budget.NEAR_PETG_DRIVES) <= axis_names
    print(f"Slim post-brace Option C summary.json (stamp {budget.SLIM_SUMMARY_STAMP} + source hashes), 7 near-PETG drives and fabricator_schedule.csv checked")


def check_interposer_fit():
    """Offline 2x KiCad-vs-CAD fit, Hirose EDC-343906-21-04 pad/stencil & SHA-256 audit."""
    proto = design.ROOT / "interposer-prototype"
    if not (proto / "check.py").exists():
        return
    sys.path.insert(0, str(proto))
    import check as pcheck
    facts, parts = pcheck.geometry(proto)
    st = pcheck.study(design.ROOT, parts)
    assert st["interposer_sha256_unchanged"] is True
    # Verify all 18 KiCad files remain byte-identical to clean KiCad 9.0.9 results.json
    res = json.loads((proto / "results.json").read_text(encoding="utf8"))
    for rel, want in res["sha256"].items():
        assert hashlib.sha256((proto / rel).read_bytes()).hexdigest() == want, f"KiCad file drifted: {rel}"
    # Verify Hirose EDC-343906-21-04 Rev 0 pads, 0.1 mm stencil area ratio, and worst-case 10-header clearances
    j1 = parts["J1"]
    sig = [p for p in j1["pads"] if p["num"].isdigit()]
    assert len(sig) == 4 and all(0.60 <= p["size"][0] <= 0.65 and 0.85 <= p["size"][1] <= 0.90 for p in sig)
    # 0.10 mm metal mask (100% aperture ratio) area ratio = (w*h) / (2*(w+h)*t) >= 1.7 (IPC-7525 min 0.66)
    w, h = sig[0]["size"]
    area_ratio = (w * h) / (2.0 * (w + h) * 0.10)
    assert area_ratio >= 1.70
    # Worst-case 6.80 x 4.35 mm header body clearances across J1..J10 and H1..H4 (Ø5 washer R=2.50)
    x0, y0, x1, y1 = 77.0, 61.0, 123.0, 91.0
    holes = [parts[f"H{i}"]["at"] for i in range(1, 5)]
    js = [parts[f"J{i}"] for i in range(1, 11)]
    for f in js:
        cx, cy = f["at"]
        assert min(cx - 3.40 - x0, x1 - (cx + 3.40), cy - 2.175 - y0, y1 - (cy + 2.175)) >= 1.30
        for p in f["pads"]:
            px, py = p["at"]
            sx, sy = p["size"]
            assert min(px - sx/2 - x0, x1 - (px + sx/2), py - sy/2 - y0, y1 - (py + sy/2)) >= 1.19
        for hx, hy in holes:
            assert math.hypot(max(0.0, abs(cx - hx) - 3.40), max(0.0, abs(cy - hy) - 2.175)) - 2.50 >= 1.85
    for a, b in combinations(js, 2):
        ax, ay = a["at"]
        bx, by = b["at"]
        if abs(ay - by) < 1e-3:
            assert abs(ax - bx) - 6.80 >= 1.19  # >= 1.20 mm X gap at 8.0 mm pitch
        if abs(ax - bx) < 1e-3:
            assert abs(ay - by) - 4.35 >= 18.60  # >= 18.65 mm inboard swing-lock Y corridor
    print(f"2x KiCad fit, EDC-343906-21-04 pads (0.1 mm stencil AR={area_ratio:.2f}), 18/18 SHA-256 checked")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--pcb", action="store_true")
    cli.add_argument("--cad", action="store_true")
    if not __debug__:
        cli.error("Assertions required. Run without -O.")
    mapping = check_tables()
    check_math()
    check_slim_wiring()
    check_interposer_fit()
    args = cli.parse_args()
    if args.pcb:
        check_board(mapping)
    if args.cad:
        check_assembly()
