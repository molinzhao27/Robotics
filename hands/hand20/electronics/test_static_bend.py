"""Static bend evidence: recomputed from the released route, and quoted correctly in the docs."""
import csv
import re
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import budget  # noqa: E402

DOCS = ("limits.md", "README.md", "qualification.md", "wiring_schedule.md", "interposer-prototype/README.md")
# A 4x fixed limit credited to OKI, in either order. The sheet has moving tests only.
CREDIT = re.compile(r"OKI(?:'s|’s)[^.|]{0,20}4\s?[×x]|4\s?[×x]`?[^.|]{0,30}(?:fixed|floor|limit)[^.|]{0,25}OKI", re.I)


def test_radii_match_the_released_route():
    pytest.importorskip("cadquery")
    np = pytest.importorskip("numpy")
    from slim.electronics import _arcs
    from slim.wiring import feeds, rod, routes, shapes
    lines = shapes.world("neutral")
    for i, digit in enumerate(feeds.PORTS, 1):
        for span, name in ((f"B{i}-S0", f"loom_j{i}"), (f"B{i}-S1", f"loom_{routes.CHAIN[digit][0].name}")):
            wires = lines[name]
            _, exported, stored = budget.SLIM_STATIC_RADII_MM[span]
            arcs = [e.radius() for w in wires for e in _arcs(w)[0].Edges() if e.geomType() == "CIRCLE"]
            assert min(arcs) == pytest.approx(exported, abs=.006), span
            assert 1 / np.linalg.norm(rod.curvature(wires), axis=2).max() == pytest.approx(stored, abs=.006), span


def test_schedule_is_generated_and_keeps_the_tightest_reading():
    text = (HERE / "fabricator_schedule.csv").read_text(encoding="utf8")
    assert text == budget.schedule()
    rows = {r["span"]: r for r in csv.DictReader(text.splitlines())}
    assert (rows["B1-S0"]["solver_Rc_mm"], rows["B1-S0"]["exported_arc_Rc_mm"],
            rows["B1-S0"]["stored_point_Rc_mm"], rows["B1-S0"]["min_Rc_mm"]) == ("3.47", "3.36", "3.47", "3.36")
    assert {s for s, r in rows.items() if "below" in r["bend_status"]} == set()
    assert all(r["bend_status"].startswith("HOLD_") for r in rows.values())


@pytest.mark.parametrize("name", DOCS)
def test_docs_give_all_three_readings_and_do_not_credit_oki(name):
    text = (HERE / name).read_text(encoding="utf8")
    assert not CREDIT.search(text)
    assert all(v in text for v in ("3.47", "3.36"))


def test_credit_check_catches_the_old_wording():
    for old in ("(above OKI's `4×` fixed floor, below igus's `7×` fixed floor)",
                "which is **below** OKI's `4×` fixed floor.", "the 4x fixed-install floor from OKI"):
        assert CREDIT.search(old), old


def test_limits_table_matches_the_formula():
    rows = re.findall(r"^\| (0\.\d{3}) \|.*?\| ((?:\*\*[\d.]+×\*\* ?/? ?){3}) \|", (HERE / "limits.md").read_text(encoding="utf8"), re.M)
    assert len(rows) == 7
    radii = (budget.SLIM_WRIST_HEADER_FAN_RADIUS_MM, budget.SLIM_WRIST_EXPORTED_RADIUS_MM, budget.SLIM_WRIST_STORED_RADIUS_MM)
    for od, cells in rows:
        want = [f"{budget.inner_bend_ratio(r, float(od)):.1f}" for r in radii]
        assert re.findall(r"[\d.]+(?=×)", cells) == want, od


def test_distinct_cut_tolerances_and_spread_four_unique_lines():
    """Stop stale regenerations or contradictory generic tolerances across wrist, CMC, and 4 finger spreads."""
    rows = {r["span"]: r for r in csv.DictReader((HERE / "fabricator_schedule.csv").read_text(encoding="utf8").splitlines())}
    for sp in ("B1-S0", "B2-S0", "B3-S0", "B4-S0", "B5-S0"):
        assert "pm0.20mm_J1_J5_only" in rows[sp]["slack_and_tolerance_note"]
        assert "pm0.5mm" not in rows[sp]["slack_and_tolerance_note"]
    assert "+0.05_to_+0.20mm_nom+0.125pm0.075_reject_lt_+0.05" in rows["B1-S3"]["slack_and_tolerance_note"]
    assert "pm0.5mm" not in rows["B1-S3"]["slack_and_tolerance_note"]
    for sp in ("B2-S2", "B3-S2", "B4-S2", "B5-S2"):
        assert "pm0.10mm_4_unique_lines_current_limits_only" in rows[sp]["slack_and_tolerance_note"]
        assert "pm0.5mm" not in rows[sp]["slack_and_tolerance_note"]
    sched_md = (HERE / "wiring_schedule.md").read_text(encoding="utf8")
    for token in ("26.86, 26.87, 26.91, 27.12", "26.67, 26.78, 26.91, 27.12", "26.56, 26.71, 26.89, 27.12",
                  "±0.10 mm", "5.74", "+0.05..+0.20 mm", "4.46", "A-A-52081-C-3"):
        assert token in sched_md, f"Missing cut/material detail in wiring_schedule.md: {token}"
