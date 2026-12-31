"""Check the written pin 1 side and wiring order against the routed copper.

Text and KiCad files only, no CAD. The board drawing has Y down and the hand has
Y toward the fingers, so a side copied from one to the other comes out reversed.
"""
import math
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
P0 = ROOT / "electronics/interposer-prototype/interposer/interposer.kicad_pcb"
WRIST, DIGIT = [f"J{i}" for i in range(1, 6)], [f"J{i}" for i in range(6, 11)]
DOCS = ("verification/assembly/SEQUENCE.md", "verification/assembly/README.md",
        "qualification/loom_fit/README.md", "slim/docs/wiring.md",
        "electronics/interposer-prototype/README.md")
SIDES = re.compile(r"[Ss]een from the back of the hand with the fingers up, pin 1 is on the (left|right)"
                   r" at `J1\.\.J5` and on the (left|right) at `J6\.\.J10`")
TOKEN = re.compile(r'"((?:[^"\\]|\\.)*)"|([()])|([^\s()"]+)')


def tree(text):
    stack = [[]]
    for quoted, paren, atom in TOKEN.findall(text):
        if paren == "(":
            stack.append([])
        elif paren:
            node = stack.pop()
            stack[-1].append(node)
        else:
            stack[-1].append(atom or quoted)
    return stack[0][0]


def kids(node, key):
    return [n for n in node if isinstance(n, list) and n and n[0] == key]


def ports():
    """ref -> {pad: (x, y)} seen from the back of the hand, +X little side, +Y fingers."""
    root, out = tree(P0.read_text(encoding="utf8")), {}
    for part in kids(root, "footprint"):
        ref = next(p[2] for p in kids(part, "property") if p[1] == "Reference")
        if not ref.startswith("J"):
            continue
        assert kids(part, "layer")[0][1] == "F.Cu", "components face the back of the hand"
        x, y, turn = (*map(float, kids(part, "at")[0][1:]), 0.)[:3]
        c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
        out[ref] = {}
        for pad in kids(part, "pad"):
            u, v = map(float, kids(pad, "at")[0][1:3])
            out[ref][pad[1]] = (x + c*u + s*v - 100, 100 - (y - s*u + c*v))
    marks = [(t[1], float(kids(t, "at")[0][1]) - 100, 100 - float(kids(t, "at")[0][2]))
             for t in kids(root, "gr_text") if kids(t, "layer")[0][1] == "F.SilkS"]
    return out, marks


def side(pads):
    return "left" if pads["1"][0] < pads["4"][0] else "right"


def copper_sides():
    pads, _ = ports()
    found = [{side(pads[r]) for r in row} for row in (WRIST, DIGIT)]
    assert all(len(s) == 1 for s in found)
    return tuple(s.pop() for s in found)


def test_copper_silk_and_cable_direction_agree():
    pads, marks = ports()
    assert sorted(pads) == sorted(WRIST + DIGIT)
    for ref, p in pads.items():
        # Hold-down pads are on the cable side (Hirose DF57 catalogue 2018.6, pages 4 and 8).
        cable = p["MP1"][1] - p["1"][1]
        assert (cable < 0) == (ref in WRIST), ref
        # Cable toward the viewer puts pin 1 on the left, as in the Hirose top view.
        assert (p["4"][0] - p["1"][0]) * -cable > 0, ref
        near = min((m for m in marks if m[0] in "SR12"), key=lambda m: math.dist(m[1:], p["1"]))
        assert near[0] == "S", ref


@pytest.mark.parametrize("name", DOCS)
def test_written_pin_1_side_matches_copper(name):
    text = (ROOT / name).read_text(encoding="utf8")
    assert SIDES.findall(text) == [copper_sides()]
    assert not re.search(r"pin.?1 (is )?(on )?(the )?left when cable exits `?\+Y|cable exiting `\+Y`, pin.?1 on left", text, re.I)


def test_reversed_side_is_caught():
    good = (ROOT / DOCS[0]).read_text(encoding="utf8")
    swap = {"left": "right", "right": "left"}
    bad = SIDES.sub(lambda m: re.sub("left|right", lambda s: swap[s[0]], m[0]), good)
    assert bad != good and SIDES.findall(bad) != [copper_sides()]


def test_wrist_lashing_is_open_and_closed_last():
    text = (ROOT / DOCS[0]).read_text(encoding="utf8")
    steps = re.findall(r"^\| \*\*([A-Z]\d\w*(?:–[A-Z]?\d)?)\*\* \|", text, re.M)
    # Option C order: wrist feeds -> board bolted -> finger plugs -> center-out D7 (unfastened relief) -> ordered D1-D2 -> wrist lashing last
    order = [steps.index(s) for s in ("D6", "C1–C2", "D5", "D7", "D1–D2", "D8")]
    assert order == sorted(order)
    assert "closed loop" not in text.lower()
    for heading in ("### Board-Only Replacement", "### Wrist-Feed Replacement"):
        body = text.split(heading)[1].split("\n###")[0].split("\n---")[0].lower()
        assert 0 <= body.index("open") < body.index("lashing") < body.index("unmate"), heading


def test_plate_e4_guard_rules_and_no_stale_adhesive_selection():
    seq = (ROOT / DOCS[0]).read_text(encoding="utf8")
    readme = (ROOT / "verification/assembly/README.md").read_text(encoding="utf8")
    for txt in (seq, readme):
        low = txt.lower()
        # Negative checks: never reintroduce unqualified adhesive selection, warmed removal, or superseded strip figures
        assert "3m 9731" not in low
        assert "warm gently" not in low
        assert "19 mm²" not in low and "19mm²" not in low
        assert "8.60×1.05" not in low and "8.60x1.05" not in low
        assert "9.4 × 1.35" not in low and "6.6 × 1.0" not in low
    assert "| **E4** |" in seq
    assert "no adhesive is selected yet" in seq.lower()
    assert "no thermal or chemical removal process is prescribed" in seq.lower()
    assert "8.60 × 0.85 mm" in seq and "5.20 × 0.55 mm" in seq
    assert "Y 14.35–20.55" in seq
    assert "localized center strip only" in seq.lower()
    assert "non-interchangeable" in seq.lower()
    assert "never lever on a motor can" in seq.lower()
    assert "worn-thread" in seq.lower()
    assert "d59344816130" in readme
    assert "99e8b6317ed2" in readme
    assert "non-interchangeable" in readme.lower()


def test_s1_service_drilldown_docs_consistent_and_witness_scoped():
    seq = (ROOT / DOCS[0]).read_text(encoding="utf8")
    readme = (ROOT / "verification/assembly/README.md").read_text(encoding="utf8")
    for label, txt in (("SEQUENCE.md", seq), ("README.md", readme)):
        low = txt.lower()
        # No private host/cache paths
        assert "/Users/" not in txt and "/.cache/" not in txt, label
        # Stale pre-e3a290b25c S1 24-blocked counts must not remain in current guidance
        assert "block **24 screws**" not in low, label
        assert "the `24` blocked `s1` screws" not in low, label
        assert "| **s1** screws on a removed digit (looms fitted) | 164 ok" not in low, label
        assert "24+8 blocked" not in low, label
        # Witness-scoped Option C post-brace S1/S2/D6/guard facts + regeneration requirement + OEM tap hold + tip/shaft gate
        assert "ca8c55875a" in txt, label
        assert "d2f6a8df" in txt, label
        assert "416" in txt and "S8p" in txt, label
        assert "regenerate" in low, label
        assert "18" in txt and "10" in txt and "8" in txt, label
        assert "servicing-only" in low, label
        assert "0` initial-assembly" in low or "0` true initial-assembly" in low or "0 / 206` blocked" in low, label
        assert "tap_*" in txt, label
        assert "oem" in low and "hold" in low, label
        assert "2.84–2.85" in txt and "2.50" in txt, label
        # Option C J9 Plate clearance (1.13 seated / 0.30 slide) and center-out J8->J7->J9->J6->J10
        assert "1.13" in txt and "0.30" in txt, label
        assert "j8" in low and "j10" in low, label

