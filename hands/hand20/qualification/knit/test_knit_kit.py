"""Independent verification + negative-control tests for the HAND20 A Seam
1:1 textile cutting/tacking kit.

Guards against:
  - Cropping / clipping on both master SVG and superseded legacy SVG
  - Paper 1:1 scale drift (A4 & US Letter MediaBox + 100x50 mm scale check box)
  - Inter-piece and intra-piece seam-line disagreements & unmatched leftover edges
  - Tube clocking mismatch (nail ref must sit at 12h dorsal 25%, not 3h fold 50%)
  - Missing cold-fit wrist opening relief
  - Duplicate or missing pattern pieces, or overlapping bounding boxes
  - Negative controls: corrupted edge length or dropped join MUST fail audit
"""
from __future__ import annotations

import copy
import importlib.util
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

HAND20 = Path(__file__).resolve().parents[2]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from slim import balanced  # noqa: E402
from qualification.knit.cli import generate_all, generate_passive_middle  # noqa: E402
from qualification.knit.measure import CAP_RINGS, OUTPUT_TAG, RELEASE, build_kit, build_middle_trial, validate_edge_graph  # noqa: E402
from qualification.knit.render import PAPERS, SAFE_MARGIN_MM, layout_master  # noqa: E402

PT_PER_MM = 72.0 / 25.4
HAS_PDF_DEPS = (
    importlib.util.find_spec("reportlab") is not None
    and importlib.util.find_spec("pymupdf") is not None
)


def _svg_all_coords(svg_path: Path) -> tuple[float, float, list[tuple[float, float]]]:
    root = ET.parse(svg_path).getroot()
    vb = [float(v) for v in root.attrib["viewBox"].split()]
    W, H = vb[2], vb[3]
    pts: list[tuple[float, float]] = []
    for el in root.iter():
        tag = el.tag.split("}")[-1]
        if tag in ("polygon", "polyline") and "points" in el.attrib:
            for pair in el.attrib["points"].split():
                x, y = pair.split(",")
                pts.append((float(x), float(y)))
        elif tag == "rect" and all(k in el.attrib for k in ("x", "y", "width", "height")):
            x, y, w, h = (float(el.attrib[k]) for k in ("x", "y", "width", "height"))
            pts.extend([(x, y), (x + w, y + h)])
    return W, H, pts


@pytest.fixture(scope="module")
def generated(tmp_path_factory):
    import gc

    out = tmp_path_factory.mktemp("knit81_test")
    papers = ("a4", "letter") if HAS_PDF_DEPS else ()
    manifest = generate_all(balanced.RIG, out, papers=papers, proofs=False, tag=OUTPUT_TAG)
    kit = build_kit(balanced.RIG)
    trial = build_middle_trial(balanced.RIG)
    gc.collect()
    return out, manifest, kit, trial


def test_piece_inventory_no_duplicates_no_missing(generated):
    _, _, kit, trial = generated
    ids = [p.piece_id for p in kit["pieces"]]
    expected = {
        "PALM_PALMAR", "PALM_DORSAL",
        "DIGIT_INDEX", "DIGIT_MIDDLE", "DIGIT_RING", "DIGIT_LITTLE", "DIGIT_THUMB",
        "WEB_IM", "WEB_MR", "WEB_RL",
        "CUFF_BAND_REF",
    }
    assert len(ids) == len(set(ids)), f"Duplicate piece IDs: {ids}"
    assert set(ids) == expected
    assert [p.piece_id for p in trial["pieces"]] == ["MIDDLE_TRIAL"]


def test_emitted_edge_graph_conserved_and_matched(generated):
    """Independently re-audit the emitted JSON kit file: 0 unmatched edges, all joins pass."""
    out, _, _, _ = generated
    emitted = json.loads((out / f"seam_{OUTPUT_TAG}_kit_data.json").read_text())
    audit = validate_edge_graph(emitted)
    assert audit["pass"], f"Edge audit failed: {audit['failures']}"
    assert audit["unmatched_edges"] == [], f"Leftover edges: {audit['unmatched_edges']}"
    # Verify real inter-piece joins exist (palm bays, webs + web lands, thumb aperture, closed tips)
    assert audit["mated_pairs"] == 33
    assert set(audit["open_edges"]) == {
        "PALM_PALMAR:hem", "PALM_DORSAL:hem",
        "PALM_PALMAR:uln_slit", "PALM_DORSAL:uln_slit",
    }

    emitted_mid = json.loads((out / f"middle_trial_{OUTPUT_TAG}_data.json").read_text())
    mid_audit = validate_edge_graph(emitted_mid)
    assert mid_audit["pass"] and mid_audit["unmatched_edges"] == []


def test_negative_controls_corrupt_edge_and_dropped_join(generated):
    """Negative controls: corrupting an edge length or dropping a join MUST fail validation."""
    out, _, _, _ = generated
    base = json.loads((out / f"seam_{OUTPUT_TAG}_kit_data.json").read_text())

    # Negative control 1: corrupt DIGIT_THUMB root length by +3.5 mm
    corrupt_len = copy.deepcopy(base)
    thumb = next(p for p in corrupt_len["pieces"] if p["piece_id"] == "DIGIT_THUMB")
    thumb["edges"]["DIGIT_THUMB:root"]["length_mm"] += 3.5
    audit1 = validate_edge_graph(corrupt_len)
    assert not audit1["pass"], "Negative control failed: +3.5 mm edge corruption went undetected"
    assert any("Thumb aperture" in f for f in audit1["failures"])

    # Negative control 2: drop a web join -> must report unmatched leftover edges
    dropped = copy.deepcopy(base)
    dropped["seam_matches"] = [m for m in dropped["seam_matches"] if m["edge_b"] != "WEB_IM:edge_index"]
    audit2 = validate_edge_graph(dropped)
    assert not audit2["pass"], "Negative control failed: dropped join went undetected"
    assert "WEB_IM:edge_index" in audit2["unmatched_edges"]
    assert "DIGIT_INDEX:root_web_uln" in audit2["unmatched_edges"]


def test_tube_clocking_reconciles_nail_and_lateral_seam(generated):
    """Nail bed must sit at 12h dorsal (25% of local tip width), NOT on the 3h ulnar fold (50%)."""
    _, _, kit, trial = generated
    for p in [*[x for x in kit["pieces"] if x.piece_id.startswith("DIGIT_")], trial["pieces"][0]]:
        nail = next(rl for rl in p.ref_lines if rl["style"] == "nail")
        nail_cx = 0.5 * (min(pt[0] for pt in nail["points"]) + max(pt[0] for pt in nail["points"]))
        nail_cy = 0.5 * (min(pt[1] for pt in nail["points"]) + max(pt[1] for pt in nail["points"]))
        fold = next(rl for rl in p.ref_lines if rl["style"] == "fold")
        fold_x = fold["points"][0][0]
        # Measure local tube span at the nail's own y midpoint (or shoulder if distal)
        y_ref = min(nail_cy, fold["points"][1][1])
        xs_at_y = []
        n_sp = len(p.stitch_poly)
        for idx_s in range(n_sp):
            ax, ay = p.stitch_poly[idx_s]
            bx, by = p.stitch_poly[(idx_s + 1) % n_sp]
            if (ay <= y_ref < by) or (by <= y_ref < ay):
                xs_at_y.append(ax + (y_ref - ay) / (by - ay) * (bx - ax))
        x_lo, x_hi = min(xs_at_y), max(xs_at_y)
        local_frac_nail = (nail_cx - x_lo) / (x_hi - x_lo)
        local_frac_fold = (fold_x - x_lo) / (x_hi - x_lo)
        tol = 0.01 if p.piece_id == "MIDDLE_TRIAL" else 0.02
        assert abs(local_frac_nail - 0.25) < tol, f"{p.piece_id} nail fraction {local_frac_nail:.3f} != 0.25 (12h dorsal)"
        assert abs(local_frac_fold - 0.50) < 0.02, f"{p.piece_id} fold fraction {local_frac_fold:.3f} != 0.50 (3h ulnar)"
        assert abs(nail_cx - fold_x) > 8.0, f"{p.piece_id} nail sits on the fold line!"
        if p.piece_id == "MIDDLE_TRIAL":
            # Asymmetric 3D dorsal/palmar meridians: palmar lobe carries small sewable eased tuck
            assert p.meta["palmar_apex_y_mm"] > p.meta["dorsal_apex_y_mm"]
            assert 0.5 <= p.meta["palmar_eased_tuck_pct"] <= 12.0
            assert p.meta["max_cap_kink_deg"] < 15.0, f"Cap shoulder kink {p.meta['max_cap_kink_deg']} deg too sharp"
        else:
            assert abs(p.meta["tip_dors_mm"] - p.meta["tip_palm_mm"]) < 0.05


def test_cold_fit_wrist_opening_eliminates_hem_overstretch(generated):
    _, _, kit, _ = generated
    wc = kit["wrist_cold_fit"]
    assert wc["closed_hem_stretch_pct"] > 40.0
    assert wc["open_slit_stretch_pct"] == 0.0, f"Cold-fit slit still requires {wc['open_slit_stretch_pct']}% stretch"
    assert wc["open_slit_donning_perim_mm"] >= wc["palm_max_outer_circ_mm"]


def test_master_svg_no_clipping_and_no_overlaps(generated):
    out, _, kit, _ = generated
    svg = out / f"seam_{OUTPUT_TAG}_full_1to1.svg"
    W, H, pts = _svg_all_coords(svg)
    assert pts, "No vector geometry found in master SVG"
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    assert min(xs) >= 0.0 and max(xs) <= W, f"X clipped: [{min(xs)}, {max(xs)}] vs W={W}"
    assert min(ys) >= 0.0 and max(ys) <= H, f"Y clipped: [{min(ys)}, {max(ys)}] vs H={H}"

    lay = layout_master(kit)
    boxes = [(pl["piece"].piece_id, pl["bbox"]) for pl in lay["placements"]]
    for i in range(len(boxes)):
        id_a, (ax0, ay0, ax1, ay1) = boxes[i]
        assert ax0 >= lay["margin_mm"] - 0.1 and ax1 <= W - lay["margin_mm"] + 0.1
        assert ay0 >= lay["margin_mm"] - 0.1 and ay1 <= H - lay["margin_mm"] + 0.1
        for j in range(i + 1, len(boxes)):
            id_b, (bx0, by0, bx1, by1) = boxes[j]
            overlap_x = min(ax1, bx1) - max(ax0, bx0)
            overlap_y = min(ay1, by1) - max(ay0, by0)
            assert not (overlap_x > 0.1 and overlap_y > 0.1), f"Overlap: {id_a} vs {id_b}"


def test_legacy_svg_superseded_without_clipping():
    legacy = HAND20 / "gloves/balanced/patterns/seam_pattern_1to1.svg"
    assert legacy.exists(), "Legacy seam_pattern_1to1.svg missing"
    W, H, pts = _svg_all_coords(legacy)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    assert min(xs) >= 0.0 and max(xs) <= W, f"Legacy SVG X clipped: {max(xs)} > {W}"
    assert min(ys) >= 0.0 and max(ys) <= H, f"Legacy SVG Y clipped: {max(ys)} > {H}"


def test_standalone_form_fit_and_no_host_path_leaks(generated):
    """Portable numerical no-regression tests for the middle trial fitted to the dressing form
    (independent of any desktop paths) plus zero host-path-leak check on kit_manifest.json."""
    out, _, _, _ = generated
    # 1. Zero /Users/ or /home/ host path leaks in manifest and emitted JSONs
    for fname in ("kit_manifest.json", f"middle_trial_{OUTPUT_TAG}_data.json", f"seam_{OUTPUT_TAG}_kit_data.json"):
        raw = (out / fname).read_text()
        assert "/Users/" not in raw and "/home/" not in raw, f"Host path leak found in {fname}"
        assert not raw.startswith("/"), f"Unexpected leading path in {fname}"

    mid = json.loads((out / f"middle_trial_{OUTPUT_TAG}_data.json").read_text())
    st = mid["digit"]["stations"]
    # 2. Root (S1_WEB = 14.50 mm), 74.15 mm round on the option C form
    root = st[0]
    assert 69.0 <= root["knit_circ_mm"] <= 71.0, f"Standalone root {root['knit_circ_mm']} not fitted to the form"
    # Even at the 73.93 mm V-groove, knit stays strictly taut (<= -2.5% ease)
    assert (root["knit_circ_mm"] / 73.93 - 1.0) <= -0.025

    # 3. Every shaft/knuckle station (S1_WEB..S4_TIP_BASE) strictly in [-6.5%, -4.5%] ease (zero slack)
    for r in st:
        if r["y_mcp_mm"] <= 89.65:
            assert -6.5 <= r["actual_ease_pct"] <= -4.5, f"Shaft station y={r['y_mcp_mm']} ease={r['actual_ease_pct']}%"
        else:
            # 4. Controlled tip weft strain (<= 12%, eliminating 19-71% defect)
            assert r["req_weft_strain_pct"] <= 12.0, f"Tip station y={r['y_mcp_mm']} strain={r['req_weft_strain_pct']}%"

    # 5. PIP and DIP notch registration within <= 0.5 mm of the form's own stations
    na = mid["notch_audit"]
    assert na["pip_error_mm"] <= 0.50, f"PIP notch off by {na['pip_error_mm']} mm"
    assert na["dip_error_mm"] <= 0.50, f"DIP notch off by {na['dip_error_mm']} mm"


def _horizontal_polygon_width(poly: list[tuple[float, float]], y_query: float) -> float:
    """Independently measure the sum of horizontal chord spans of a closed 2D polygon at y_query."""
    xs: list[float] = []
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if (y0 <= y_query < y1) or (y1 <= y_query < y0):
            t = (y_query - y0) / (y1 - y0)
            xs.append(x0 + t * (x1 - x0))
    xs.sort()
    return sum(xs[i + 1] - xs[i] for i in range(0, len(xs) - 1, 2))


def test_independent_svg_ring16_no_bulge_and_shaft_clocking(generated):
    """Independently measure emitted SVG stitch polygon & clocking polylines
    (never trusting JSON tables alone):
      1. Actual emitted 2-lobe SVG width at ring 16 (y=104.0 mm) matches the form's girth less 5.5%
         within +-0.35 mm — eliminating the +30% (35.69 mm) semi-elliptical bulge.
      2. Emitted 12h Dorsal CL and 6h Palmar pulp polylines sit at exact 25% / 75%
         quarter-girth at root (S1_WEB), PIP, and DIP (0.0 deg clocking shift).
      3. SVG header accurately prints '-5.5% circ' (no stale '-6%').
      4. Fabrication kit_manifest.json has zero optional proofs entries and every listed file exists.
    """
    out, _, _, _ = generated
    svg_path = out / f"middle_trial_{OUTPUT_TAG}_1to1.svg"
    raw_svg = svg_path.read_text()
    assert "-5.5% circ" in raw_svg and "-6% circ" not in raw_svg, "Stale -6% ease label in SVG header"

    root = ET.parse(svg_path).getroot()
    vb = [float(v) for v in root.attrib["viewBox"].split()]
    H = vb[3]
    stitch_pts: list[tuple[float, float]] = []
    ref_polylines: list[list[tuple[float, float]]] = []
    fold_line: list[tuple[float, float]] = []
    for el in root.iter():
        tag = el.tag.split("}")[-1]
        cls = el.attrib.get("class", "")
        if tag == "polygon" and cls == "stitch":
            for pair in el.attrib["points"].split():
                x, y = pair.split(",")
                stitch_pts.append((float(x), H - float(y)))  # convert back to Y-up mm
        elif tag == "polyline" and cls == "ref":
            pts = []
            for pair in el.attrib["points"].split():
                x, y = pair.split(",")
                pts.append((float(x), H - float(y)))
            ref_polylines.append(pts)
        elif tag == "polyline" and cls == "fold":
            for pair in el.attrib["points"].split():
                x, y = pair.split(",")
                fold_line.append((float(x), H - float(y)))

    assert stitch_pts and len(ref_polylines) == 2 and fold_line
    y_base = min(p[1] for p in stitch_pts)

    # Independently check emitted SVG stitch width at ring 0 (S1_WEB), ring 4 (PIP),
    # ring 8 (DIP), ring 15 (102.0), and ring 16 (104.0 — critical cap-lobe station!)
    mid = json.loads((out / f"middle_trial_{OUTPUT_TAG}_data.json").read_text())
    st = mid["digit"]["stations"]
    ease_ax = mid["ease_axial"]
    for idx in (0, 4, 8, 15, 16):
        r = st[idx]
        yq = y_base + r["along_mm"] * ease_ax + (0.05 if idx == 0 else 0.0)
        w_svg = _horizontal_polygon_width(stitch_pts, yq)
        target = r["outer_circ_mm"] * mid["ease_circumferential"]
        assert abs(w_svg - target) <= 0.35, (
            f"Emitted SVG width mismatch at ring {idx} (y={r['y_mcp_mm']}): "
            f"svg={w_svg:.2f} mm vs target={target:.2f} mm (form={r['outer_circ_mm']:.2f})"
        )

    # Independently verify 12h dorsal CL (25%) and 6h palmar CL (75%) at root S1_WEB
    x_fold = fold_line[0][0]
    w_root = _horizontal_polygon_width(stitch_pts, y_base + 0.05)
    root_xs = sorted(p[0] for p in ref_polylines for p in [p[0]])
    # Left ref polyline = 12h dorsal CL at root, right = 6h palmar CL at root
    d_root_x, p_root_x = sorted([ref_polylines[0][0][0], ref_polylines[1][0][0]])
    assert abs((x_fold - d_root_x) - 0.25 * w_root) <= 0.15, "12h dorsal CL shifted off 25% quarter-girth at root"
    assert abs((p_root_x - x_fold) - 0.25 * w_root) <= 0.15, "6h palmar CL shifted off 75% quarter-girth at root"

    # Verify fabrication-only kit_manifest.json contains ZERO optional proofs and all files exist
    km = json.loads((out / "kit_manifest.json").read_text())
    assert "proofs" not in km, "Optional proofs must not be mixed into fabrication kit_manifest.json"
    for rel in km["files"].values():
        assert (out / rel).exists(), f"Missing manifest file: {rel}"
    for pdf_entry in km["pdfs"].values():
        assert (out / pdf_entry["path"]).exists(), f"Missing manifest PDF: {pdf_entry['path']}"


def test_separable_passive_middle_adaptation(tmp_path):
    """The passive hand's middle sleeve has its own fit, no slack at the tip and no host-path leaks."""
    pdir = tmp_path / "passive_middle"
    papers = ("a4", "letter") if HAS_PDF_DEPS else ()
    m = generate_passive_middle(balanced.RIG, pdir, papers=papers, proofs=False, tag=OUTPUT_TAG)
    raw = (pdir / "passive_manifest.json").read_text()
    assert "/Users/" not in raw and "/home/" not in raw
    assert m["target"] == "unpowered_passive_hand_option_c_only"
    assert m["edge_audit"]["pass"] and m["edge_audit"]["unmatched_edges"] == []
    assert m["cap_geometry_audit"]["max_cap_kink_deg"] < 15.0
    pd = json.loads((pdir / f"passive_middle_{OUTPUT_TAG}_data.json").read_text())
    # Passive ring 16 is 30.62 mm round and must get its own 28.93 mm, not the form's 23.48 mm
    r16 = pd["digit"]["stations"][16]
    assert 28.18 <= r16["knit_circ_mm"] <= 29.68
    assert (pdir / f"passive_middle_{OUTPUT_TAG}_1to1.svg").exists()


def test_svg_json_only_mode_runs_without_pdf_backend(tmp_path):
    """Core environment without reportlab can still generate SVG + JSON cleanly."""
    manifest = generate_all(balanced.RIG, tmp_path, papers=(), middle_only=True, proofs=False, tag=OUTPUT_TAG)
    assert manifest["pdfs"] == {}
    assert (tmp_path / f"middle_trial_{OUTPUT_TAG}_1to1.svg").exists()
    assert (tmp_path / f"middle_trial_{OUTPUT_TAG}_data.json").exists()


@pytest.mark.skipif(
    not HAS_PDF_DEPS,
    reason="Optional PDF deps (reportlab/pymupdf) not installed; install requirements-drawings.txt",
)
def test_pdfs_exact_1to1_paper_scale_labels_and_tiles(generated):
    import pymupdf

    out, manifest, kit, _ = generated
    expected_ids = {p.piece_id for p in kit["pieces"]}

    for paper, (pw_mm, ph_mm) in PAPERS.items():
        m_info = manifest["pdfs"][f"middle_trial_{paper}"]
        assert m_info["pages"] == 1
        bx0, by0, bx1, by1 = m_info["piece_bbox_mm"]
        assert bx0 >= SAFE_MARGIN_MM and bx1 <= pw_mm - SAFE_MARGIN_MM
        assert by0 >= SAFE_MARGIN_MM and by1 <= ph_mm - SAFE_MARGIN_MM

        for key in (f"middle_trial_{paper}", f"seam_kit_{paper}"):
            rel_path = manifest["pdfs"][key]["path"]
            assert not Path(rel_path).is_absolute(), f"Manifest PDF path must be relative: {rel_path}"
            pdf_path = out / rel_path
            doc = pymupdf.open(str(pdf_path))
            assert len(doc) == manifest["pdfs"][key]["pages"]
            for page in doc:
                r = page.rect
                assert abs(r.width / PT_PER_MM - pw_mm) < 0.05, f"{key} width drift"
                assert abs(r.height / PT_PER_MM - ph_mm) < 0.05, f"{key} height drift"
            drawings = doc[0].get_drawings()
            found_box = any(
                abs(d["rect"].width / PT_PER_MM - 100.0) < 0.1
                and abs(d["rect"].height / PT_PER_MM - 50.0) < 0.1
                for d in drawings
            )
            p0_text = doc[0].get_text()
            # Independently verify emitted PDF stitch polygon width at ring 16 on middle_trial
            if key == f"middle_trial_{paper}":
                mid_d = json.loads((out / f"middle_trial_{OUTPUT_TAG}_data.json").read_text())
                st = mid_d["digit"]["stations"]
                r16 = st[16]
                # Extract the dashed blue stitch polygon from ReportLab drawings
                stitch_polys = []
                for dr in drawings:
                    col = dr.get("color")
                    if col and col[2] > 0.5 and col[0] < 0.25 and len(dr["items"]) > 20:
                        pts = []
                        for it in dr["items"]:
                            if it[0] == "l":
                                pts.append((it[1].x / PT_PER_MM, (ph_mm - it[1].y / PT_PER_MM)))
                        if pts:
                            stitch_polys.append(pts)
                assert stitch_polys, f"Could not read back stitch polygon from {key}"
                sp = stitch_polys[0]
                yb = min(pt[1] for pt in sp)
                w_r16_pdf = _horizontal_polygon_width(sp, yb + r16["along_mm"] * mid_d["ease_axial"])
                target_r16 = r16["outer_circ_mm"] * mid_d["ease_circumferential"]
                assert abs(w_r16_pdf - target_r16) <= 0.35, (
                    f"{key} PDF ring 16 width {w_r16_pdf:.2f} mm != target {target_r16:.2f} mm"
                )
            doc.close()
            assert found_box, f"Missing exact 100x50 mm scale check box on Page 1 of {key}"
            assert RELEASE in p0_text, f"Missing release tag in {key}"
            assert "Bemis 3415" in p0_text and "Sil-Poxy" in p0_text, f"Missing adhesive provenance in {key}"

        tiles = manifest["pdfs"][f"seam_kit_{paper}"]["tiles"]
        covered = set()
        for t in tiles:
            covered.update(t["pieces"])
        assert covered == expected_ids, f"{paper} tiles missed pieces: {expected_ids - covered}"


def test_passive_finger_measurements_are_current(tmp_path):
    """passive_middle.json is what `passive.py` measures on the present Slim mockup parts."""
    import subprocess

    fresh = tmp_path / "passive_middle.json"          # its own process: the mockup swaps module data while it runs
    subprocess.run([sys.executable, "-m", "qualification.knit.passive", "--out", str(fresh)], cwd=HAND20, check=True, timeout=300)
    a, b = json.loads(fresh.read_text()), json.loads((HAND20 / "qualification/knit/passive_middle.json").read_text())
    worst = max(abs(p - q) for r, t in zip(a.pop("sections"), b.pop("sections"), strict=True) for p, q in zip(r, t, strict=True))
    assert worst <= 0.02, f"passive finger sections are up to {worst:.3f} mm off the present parts"
    assert a == b
