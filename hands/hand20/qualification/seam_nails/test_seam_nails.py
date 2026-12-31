"""Portable tests on made up shapes with known answers. No cached exports needed.

The real nails are measured by `verify`, which needs the locked neutral export.
"""
import numpy as np
import pytest
import trimesh
from scipy.spatial import Delaunay
from shapely.geometry import Polygon, box

from qualification.seam_nails import build, plates, poses, sheets, source, tools, transfer, verify
from qualification.seam_nails.flatten import cut_line, flat_nail, unroll

md = pytest.importorskip("manifold3d")


def dome(height, r=6., step=.4):
    t = np.linspace(0, 2 * np.pi, 120, endpoint=False)
    g = np.stack(np.meshgrid(*[np.arange(-r, r, step)] * 2), -1).reshape(-1, 2)
    q = np.r_[np.c_[r * np.cos(t), r * np.sin(t)], g[np.hypot(*g.T) < r - .2]]
    f = Delaunay(q).simplices
    a, b = q[f[:, 1]] - q[f[:, 0]], q[f[:, 2]] - q[f[:, 0]]
    back = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0] < 0
    f[back] = f[back][:, ::-1]
    return np.c_[q, height(q)], f


def test_a_roll_opens_flat_without_stretch():
    uv, s, _ = unroll(*dome(lambda q: np.sqrt(81 - q[:, 0]**2)))
    assert abs(s - 1).max() < 5e-4
    assert np.ptp(uv[:, 0]) == pytest.approx(2 * 9 * np.arcsin(6 / 9), abs=.02)
    assert np.ptp(uv[:, 1]) == pytest.approx(12, abs=.02)


def test_ball_matches_the_textbook_stretch():
    # Thin film pressed on a shallow ball, no sideways coupling: centre a^2/16R^2, rim a^2/8R^2.
    _, s, _ = unroll(*dome(lambda q: np.sqrt(400 - (q**2).sum(1))))
    a = 20 * np.arcsin(6 / 20)
    assert s[:, 0].max() - 1 == pytest.approx(a**2 / 16 / 400, rel=.06)
    assert 1 - s[:, 1].min() == pytest.approx(a**2 / 8 / 400, rel=.06)


def egg(t, n=200):
    return np.c_[8 * np.cos(t), 7 * np.sin(t) + .6 * np.sin(t)**2]


def test_cut_line_drops_ripple_but_not_shape():
    t = np.linspace(0, 2 * np.pi, 200, endpoint=False)
    clean = egg(t)
    rough = clean * (1 + .006 * np.cos(23 * t))[:, None]
    q, shift = cut_line(rough)
    assert verify.dent(rough) < -.2 < verify.dent(q)
    assert shift < .12
    p = clean - .5 * (clean.min(0) + clean.max(0))
    assert Polygon(q).hausdorff_distance(Polygon(p)) < .1


@pytest.fixture(scope="module")
def flats():
    t = np.linspace(0, 2 * np.pi, 240, endpoint=False)
    return {d: egg(t) * (1 - .03 * k) for k, d in enumerate(source.DIGITS)}


@pytest.mark.parametrize("paper", sheets.PAPER)
def test_pages_are_true_size_and_a_shrunk_page_is_caught(tmp_path, flats, paper):
    pytest.importorskip("reportlab")
    pytest.importorskip("pymupdf")
    sheets.pdf(tmp_path / "a.pdf", flats, ["x"], paper)
    sheets.pdf(tmp_path / "b.pdf", flats, ["x"], paper, scale=.97)
    good, bad = (verify.page_check(tmp_path / f, paper, flats) for f in ("a.pdf", "b.pdf"))
    assert good["worst_error_mm"] < .1 and good["margin_mm"] > 5
    assert bad["worst_error_mm"] > .2


@pytest.mark.parametrize("paper", sheets.PAPER)
def test_page_check_measures_place_and_ticks(tmp_path, flats, paper):
    pytest.importorskip("reportlab")
    pytest.importorskip("pymupdf")
    marks = {d: np.array([[.4, -7.], [-.3, 7.]]) for d in source.DIGITS}
    sheets.pdf(tmp_path / "a.pdf", flats, ["x"], paper, marks=marks)
    good = verify.page_check(tmp_path / "a.pdf", paper, flats, marks)
    assert good["worst_place_error_mm"] < .1 and good["worst_tick_error_mm"] < .1 and good["nails_measured"] == 10
    # Ticks drawn for one gauge must not pass for another, and a page moved on the paper must not pass at all.
    assert verify.page_check(tmp_path / "a.pdf", paper, flats, {d: -m for d, m in marks.items()})["worst_tick_error_mm"] > .5
    was = sheets.W
    try:
        sheets.W = was - 1            # drawn half a mm to the side of where the checker looks
        sheets.pdf(tmp_path / "b.pdf", flats, ["x"], paper, marks=marks)
    finally:
        sheets.W = was
    assert verify.page_check(tmp_path / "b.pdf", paper, flats, marks)["worst_place_error_mm"] > .3


def test_every_page_says_provisional_and_unpowered(tmp_path, flats):
    pymupdf = pytest.importorskip("pymupdf")
    pytest.importorskip("reportlab")
    said = [sheets.svg(flats, ["x"]), sheets.cut_svg(flats)]
    for paper in sheets.PAPER:
        sheets.pdf(tmp_path / f"{paper}.pdf", flats, ["x"], paper)
        said.append(pymupdf.open(tmp_path / f"{paper}.pdf")[0].get_text())
    assert all(source.PROVISIONAL in t and source.UNPOWERED in t for t in said)


def test_svg_is_in_mm_and_not_mirrored(flats):
    import re
    s = sheets.cut_svg(flats)
    w, vb = re.search(r'width="([\d.]+)mm".*viewBox="0 0 ([\d.]+)', s).groups()
    assert w == vb and s.count("<path") == 5 and s.count(" Z") == 5
    lop = {d: np.array([[0, 0], [10, 0], [10, 4], [0, 12.]]) for d in source.DIGITS}    # tall on the left
    p = sheets.layout(lop)[0][1]
    assert p[p[:, 1].argmin(), 0] == p[:, 0].min()


def capsule(r, tip, rear):
    ball = md.Manifold.sphere(1, 96).scale([r, r * 1.2, r * .8]).translate([0, tip - r * 1.2, 0])
    return (ball + ball.translate([0, rear - tip, 0])).hull()


@pytest.fixture(scope="module")
def tip():
    knit = capsule(9., 24., -30.) - capsule(8.4, 23.4, -45.)
    return tools.Tip(tools.mesh(knit))


def cap(tip):
    """A nail outline lying on the made up fingertip."""
    t = np.linspace(0, 2 * np.pi, 120, endpoint=False)
    xy = np.c_[6.5 * np.cos(t), 15 + 6.5 * np.sin(t)]
    m = tools.mesh(tip.outside)
    z = [m.ray.intersects_location([[x, y, 30.]], [[0, 0, -1.]])[0][:, 2].max() for x, y in xy]
    return np.c_[xy, z]


def test_form_fills_the_glove_and_prints(tip):
    f = tools.form(tip, "R")
    r = verify.print_check(verify.trimesh.Trimesh(*_vf(f)))
    assert r["watertight"] and r["bodies"] == 1 and r["bed_z"] == 0
    assert r["worst_layer_in_air_mm2"] < 8
    back = f.transform(tools.FORM_BACK[:3])
    assert (back ^ tip.knit).volume() < .05
    assert back.volume() < tip.inside.volume()


def _vf(m):
    q = tools.mesh(m)
    return q.vertices, q.faces


def test_gauge_clears_lifts_and_goes_back_on_the_finger(tip):
    rim = cap(tip)
    g, _ = tools.gauge(tip, rim, "M")
    assert g.min_gap(tip.outside, 1.) == pytest.approx(tools.GAP, abs=.05)
    assert not any(verify.hits(verify.moved(g, z=z), tip.outside) for z in np.arange(0, 9, .5))
    assert verify.hits(verify.moved(g, x=1.), tip.outside)
    p, back = tools.gauge_print(g)
    assert np.linalg.det(back[:3, :3]) == pytest.approx(1)              # turned over, never mirrored
    assert (p.transform(back[:3]) - g).volume() < .01
    hole = tools.prism(Polygon(rim[:, :2]), 0, 40)
    assert (g ^ hole).volume() < 1e-6                                    # nothing covers the nail


def test_checker_sees_thin_walls_and_shelves():
    ok = tools.prism(box(0, 0, 10, 10), 0, 4)
    thin = ok + tools.prism(box(10, 4, 20, 4.25), 0, 4)
    shelf = ok + tools.prism(box(0, 0, 20, 10), 3, 4)
    a, b, c = (verify.print_check(tools.mesh(m)) for m in (ok, thin, shelf))
    assert a["worst_layer_too_thin_mm2"] < .2 and a["worst_layer_in_air_mm2"] == 0
    assert b["worst_layer_too_thin_mm2"] > 1
    assert c["worst_layer_in_air_mm2"] > 10


def test_only_the_locked_files_are_accepted(tmp_path):
    import json
    (tmp_path / "manifest.json").write_text(json.dumps({"parts": [{"name": "balanced_glove", "stl": "g.stl"}]}))
    (tmp_path / "g.stl").write_bytes(b"something else")
    with pytest.raises(ValueError, match="not the locked"):
        source.Export(tmp_path)


def test_a_changed_export_is_named(tmp_path):
    import json
    names = ["balanced_glove", *(f"balanced_{d}_nail" for d in source.DIGITS)]
    doc = {"pose": "neutral", "parts": [{"name": n, "stl": f"{n}.stl"} for n in names]}
    (tmp_path / "manifest.json").write_text(json.dumps(doc))
    for n in names:
        (tmp_path / f"{n}.stl").write_bytes(b"later glove")
    assert set(source.changed(tmp_path)) == set(names)
    (tmp_path / "manifest.json").write_text(json.dumps(doc | {"pose": "hero"}))
    with pytest.raises(ValueError, match="neutral"):
        source.changed(tmp_path)


def test_ticks_meet_the_notches_on_a_lopsided_nail():
    t = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    rim = np.c_[egg(t) + [1.2, 3.], np.zeros(400)] * [1, 1, 1] + np.c_[.05 * egg(t)[:, 1], np.zeros((400, 2))]
    cut, _ = cut_line(rim[:, :2])
    got = build.flat_marks({"rim": rim, "flat": rim[:, :2]}, cut)
    want = np.array(tools.centre(rim))[:, :2] - (.5 * (rim.min(0) + rim.max(0)))[:2]
    assert np.allclose(got, want, atol=.05)


def test_flat_nail_from_a_closed_film():
    # A .12 mm film rolled round a 9 mm finger opens to its arc length.
    a = np.linspace(-.9, .9, 41)
    y = np.linspace(0, 14, 29)
    A, Y = np.meshgrid(a, y, indexing="ij")
    grid = lambda r: np.stack([r * np.sin(A), Y, r * np.cos(A)], -1).reshape(-1, 3)
    i = np.arange(41 * 29).reshape(41, 29)
    q = np.stack([i[:-1, :-1], i[1:, :-1], i[1:, 1:], i[:-1, 1:]], -1).reshape(-1, 4)
    top = np.r_[q[:, [0, 1, 2]], q[:, [0, 2, 3]]]
    edge = np.r_[i[:, 0], i[-1, 1:], i[-2::-1, -1], i[0, -2:0:-1]]
    nxt, n = np.roll(edge, -1), i.size
    wall = np.r_[np.c_[nxt, edge, edge + n], np.c_[nxt, edge + n, nxt + n]]
    m = trimesh.Trimesh(np.r_[grid(9.12), grid(9.)], np.r_[top, top[:, ::-1] + n, wall], process=False)
    m.fix_normals()
    assert m.is_watertight and m.volume > 0
    r = flat_nail(m)
    assert np.ptp(r["flat"][:, 0]) == pytest.approx(1.8 * 9, abs=.05)
    assert np.ptp(r["flat"][:, 1]) == pytest.approx(14, abs=.05)
    assert r["stretch_max"] < .002


def fake_export(folder, pose, glove=b"glove", **extra):
    import hashlib
    import json
    folder.mkdir()
    parts = []
    for n in source.LOCKED:
        data = glove if n == "balanced_glove" else n.encode()
        (folder / f"{n}.stl").write_bytes(data)
        parts.append({"name": n, "stl": f"{n}.stl", "stl_sha256": hashlib.sha256(data).hexdigest()})
    doc = {"pose": pose, "variant": "balanced", "diagnostic": False, "skeleton_sha256": "s", "parts": parts} | extra
    (folder / "manifest.json").write_text(json.dumps(doc))
    return folder


def test_the_lock_moves_to_a_new_pair_and_only_a_matching_pair(tmp_path):
    text = source.Path(source.__file__).read_text()
    a, b = fake_export(tmp_path / "n", "neutral"), fake_export(tmp_path / "h", "hero")
    new = {}
    moved = source.relocked(text, a, b, "next")
    exec(compile(moved, "source", "exec"), {"__name__": "relocked", "__file__": "x"}, new)
    assert new["REVISION"] == "next" and new["GLOVE_SHA"] == source.sha256(a / "balanced_glove.stl")
    assert set(new["NAIL_SHA"]) == set(source.DIGITS) and new["MANIFEST_SHA"]["hero"] == source.sha256(b / "manifest.json")
    assert source.relocked(moved, a, b, "next") == moved                 # and again, without piling up
    for bad in (fake_export(tmp_path / "d", "hero", diagnostic=True), fake_export(tmp_path / "s", "hero", skeleton_sha256="other"), a):
        with pytest.raises(ValueError):
            source.relocked(text, a, bad, "next")
    (b / "balanced_ring_nail.stl").write_bytes(b"swapped")
    with pytest.raises(ValueError, match="not the locked"):
        source.relocked(text, a, b, "next")


def test_a_hero_export_of_another_glove_is_refused(tmp_path):
    with pytest.raises(ValueError, match="hero export is not the locked"):
        source.Export(fake_export(tmp_path / "h", "hero"))


@pytest.fixture()
def blocks(tmp_path):
    for k, n in enumerate(plates.names("all_ten")):
        tools.mesh(tools.prism(box(-10 - k, -9, 10, 9), 0, 5 + k)).export(tmp_path / f"{n}.stl")
    return tmp_path


@pytest.mark.parametrize("plate", plates.PLATES)
def test_3mf_holds_the_same_shapes_at_true_size(blocks, plate):
    f = blocks / "a.3mf"
    plates.write(f, blocks, plate)
    first = f.read_bytes()
    assert plates.check(f, blocks, plate)["ok"]
    plates.write(f, blocks, plate)
    assert f.read_bytes() == first
    for kw in ({"unit": "inch"}, {"scale": .97}):
        plates.write(f, blocks, plate, **kw)
        assert not plates.check(f, blocks, plate)["ok"]
    assert not plates.check(f, blocks, "middle_trial" if plate != "middle_trial" else "all_ten")["ok"]


def test_cut_file_comes_back_true_size_and_the_right_way_round(tmp_path, flats):
    lop = {d: p + np.c_[.05 * p[:, 1]**2, np.zeros(len(p))] for d, p in flats.items()}
    f = tmp_path / "cut.svg"
    f.write_text(sheets.cut_svg(lop))
    back = poses.cut_file(f)
    for d, p in lop.items():
        assert poses.edge_error(back[d], p) < .001
        assert poses.edge_error(back[d] * [-1, 1], p) > poses.EDGE
        assert poses.edge_error(back[d] * .97, p) > poses.EDGE


def test_pull_out_sees_a_narrow_place(tip):
    f = tools.form(tip, "M").transform(tools.FORM_BACK[:3])
    even = capsule(9., 24., -60.) - capsule(8.4, 23.4, -75.)
    waist = tools.mesh(even + (tools.prism(box(-9, -30, 9, -26), -7, 7) - tools.prism(box(-7, -31, 7, -25), -5, 5)))
    assert poses.pull_out(f, tools.mesh(even))["knit_must_stretch_pct"] < 1
    q = poses.pull_out(f, waist)
    assert q["knit_must_stretch_pct"] > 5 and -30.5 < q["at_mm_from_last_joint"] < -25.5


def test_a_window_in_a_layer_is_never_filled():
    # A corner a hair above the cut makes trimesh join the lines wrongly in some meshes.
    block = tools.prism(box(-10, -10, 10, 10), 0, 6) - tools.prism(box(-5, -5, 5, 5), -1, 7)
    m = tools.mesh(block)
    m.merge_vertices()
    assert verify.section_area(m, 3.).area == pytest.approx(300, abs=.01)
    assert verify.section_area(m, 9.).area == 0


def test_the_package_refuses_private_paths_and_a_used_folder(tmp_path):
    pytest.importorskip("reportlab")
    pytest.importorskip("pymupdf")
    (tmp_path / "a.md").write_text("fine: hands/hand20")
    transfer.seal(tmp_path)
    assert "a.md" in (tmp_path / "SHA256SUMS").read_text()
    from reportlab.pdfgen import canvas
    c = canvas.Canvas(str(tmp_path / "p.pdf"))
    c.drawString(9, 9, "/ho" + "me/someone/x")
    c.save()
    assert transfer.leaks(tmp_path) == ["p.pdf"]
    (tmp_path / "p.pdf").unlink()
    (tmp_path / "b.json").write_text('"/Us' + 'ers/someone/x"')
    with pytest.raises(ValueError, match="b.json"):
        transfer.seal(tmp_path)
    with pytest.raises(ValueError, match="empty"):
        transfer.make("x", "y", tmp_path)
