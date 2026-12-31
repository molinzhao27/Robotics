"""Portable tests on made up shapes. No cached exports needed.

The real nails are measured by `verify`. Shared unrolling and gauge code has its own tests in seam_nails.
"""
import json
from types import SimpleNamespace

import numpy as np
import pytest
import trimesh
from shapely import affinity

from qualification.pearl_nails import build, current, film, sheets, source, tools, verify
from qualification.seam_nails.test_seam_nails import cap, capsule

pytest.importorskip("manifold3d")


def sheet(height, n=31):
    """A 12 x 14 mm film patch laid over height(x, y), with the flat patch it came from."""
    x, y = np.meshgrid(np.linspace(-6, 6, n), np.linspace(0, 14, n), indexing="ij")
    i = np.arange(n * n).reshape(n, n)
    q = np.stack([i[:-1, :-1], i[1:, :-1], i[1:, 1:], i[:-1, 1:]], -1).reshape(-1, 4)
    p = np.c_[x.ravel(), y.ravel()]
    ring = np.r_[i[:, 0], i[-1, 1:], i[-2::-1, -1], i[0, -2:0:-1]]
    xyz = np.c_[p, height(*p.T)]
    f = np.r_[q[:, [0, 1, 2]], q[:, [0, 2, 3]]]
    return {"uv": p, "xyz": xyz, "faces": f, "area": np.ones(len(f)), "rim": xyz[ring], "cut": p[ring]}


def test_bending_a_film_shows_the_known_stretch():
    flat, ramp = sheet(lambda x, y: 0 * x), sheet(lambda x, y: .3 * y)
    r = film.study(flat, ramp)
    assert r["placed"]["stretch_peak_pct"] == 0
    assert r["curled"]["stretch_peak_pct"] == pytest.approx(100 * (np.sqrt(1.09) - 1), abs=.06)
    # One-way stretch e pulls with E t e^2 / 2 / (1 - nu^2) per area, times 25 mm.
    e, (E, t, nu) = np.sqrt(1.09) - 1, film.FILMS["TPU 0.10"]
    assert r["curled"]["pull_N_per_25mm"]["TPU 0.10"] == pytest.approx(25 * E * t * e**2 / 2 / (1 - nu**2), abs=.01)


def test_a_rough_bent_nail_is_refused():
    rng = np.random.default_rng(1)
    with pytest.raises(ValueError, match="not smooth"):
        film.study(sheet(lambda x, y: 0 * x), sheet(lambda x, y: rng.normal(0, .1, x.shape)))


@pytest.fixture(scope="module")
def kit():
    t = np.linspace(0, 2 * np.pi, 240, endpoint=False)
    nails = {}
    for k, d in enumerate(source.DIGITS):
        p = np.c_[8 * np.cos(t) + .5 * np.sin(2 * t), 7 * np.sin(t)] * (1 - .03 * k)
        box = [[-10, -12], [10, -12], [10, 8], [-10, 8]]
        nails[d] = {"letter": source.LETTER[d], "flat_outline_mm": p.tolist(), "flat_marks_mm": [[0, -7], [.2, 7]],
                    "flat_mm": np.ptp(p, 0).tolist(), "front_edge_to_tip_mm": .7, "skin_beside_nail_mm": [1.9, 1.9],
                    "plan": {"finger": box, "nail": p.tolist(), "marks": [[0, -7], [0, 7]]}}
    bar = [[[0, 0], [20, 0], [20, 5], [0, 5]]]
    return {"nails": nails, "section": {k: bar for k in ("skin", "form", "gauge", "nail")},
            "source": {"revision": "0" * 40, "neutral": {source.SKIN: "0" * 64}},
            "trial": {"weight_g": 250, "margin": 3., "pull_to_mm": 57., "side_range_mm": [1, 2], "front_range_mm": [.2, 1]}}


@pytest.mark.parametrize("paper", sheets.PAPER)
def test_pages_are_true_size_and_wrong_ones_are_caught(tmp_path, kit, paper):
    pytest.importorskip("pymupdf")
    drawn = sheets.pages(kit)
    sheets.pdf(tmp_path / "a.pdf", drawn, paper)
    good = verify.pages_check(tmp_path / "a.pdf", paper, kit)
    assert good["pages"] == 4 and good["worst_error_mm"] < .05 and good["margin_mm"] > 9
    assert good["bars_mm"] == pytest.approx([100, 100], abs=.06)
    assert good["tick_error_mm"] < .05 and good["pages_stamped"] == 4
    # Ticks drawn for one gauge must not pass for another.
    other = {**kit, "nails": {d: {**r, "flat_marks_mm": [[.5, -7], [.7, 7]]} for d, r in kit["nails"].items()}}
    assert verify.pages_check(tmp_path / "a.pdf", paper, other)["tick_error_mm"] > .4
    sheets.pdf(tmp_path / "b.pdf", drawn, paper, (1., .985))
    bad = verify.pages_check(tmp_path / "b.pdf", paper, kit)
    assert min(e for n, e in bad["outline_error_mm"].items() if " nail:" in n) > .15


def test_everything_printed_says_provisional_and_unpowered(kit):
    assert "PROVISIONAL" in source.STAMP and "Unpowered" in source.STAMP
    assert all(source.STAMP in sheets.svg(page) for page in sheets.pages(kit))
    assert source.STAMP in sheets.cut_svg({"index": np.array([[0, 0], [9, 0], [9, 9.]])})


def test_text_stays_inside_the_page(kit):
    from reportlab.pdfbase.pdfmetrics import stringWidth
    for page in sheets.pages(kit):
        for t, *a in page:
            if t == "text":
                x, _, size, s, bold, _, align = a
                w = stringWidth(s, "Helvetica-Bold" if bold else "Helvetica", size)
                left = x - {"l": 0, "c": w / 2, "r": w}[align]
                assert left > -.5 and left + w < sheets.W + .5, s


@pytest.fixture(scope="module")
def tip():
    return tools.Tip(tools.mesh(capsule(11.6, 25., -30.) - capsule(10.7, 24.1, -45.)))       # as wide as a Pearl finger


def test_notch_marks_sit_in_the_middle_of_each_nail_end():
    def off(change):
        worst = 0
        for start in np.linspace(0, 2 * np.pi / 180, 9):                # wherever the outline happens to begin
            a = np.linspace(0, 2 * np.pi, 180, endpoint=False) + start
            rim = np.c_[8 * np.cos(a) + .3, 8 * np.sin(a), 0 * a]
            worst = max(worst, *(abs(m[0] - .3) for m in tools.centre(change(rim))))
        return worst
    assert off(lambda r: r) > .05 and off(film.fine) < .01


@pytest.mark.parametrize("ch", "TIMRL")
def test_tools_print_and_their_letters_read(tip, ch):
    form, (block, _) = tools.form(tip, ch), tools.gauge(tip, cap(tip), ch)
    for kind, m in (("form", form), ("gauge", tools.gauge_print(block)[0])):
        r = verify.print_check(as_mesh(m))
        assert r["watertight"] and r["bodies"] == 1 and r["bed_z"] == 0, kind
        assert r["widest_strip_over_air_mm"] <= verify.BRIDGE and r["worst_layer_too_thin_mm2"] < 1, kind
    top = as_mesh(block)
    seen = [verify.v.section_area(top, top.bounds[1, 2] - .24), affinity.scale(verify.v.section_area(as_mesh(form), .24), 1, -1, origin=(0, 0))]
    assert [verify.read_letters(q) for q in seen] == [[f"P{ch}"] * 2] * 2
    assert "?" in verify.read_letters(affinity.scale(seen[1], 1, -1, origin=(0, 0)))[0]      # upside down does not read


def as_mesh(m):
    q = tools.mesh(m)
    return trimesh.Trimesh(q.vertices, q.faces)


def fake_export(folder, pose="neutral", **change):
    parts = []
    (folder / "reference").mkdir(parents=True)
    for n in source.NAMES:
        (folder / f"reference/{n}.stl").write_text(n + pose)
        parts.append({"name": n, "stl": f"reference/{n}.stl", "body": "palm",
                      "meta": {"digit": n.rsplit("_", 1)[1], "pose": pose}})
    doc = {**source.WANT, "pose": pose, "errors": [], "skeleton_sha256": "same", "parts": parts,
           "world_from_body": {"palm": np.eye(4).tolist()}, **change}
    (folder / "manifest.json").write_text(json.dumps(doc))
    return folder


def test_only_the_locked_files_pass_even_with_the_same_skeleton(tmp_path):
    a, b, lock = fake_export(tmp_path / "a"), fake_export(tmp_path / "b", "hero"), tmp_path / "lock.json"
    source.write_lock("abc", a, b, lock)
    assert source.locked_pair(a, b, lock)[2]["revision"] == "abc"
    (b / "reference/organic_nail_ring.stl").write_text("longer nail")
    assert source.changed(a, b, lock)["neutral"] == {} and set(source.changed(a, b, lock)["hero"]) == {"organic_nail_ring"}
    with pytest.raises(ValueError, match="hero organic_nail_ring"):
        source.locked_pair(a, b, lock)


@pytest.mark.parametrize("change, word", [({"pose": "hero"}, "pose"), ({"variant": "balanced"}, "variant"), ({"units": "in"}, "units"),
                                          ({"diagnostic": True}, "diagnostic"), ({"errors": ["organic: failed"]}, "errors")])
def test_the_wrong_kind_of_export_is_refused(tmp_path, change, word):
    with pytest.raises(ValueError, match=word):
        source.Export(fake_export(tmp_path / "x", **change), "neutral")


def test_a_file_that_breaks_the_exports_own_sums_is_refused(tmp_path):
    f = fake_export(tmp_path / "x")
    (f / "SHA256SUMS").write_text("".join(f"{source.sha256(f / f'reference/{n}.stl')}  reference/{n}.stl\n" for n in source.NAMES))
    source.Export(f, "neutral")
    (f / "reference/organic_nail_ring.stl").write_text("other")
    with pytest.raises(ValueError, match="SHA256SUMS"):
        source.Export(f, "neutral")


def test_the_kit_is_never_built_over_an_old_one(tmp_path, monkeypatch):
    monkeypatch.setattr(build, "locked_pair", lambda *a: (None, None, {}))
    (tmp_path / "old.stl").write_text("old")
    with pytest.raises(ValueError, match="not empty"):
        build.build("a", "b", tmp_path)


def test_current_tells_a_moved_nail_from_new_files(tmp_path, monkeypatch):
    f = tmp_path / "part.stl"
    f.write_text("x")
    (tmp_path / "manifest.json").write_text(json.dumps({"files": {"part.stl": source.sha256(f)}, "source": {"neutral": {"a": "1"}, "hero": {"a": "1"}}}))
    good = {"cut_line": .01, "nail_place": .02, "skin_inside": .0, "skin_outside": .01, "curled_pull_change_N": .02}

    def say(neutral, row):
        monkeypatch.setattr(current, "pair", lambda *a: (SimpleNamespace(hashes=neutral), SimpleNamespace(hashes={"a": "1"})))
        monkeypatch.setattr(current, "drift", lambda *a: row)
        return current.answer(tmp_path, "n", "h")[0]
    assert say({"a": "1"}, None) == "SAME FILES"
    assert say({"a": "2"}, good) == "SAME SHAPE"
    assert say({"a": "2"}, {**good, "nail_place": .06}) == "OBSOLETE"
    assert say({"a": "2"}, {**good, "skin_outside": .3}) == "OBSOLETE"
    f.write_text("edited")
    with pytest.raises(ValueError, match="changed after"):
        say({"a": "1"}, good)
