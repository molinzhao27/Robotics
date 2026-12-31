"""Packing, instancing and release gates. Run: python -m pytest viewer -q"""
import hashlib
import importlib.util
import json
import os
import re
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import mesh  # noqa: E402


def load(name, path):
    """A script under a name of its own. delivery/ and contour/viewer/ have a build.py too."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


build = load("hand20_viewer_build", HERE / "build.py")


def box(size=(10., 20., 30.)):
    v = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)]) * size
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return v[np.array([t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))])]


def unpack(data, info):
    """The decoder in src/mesh.js, in NumPy."""
    raw, v, n = np.frombuffer(data, np.uint8).astype(np.int64), info["v"], info["i"]
    zig = lambda z: np.where(z & 1, -(z >> 1) - 1, z >> 1)  # noqa: E731
    p = [np.cumsum(zig(raw[k * v:(k + 1) * v] | raw[(k + 3) * v:(k + 4) * v] << 8)) & 65535 for k in range(3)]
    at, codes, index, following = 8 * v, 0, [], 0
    codes = sum(raw[at + k * n:at + (k + 1) * n] << 8 * k for k in range(4))
    for code in codes:
        index.append(following - code)
        following += code == 0
    return np.array(info["lo"]) + np.stack(p, 1) * info["step"], np.array(index).reshape(-1, 3)


def turned(soup, angle=.7, move=(3, -4, 5)):
    c, s = np.cos(angle), np.sin(angle)
    return soup @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + move


def test_mesh_survives_packing():
    soup = box()
    points, faces = unpack(*mesh.pack(soup, 1000, 32))
    e = points[faces]
    volume = np.einsum("ij,ij->i", e[:, 0], np.cross(e[:, 1], e[:, 2])).sum() / 6
    assert len(points) == 24  # hard edges stay hard
    assert abs(abs(volume) - 6000) < 1


def test_identical_parts_share_a_mesh_and_mirrors_do_not():
    library, soup = mesh.Library(), box() * [1, 1, 1] + [1, 2, 3]
    soup[0, 0] += .5  # no symmetry to hide behind
    first, _ = library.add(soup, np.eye(4))
    again, t = library.add(turned(soup), np.eye(4))
    assert first == again
    assert np.allclose(soup.reshape(-1, 3) @ t[:3, :3].T + t[:3, 3], turned(soup).reshape(-1, 3), atol=1e-6)
    assert library.add(soup * [-1, 1, 1], np.eye(4))[0] != first


def write_export(root, name, **changes):
    from handcad import skeleton as sk
    folder = root / name
    (folder / "stl").mkdir(parents=True)
    soup = box()
    row = np.zeros(len(soup), [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    row["v"] = soup
    raw = bytes(80) + len(soup).to_bytes(4, "little") + row.tobytes()
    (folder / "stl/a.stl").write_bytes(raw)
    part = dict(name="a", link="palm", group="palm", material="PA12", process="print", color="#23282B", meta={},
                quantity=1, sku=None, stl="stl/a.stl", stl_sha256=hashlib.sha256(raw).hexdigest(),
                body_from_stl=np.eye(4).tolist(), world_from_stl=np.eye(4).tolist(),
                bounds_mm=[[0, 0, 0], [10, 20, 30]], pose_mode="rigid")
    manifest = dict(schema="hand20.export.v1", units="mm", variant="mechanism", module="all", modules=["all"], pose="neutral",
                    diagnostic=False, errors=[], parts=[part], joint_degrees=sk.pose(),
                    skeleton_sha256=hashlib.sha256(json.dumps(sk.CONFIG, sort_keys=True).encode()).hexdigest(),
                    world_from_body={k: t.tolist() for k, t in sk.frames().items()}) | changes
    (folder / "manifest.json").write_text(json.dumps(manifest))
    return manifest


BUDGET = dict(mechanism=1000, cover=1000)


def test_release_refuses_gaps_and_draft_reports_them(tmp_path):
    write_export(tmp_path / "in", "mechanism")
    with pytest.raises(build.Rejected, match="not exported yet"):
        build.build(tmp_path / "in", tmp_path / "a.html", HERE.parent, False, BUDGET)
    assert not (tmp_path / "a.html").exists()
    result = build.build(tmp_path / "in", tmp_path / "a.html", HERE.parent, True, BUDGET)
    assert any("20 drives" in p for p in result["problems"])
    page = (tmp_path / "a.html").read_text()
    assert '"draft":true' in page and "http-equiv" not in page and "MIT" in page and "SIL OPEN FONT" in page


def test_release_refuses_diagnostics(tmp_path):
    write_export(tmp_path, "mechanism", diagnostic=True)
    with pytest.raises(build.Rejected, match="diagnostic"):
        build.load_exports(tmp_path, build.Report(False))


def test_changed_stl_is_rejected_even_in_a_draft(tmp_path):
    write_export(tmp_path / "in", "mechanism")
    path = tmp_path / "in/mechanism/stl/a.stl"
    path.write_bytes(path.read_bytes()[:-3] + b"\1\0\0")
    with pytest.raises(build.Rejected, match="hash"):
        build.build(tmp_path / "in", tmp_path / "a.html", HERE.parent, True, BUDGET)


def test_misplaced_part_is_rejected(tmp_path):
    m = write_export(tmp_path / "in", "mechanism")
    m["parts"][0]["bounds_mm"][0][0] = -1
    (tmp_path / "in/mechanism/manifest.json").write_text(json.dumps(m))
    with pytest.raises(build.Rejected, match="away from its manifest"):
        build.build(tmp_path / "in", tmp_path / "a.html", HERE.parent, True, BUDGET)


def test_slim_and_baseline_exports_never_mix(tmp_path):
    write_export(tmp_path / "in", "mechanism")
    write_export(tmp_path / "in", "balanced", variant="balanced", profile="slim")
    with pytest.raises(build.Rejected, match="profiles"):
        build.build(tmp_path / "in", tmp_path / "a.html", HERE.parent, True, BUDGET)


# ---- Slim: the release layout, built from test shapes that look like no real part

def capsule(a, b, r, n=48):
    """Closed tube with round ends from a to b."""
    a, b = np.array(a, float), np.array(b, float)
    z = (b - a) / np.linalg.norm(b - a)
    x = np.cross(z, [1, 0, 0] if abs(z[0]) < .9 else [0, 1, 0])
    x /= np.linalg.norm(x)
    y, t = np.cross(z, x), np.linspace(0, 2 * np.pi, n, endpoint=False)
    rings = [(a, u) for u in np.linspace(-np.pi / 2, 0, n // 4)]
    rings += [(a + (b - a) * u, 0) for u in np.linspace(0, 1, n)[1:-1]] + [(b, u) for u in np.linspace(0, np.pi / 2, n // 4)]
    v = np.array([c + z * r * np.sin(u) + (x * np.cos(k) + y * np.sin(k)) * r * np.cos(u) for c, u in rings for k in t])
    i, k = np.meshgrid(np.arange(len(rings) - 1), np.arange(n), indexing="ij")
    p, q, s, w = i * n + k, i * n + (k + 1) % n, (i + 1) * n + k, (i + 1) * n + (k + 1) % n
    soup = np.concatenate([np.stack([p, q, w], -1).reshape(-1, 3), np.stack([p, w, s], -1).reshape(-1, 3)])
    soup = v[soup]
    return soup[np.linalg.norm(np.cross(soup[:, 1] - soup[:, 0], soup[:, 2] - soup[:, 0]), axis=1) > 1e-9]


def slim_export(folder, variant, pose="neutral"):
    """One export directory with 20 drives, one part per group, wires and a cover."""
    from slim import profile as sk
    frames, parts = sk.frames(pose), []
    (folder / "stl").mkdir(parents=True)

    def part(name, link, group, soup, process="print", color="#23282B", material="PA12", mode="rigid", **meta):
        row = np.zeros(len(soup), [("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
        row["v"] = soup
        raw = bytes(80) + len(soup).to_bytes(4, "little") + row.tobytes()
        (folder / f"stl/{name}.stl").write_bytes(raw)
        world = row["v"].reshape(-1, 3) @ frames[link][:3, :3].T + frames[link][:3, 3]
        parts.append(dict(name=name, link=link, group=group, material=material, process=process, color=color, meta=meta,
                          quantity=1, sku=meta.get("sku"), solids=1, stl=f"stl/{name}.stl", stl_sha256=hashlib.sha256(raw).hexdigest(),
                          body_from_stl=np.eye(4).tolist(), world_from_stl=frames[link].tolist(),
                          bounds_mm=[world.min(0).tolist(), world.max(0).tolist()], pose_mode=mode))

    base, ends = sk.frames(), {}
    for j in sk.joints():
        at = np.linalg.inv(base[j.parent]) @ sk.drive_frame(j.name)
        tube = capsule((-9, 0, 0), (9, 0, 0), 5, 12)
        part(f"drive_{j.name}_stator", j.parent, "drive", tube @ at[:3, :3].T + at[:3, 3], "buy", "#B9BEC0", "steel", joint=j.name)
        ends[j.parent] = (np.linalg.inv(base[j.parent]) @ base[j.name])[:3, 3]
    for group, link in (("finger", "index_mcp"), ("thumb", "thumb_mcp"), ("palm", "palm")):
        part(f"{group}_block", link, group, box((6, 6, 6)))
    joints = {j.name: j for j in sk.joints()}
    for name in ("index_pip", "little_dip"):
        j = joints[name]
        part(f"loom_{name}", joints[j.parent].parent, "electronics", box((3, 20, 2)), "reference", "#20565A", "wire",
             deformable=True, source=j.parent, destination=name)
    part("interposer", "palm", "electronics", box((30, 20, 1)), "buy", "#14484B", "FR-4")
    longer = variant == "mechanical"  # Plate's shield takes longer guard screws, as slim/mechanical_palm.py does
    for i in range(1, 5):
        sku, grip = build.SWAP_FITTED if longer else build.SWAP_BARE
        part(f"palm_guard_{i}_screw", "palm", "palm", box((3.8, 3.8, 8 if longer else 6)), "buy", "#181B1D", "Steel",
             sku=sku, grip_mm=grip, **(dict(replaces=build.SWAP_BARE[0]) if longer else {}))
    if longer:
        part("plate_shield", "palm", variant, box((50, 40, 2)), render="paint")
    look = dict(balanced=("knit", "posed_world"), organic=("silicone", "posed_world"), mechanical=("paint", "rigid"))
    if variant in look:
        finish, mode = look[variant]
        for j in sk.joints():
            if j.parent == "palm":
                continue
            tip = ends.get(j.name, np.array([0, sk.lengths(j.digit)[2] - 8, 0]))
            part(f"test_shape_{j.name}", j.name, variant, capsule((0, 0, 0), tip, 8.5), "textile", "#F4F3EF", "test shape",
                 mode, render=finish)
        part("test_shape_palm", "palm", variant, capsule((0, 8, 0), (0, 62, 0), 26), "textile", "#F4F3EF", "test shape", mode, render=finish)
    manifest = dict(schema="hand20.export.v1", units="mm", profile="slim", variant=variant, module="all", modules=["all"], pose=pose,
                    diagnostic=False, errors=[], parts=parts, joint_degrees=sk.pose(pose),
                    skeleton_sha256=hashlib.sha256(json.dumps(sk.CONFIG, sort_keys=True).encode()).hexdigest(),
                    world_from_body={k: t.tolist() for k, t in frames.items()})
    (folder / "manifest.json").write_text(json.dumps(manifest))


def slim_release(dist, *posed):
    pytest.importorskip("slim.profile")
    for variant in ("mechanism", *build.COVERS):
        slim_export(dist / "slim" / variant, variant)
    for variant, pose in posed:
        slim_export(dist / "slim" / f"{variant}_{pose}", variant, pose)


def spec_of(page):
    return json.loads(page.split('id="spec">')[1].split("</script>")[0])


def test_release_layout_builds_strictly(tmp_path, monkeypatch):
    slim_release(tmp_path / "dist", ("balanced", "open"))
    pin_release(monkeypatch, tmp_path, tmp_path / "dist/slim")
    page = tmp_path / "dist/viewer/hand20.html"
    build.main([str(tmp_path / "dist/slim"), str(page), "--root", str(HERE.parent)])
    text = page.read_text()
    spec = spec_of(text)
    assert spec["profile"] == "slim" and not spec["draft"] and not spec["problems"]
    assert set(spec["covers"]) == set(build.COVERS)
    assert spec["covers"]["balanced"]["sets"] == {"neutral": "balanced", "open": "balanced@open"}
    assert not spec["covers"]["organic"]["poseable"] and spec["covers"]["mechanical"]["poseable"]
    assert len(spec["skeleton"]["poses"]) == 12 and spec["skeleton"]["rules"]["derate"] == {"little": [80, .5]}
    motion = spec["skeleton"]["motion"]
    direct = json.loads((HERE.parent / "slim/reach/results/direct.json").read_text())
    assert motion["schema"] == "slim.reach.waypoints/1" and len(motion["paths"]) == 44
    assert motion["summary"]["direct_fail"] == sum(not r["ok"] for r in direct) and motion["summary"]["staged_pass"] == 44
    said = re.search(r"(\d+) of the same (\d+) moves fail", (HERE.parent / "slim/reach/RESULTS.md").read_text())
    assert (motion["summary"]["direct_fail"], motion["summary"]["total"]) == tuple(map(int, said.groups()))
    assert len(motion["samples"]) >= 36
    assert str(tmp_path) not in text and str(Path.home()) not in text
    # Plate brings its own four guard screws. The bare ones leave with it and are not counted twice.
    screws = [p for p in spec["parts"] if p["n"] in build.SWAP_SCREWS]
    assert sorted((p["y"], p.get("x")) for p in screws) == [("mechanical", None)] * 4 + [("mechanism", "mechanical")] * 4
    bare, fitted = (next(b for b in spec["bom"] if b["sku"] == sku) for sku, _ in (build.SWAP_BARE, build.SWAP_FITTED))
    assert (bare["quantity"], bare["fewer"], bare["layer"]) == (4, {"mechanical": 4}, "mechanism")
    assert (fitted["quantity"], fitted["layer"], fitted["title"]) == (4, "mechanical", "Palm guard screw")
    assert spec["covers"]["mechanical"]["parts"] == 17
    knit = [m for m in spec["meshes"] if m["chunk"] == "balanced"]
    assert knit and all(m.get("z") for m in knit)


def test_front_page_recognises_a_real_build(tmp_path, monkeypatch):
    """delivery/build.py finds the schema and draft flag side by side, so their order is fixed."""
    folder = HERE.parent / "delivery"
    sys.path.insert(0, str(folder))
    try:
        front = load("delivery_build", folder / "build.py")
    finally:
        sys.path.remove(str(folder))
    config = front.load_config()
    slim_release(tmp_path / "dist")
    pin_release(monkeypatch, tmp_path, tmp_path / "dist/slim")
    page = tmp_path / config["viewer"]
    for draft, gaps in ((False, 0), (True, 1)):
        build.build(tmp_path / "dist/slim", page, HERE.parent, draft, BUDGET)
        release = front.Release(tmp_path, config)
        assert release.viewer() == page
        assert len(release.missing) == gaps, release.missing


def test_only_the_whole_documented_screw_swap_is_accepted(tmp_path):
    slim_release(tmp_path / "slim")

    def problems(change):
        found, report = build.load_exports(tmp_path / "slim/slim", build.Report(True)), build.Report(True)
        rows = {v: {p["name"]: p for p in found[v]["parts"]} for v in found}
        change(found, rows)
        layers = build.split(found, report)
        assert report.problems or sum("without" in p for p in layers["mechanism"]) in (0, 4)
        return report.problems

    def back(found, rows, names):
        for n in names:
            old = rows["mechanical"][n]
            old.clear()
            old.update(rows["mechanism"][n])

    one = build.SWAP_SCREWS[0]
    assert not problems(lambda f, r: None)
    assert not problems(lambda f, r: back(f, r, build.SWAP_SCREWS))  # the export before the shield used M2x6 throughout
    for change in (
        lambda f, r: back(f, r, [one]),
        lambda f, r: r["mechanical"][one]["meta"].update(grip_mm=1.9),
        lambda f, r: r["mechanical"][one]["meta"].pop("replaces"),
        lambda f, r: r["mechanical"][one].update(sku="ISO 14581 M2x10"),
        lambda f, r: r["mechanical"][one].update(world_from_stl=np.diag([1., 1., -1., 1.]).tolist()),
        lambda f, r: r["mechanism"][one]["meta"].update(grip_mm=3.9),
        lambda f, r: r["mechanical"]["palm_block"].update(stl_sha256="0" * 64),
        lambda f, r: f["mechanical"]["parts"].remove(r["mechanical"]["plate_shield"]),
        lambda f, r: r["balanced"][one].update(r["mechanical"][one]),
    ):
        assert problems(change)


def build_paths():
    from slim.reach import paths
    return paths


def full_audit():
    """The committed list with every route clear for its present waypoints. Test data, never written to the repo."""
    from slim.architecture import motion_guard as G
    listed = json.loads((HERE.parent / "slim/architecture/motion_allowlist.json").read_text())
    routes = {r["id"]: G._waypoint_sha(r) for r in build_paths().load_table()["paths"]}
    for key, m in listed["moves"].items():
        m.update(verdict="clear", cause=None, reasons=[], waypoints_sha256=routes[key])
        rigid = m["smallest_sampled_gap"]["rigid"]
        rigid["gap_mm"] = max(rigid["gap_mm"], .41)
    return listed


def pin(monkeypatch, folder, plate, audit, change=lambda pins, listed: None, seal=True, late=lambda pins, listed: None):
    """Points motion_guard at an inventory and list made for these test shapes, as `motion_audit` pins and writes them.

    `change` gets the pinned parts and the list while the audit is made, `late` the whole finished pin and list.
    The list names the pin in the state `late` leaves it, so the reader has to find the fault itself."""
    from slim.architecture import motion_guard as G, motion_sources
    from slim.wiring import shapes
    scene = [[p["name"], p["link"], p["stl_sha256"], np.round(np.array(p["world_from_stl"], float), 9).tolist()]
             for p in plate["parts"]] + [G._sha(Path(shapes.SHAPES).read_bytes())]
    pins = dict(schema=G.PIN_SCHEMA, skeleton_sha256=G.profile_sha(), variant="mechanical", sources_sha256=motion_sources.table(),
                columns=["link", "group", "pose_mode", "role", "stl_sha256"],
                mesh_allowance_mm={plate["parts"][-1]["name"]: .0385}, parts=G.inventory(plate))
    listed = dict(json.loads(json.dumps(audit)), scene_sha256=G._sha([G.profile_sha(), scene]))
    change(pins["parts"], listed)
    if seal:
        listed["method_sha256"] = G._method_sha(listed["scene_sha256"], pins)
    late(pins, listed)
    if seal:
        listed["inventory_sha256"] = G._sha(pins)
    for attr, data in (("INVENTORY", pins), ("ALLOWLIST", listed)):
        (folder / attr).write_text(json.dumps(data))
        monkeypatch.setattr(G, attr, folder / attr)


def pin_release(monkeypatch, folder, slim, **more):
    """A complete audit for a test release, unless `more` spoils it."""
    pin(monkeypatch, folder, json.loads((slim / "mechanical/manifest.json").read_text()), more.pop("audit", None) or full_audit(), **more)


def test_release_needs_a_whole_current_audit(tmp_path, monkeypatch):
    """Missing, stale or partial data stops a release, and no such move is ever called clear."""
    from slim import profile
    from slim.architecture import motion_guard as G
    slim_release(tmp_path)
    found = build.load_exports(tmp_path / "slim", build.Report(True))
    layers = build.split(found, build.Report(True))

    def judged(spoil=None, **more):
        pin_release(monkeypatch, tmp_path, tmp_path / "slim", **more)
        if spoil:
            spoil()
        motion = build.motion_data(profile, HERE.parent)
        why = build.audit_problem(motion, build.guard_motion(motion, found, layers))
        return why, {p["id"] for p in motion["paths"] if p.get("guard", {}).get("verdict") == "clear"}

    assert judged() == ("", {r["id"] for r in build_paths().load_table()["paths"]})
    # One result short, or one clear result without its evidence: that route alone is not clear.
    one = lambda change: lambda pins, listed: change(listed["moves"]["open>fist"])  # noqa: E731
    for change in (lambda pins, listed: listed["moves"].pop("open>fist"), one(lambda m: m.update(waypoints_sha256="0")),
                   one(lambda m: m.pop("smallest_sampled_gap")), one(lambda m: m["smallest_sampled_gap"].pop("loom")),
                   one(lambda m: m["smallest_sampled_gap"]["rigid"].update(gap_mm=.3)), one(lambda m: m.update(samples=0)),
                   one(lambda m: m.update(reasons=["leg 1: too close"]))):
        why, clear = judged(change=change)
        assert why == "1 of 44 staged moves have no result in the motion audit: open>fist"
        assert len(clear) == 43 and "open>fist" not in clear
    # Another hand, another export, broken or missing files: nothing is clear.
    for more in (dict(change=lambda pins, listed: pins.pop("palm_guard_1_screw")), dict(seal=False),
                 dict(change=lambda pins, listed: listed.update(scene_sha256="old")),
                 dict(change=lambda pins, listed: listed.update(skeleton_sha256="0")),
                 dict(change=lambda pins, listed: listed.pop("required_gap_mm")),
                 dict(change=lambda pins, listed: listed["moves"]["open>fist"].pop("verdict")),
                 *(dict(spoil=lambda n=n, text=text: getattr(G, n).write_text(text) if text else getattr(G, n).unlink())
                   for n in ("ALLOWLIST", "INVENTORY") for text in ("", "{", "{}"))):
        why, clear = judged(**more)
        assert why.startswith("the motion audit is not for this hand") and not clear
    assert "missing" in build.audit_problem(None, "no staged paths")
    # An audit that does not name its source files and method, or names others: nothing is clear, and the page says why.
    named, method = "does not say which source files", "made with other gaps or another version of motion_guard.py"
    palm, wires = "slim/mechanical_palm.py", "slim/wiring/shapes.npz"
    for late, said in ((lambda pins, listed: pins.pop("sources_sha256"), named),
                       (lambda pins, listed: pins.update(sources_sha256={}), named),
                       (lambda pins, listed: pins["sources_sha256"].update({palm: "0" * 64}), f"1 source files changed since the audit: {palm}"),
                       (lambda pins, listed: pins["sources_sha256"].update({wires: "0" * 64}), f"1 source files changed since the audit: {wires}"),
                       (lambda pins, listed: pins["sources_sha256"].pop(palm), f"1 source files changed since the audit: {palm}"),
                       (lambda pins, listed: pins["sources_sha256"].update({"slim/gone.py": "0" * 64}), "changed since the audit: slim/gone.py"),
                       (lambda pins, listed: pins.pop("mesh_allowance_mm"), "KeyError: 'mesh_allowance_mm'"),
                       (lambda pins, listed: pins["mesh_allowance_mm"].clear(), method),
                       (lambda pins, listed: listed.pop("method_sha256"), method),
                       (lambda pins, listed: listed.update(method_sha256="0" * 64), method),
                       (lambda pins, listed: listed.update(scene_sha256="old"), method)):
        why, clear = judged(late=late)
        assert why.startswith("the motion audit is not for this hand") and said in why and not clear, (said, why)
    why, clear = judged(seal=False)
    assert "allowlist was made for another export" in why and not clear
    # The guard now asks for another gap than the audit held.
    with monkeypatch.context() as other:
        pin_release(monkeypatch, tmp_path, tmp_path / "slim")
        other.setitem(G.NEED, "rigid", .5)
        motion = build.motion_data(profile, HERE.parent)
        why = build.audit_problem(motion, build.guard_motion(motion, found, layers))
        assert method in why and not any("guard" in p for p in motion["paths"])
    assert judged()[0] == ""

    # The same through whole builds: a release leaves no page behind, a draft says why.
    page = tmp_path / "page.html"
    pin_release(monkeypatch, tmp_path, tmp_path / "slim", change=lambda pins, listed: listed["moves"].pop("open>fist"))
    with pytest.raises(build.Rejected, match="1 of 44 staged moves have no result"):
        build.build(tmp_path / "slim", page, HERE.parent, False, BUDGET)
    assert not page.exists()
    assert "1 of 44 staged moves" in " ".join(build.build(tmp_path / "slim", page, HERE.parent, True, BUDGET)["problems"])
    assert '"schema":"hand20.viewer.v1","draft":true,"profile":"slim","moves":"unaudited"' in page.read_text()
    # A refusal is a result: the release may ship, and that move stays refused.
    listed = full_audit()
    listed["moves"]["rest>fist"].update(verdict="blocked", cause="below_target", reasons=["leg 2: too close, no contact found"])
    pin_release(monkeypatch, tmp_path, tmp_path / "slim", audit=listed)
    done = build.build(tmp_path / "slim", page, HERE.parent, False, BUDGET)
    assert done["checked_paths"] == 43 and list(done["refused_paths"]) == ["rest>fist"] and not done["problems"]
    assert '"draft":false,"profile":"slim","moves":"audited"' in page.read_text()


def test_only_an_exact_audit_calls_a_move_checked(tmp_path, monkeypatch):
    """The real motion_guard and its real verdicts, pinned here to test shapes."""
    slim_release(tmp_path / "slim")
    from slim import profile
    from slim.architecture import motion_guard as G
    found = build.load_exports(tmp_path / "slim/slim", build.Report(True))
    layers, real = build.split(found, build.Report(True)), json.loads(G.ALLOWLIST.read_text())
    plate, name = found["mechanical"], found["mechanism"]["parts"][0]["name"]
    routes = {r["id"]: G._waypoint_sha(r) for r in build_paths().load_table()["paths"]}

    def attached(change=lambda pins, listed: None, seal=True, audit=None, **more):
        pin(monkeypatch, tmp_path, plate, audit or real, change, seal, **more)
        motion = build.motion_data(profile, HERE.parent)
        why = build.guard_motion(motion, found, layers)
        rows = {p["id"]: p["guard"] for p in motion["paths"] if "guard" in p}
        return rows, {k for k, g in rows.items() if g["verdict"] == "clear"}, why, motion["summary"].get("rerouted")

    # The committed list, whatever its state: each route keeps exactly the result made for it.
    same = {k for k, m in real["moves"].items() if m["waypoints_sha256"] == routes[k]}
    rows, clear, why, moved = attached()
    assert not why and set(routes) == set(real["moves"]) and len(routes) == 44
    assert set(rows) == same and set(moved) == set(routes) - same
    assert clear == {k for k in same if real["moves"][k]["verdict"] == "clear"}

    # A full new audit: 44 of 44.
    fresh = full_audit()
    rows, clear, why, moved = attached(audit=fresh)
    assert not why and not moved and clear == set(rows) == set(routes)
    assert set(rows["open>contact_index"]["pads"]) == {"index"} and "pads" not in rows["open>fist"]
    assert set(rows["contact_index>contact_middle"]["pads"]) == {"index", "middle"}

    # The same audit with one refusal, in the words motion_guard uses.
    refused = json.loads(json.dumps(fresh))
    refused["moves"]["rest>fist"].update(verdict="blocked", cause="below_target", reasons=["leg 2: too close, no contact found"])
    refused["moves"]["rest>fist"]["smallest_sampled_gap"]["rigid"].update(gap_mm=.3368)
    rows, clear, why, _ = attached(audit=refused)
    assert not why and set(rows) - clear == {"rest>fist"}
    g = rows["rest>fist"]
    assert g["cause"] == "below_target" and (g["gap"]["mm"], g["gap"]["target"], g["gap"]["apart"]) == (.337, .4, True) and "pads" not in g

    rows, clear, why, _ = attached(lambda pins, listed: listed["moves"].pop("open>fist"), audit=fresh)
    assert not why and len(clear) == 43 and "open>fist" not in rows
    # Other parts, other placements: nothing is called checked, and what was refused stays refused.
    for audit, kept in ((fresh, set()), (refused, {"rest>fist"})):
        for change in (lambda pins, listed: pins[name].__setitem__(4, "0" * 64), lambda pins, listed: pins.pop(name),
                       lambda pins, listed: pins.update(extra=["palm", "palm", "rigid", None, "0"]),
                       lambda pins, listed: pins["palm_guard_2_screw"].__setitem__(4, "0" * 64),
                       lambda pins, listed: listed.update(scene_sha256="old")):
            rows, clear, why, _ = attached(change, audit=audit)
            assert why and not clear and set(rows) == kept
    # A route solved again loses its own result and no other.
    for audit in (fresh, refused):
        rows, clear, why, moved = attached(lambda pins, listed: listed["moves"]["rest>fist"].update(waypoints_sha256="0"), audit=audit)
        assert not why and moved == ["rest>fist"] and "rest>fist" not in rows and len(clear) == 43
    # A list for another skeleton or another export says nothing at all.
    for change, seal in ((lambda pins, listed: listed.update(skeleton_sha256="0"), True), (lambda pins, listed: None, False)):
        rows, clear, why, _ = attached(change, seal, fresh)
        assert why and not rows
    # Neither does one whose source files or method are not those of today.
    for late in (lambda pins, listed: pins.pop("sources_sha256"), lambda pins, listed: listed.pop("method_sha256"),
                 lambda pins, listed: pins["sources_sha256"].update({"slim/palm.py": "0" * 64})):
        rows, clear, why, _ = attached(audit=refused, late=late)
        assert why and not rows
    (tmp_path / "ALLOWLIST").unlink()
    motion = build.motion_data(profile, HERE.parent)
    assert "no allowlist" in build.guard_motion(motion, found, layers) and not any("guard" in p for p in motion["paths"])


def test_bare_pinch_note_matches_the_parts():
    """Needs python-fcl and HAND20_MECHANISM_EXPORT, a neutral `--final` mechanism export."""
    fcl, folder = pytest.importorskip("fcl"), os.environ.get("HAND20_MECHANISM_EXPORT")
    if not folder:
        pytest.skip("set HAND20_MECHANISM_EXPORT to measure the bare pinch gaps")
    from slim import profile as P
    manifest = json.loads((Path(folder) / "manifest.json").read_text())
    assert manifest["skeleton_sha256"] == hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    parts = {p["name"]: p for p in manifest["parts"]}

    def body(name, moved):
        p = parts[name]
        world = moved[p["link"]] @ np.array(p["world_from_stl"])
        v = build.read_stl(Path(folder) / p["stl"]).reshape(-1, 3) @ world[:3, :3].T + world[:3, 3]
        m = fcl.BVHModel()
        m.beginModel(len(v), len(v) // 3)
        m.addSubModel(v, np.arange(len(v)).reshape(-1, 3))
        m.endModel()
        return fcl.CollisionObject(m, fcl.Transform())

    poses = json.loads((HERE / "notes-slim.json").read_text())["poses"]
    for finger in P.FINGERS:
        moved = P.delta(P.pose(f"pinch_{finger}"))
        gap = fcl.distance(body("thumb_ip_pad", moved), body(f"{finger}_dip_tip", moved), fcl.DistanceRequest(), fcl.DistanceResult())
        assert f"stays {gap:.2f} mm off the fingertip" in poses[f"pinch_{finger}"][1], (finger, gap)


def test_wires_name_the_joints_that_would_bend_them(tmp_path, monkeypatch):
    slim_release(tmp_path)
    pin_release(monkeypatch, tmp_path, tmp_path / "slim")
    build.build(tmp_path / "slim", tmp_path / "a.html", HERE.parent, False, BUDGET)
    wires = {p["n"]: p["w"] for p in spec_of((tmp_path / "a.html").read_text())["parts"] if "w" in p}
    assert wires == {"loom_index_pip": ["index_mcp"], "loom_little_dip": ["little_pip"]}


def test_dots_named_for_the_pads_stay_on_the_pads():
    row = dict(name="skin", group="organic", process="cast", color="#F3EFEA", material="White silicone on knit liner",
               meta=dict(finish="Satin. Micro dots on pads and thenar"))
    assert build.finish(row) == "dip"
    assert build.finish(row | {"group": "balanced", "process": "textile", "material": "seamless knit"}) == "knit"
    assert build.finish(row | {"meta": {}, "material": "Silicone"}) == "skin"


def slim_cover(name, material, process, color, **meta):
    return dict(name=name, group=name.split("_")[0], material=material, process=process, color=color, meta=meta)


PEARL_NOTE = "Fine matte white shell; micro grip dots on pads and thenar are finish zones, nails are separate satin plates"
PEARL = slim_cover("organic_skin", "White silicone dip on seamless knit liner, Shore 10A target", "cast", "#EFECE7", finish=PEARL_NOTE)


@pytest.mark.parametrize("skin", [
    PEARL,  # as exported before the note was corrected
    PEARL | {"meta": dict(finish="Fine matte white silicone, smooth all over. Nails are separate satin plates", render="silicone")},
    PEARL | {"meta": dict(finish="Smooth. No micro dots on pads, no knit outside")},
    PEARL | {"meta": {}},
])
def test_slim_pearl_is_smooth_silicone_whatever_its_notes_say(skin):
    assert build.finish(skin, "slim") == "skin"
    asked = skin | {"meta": skin["meta"] | {"render": "grip"}}
    assert build.finish(asked, "slim") == "grip"  # a builder can still ask by name


def test_the_earlier_pearl_keeps_the_zones_its_notes_name():
    assert build.finish(PEARL) == "dip"
    assert build.finish(PEARL | {"name": "organic_cuff", "material": "TPU 95A", "process": "print", "meta": {}}) == "skin"


@pytest.mark.parametrize("part, shaded", [
    (slim_cover("organic_nail_index", "Satin warm-white nail plate (thin bonded TPU/PC or in-mold satin zone)", "cast", "#F7F4EE", render="nail"), "nail"),
    (slim_cover("organic_cuff", "White PETG", "print", "#EFF0F1"), "shell"),
    (slim_cover("balanced_cuff", "White PETG", "print", "#EFF0F1"), "shell"),
    (slim_cover("balanced_glove", "White nylon/elastane engineered knit", "textile", "#F1F0EC"), "knit"),
    (slim_cover("balanced_dots_index_pad", "White silicone ink", "cast", "#E4E4E0", dots=227), "soft"),
    (slim_cover("balanced_index_pad", "White TPU 95A", "print", "#E9E8E4"), "soft"),
    (slim_cover("balanced_index_nail", "White satin PETG", "print", "#F6F5F2"), "nail"),
])
def test_the_other_slim_covers_keep_their_finish(part, shaded):
    assert build.finish(part, "slim") == shaded


@pytest.mark.parametrize("meta", [dict(finish=PEARL_NOTE), dict(finish="Smooth fine matte silicone", render="silicone")])
def test_a_slim_page_packs_pearl_without_grip_zones(tmp_path, meta):
    slim_release(tmp_path / "slim")
    for variant in ("organic", "balanced"):
        file = tmp_path / f"slim/slim/{variant}/manifest.json"
        manifest = json.loads(file.read_text())
        for p in manifest["parts"]:
            if p["group"] == variant:
                p.update({k: PEARL[k] for k in ("material", "process", "color")} | {"meta": meta} if variant == "organic" else {})
        file.write_text(json.dumps(manifest))
    build.build(tmp_path / "slim/slim", tmp_path / "a.html", HERE.parent, True, BUDGET)
    spec = spec_of((tmp_path / "a.html").read_text())
    of = {v: [p for p in spec["parts"] if p["y"] == v and p["g"] == v] for v in ("organic", "balanced")}
    assert {p["f"] for p in of["organic"]} == {"skin"} and {p["f"] for p in of["balanced"]} == {"knit"}
    assert not any(spec["meshes"][p["m"]].get("z") for p in of["organic"])
    assert all(spec["meshes"][p["m"]].get("z") for p in of["balanced"])


def test_untagged_wires_are_treated_as_moving():
    sk = pytest.importorskip("slim.profile")
    row = dict(name="ring_pip_wire_2", group="electronics", link="ring_mcp", meta={})
    assert build.bends(row, sk) == ["ring_mcp", "ring_pip"]
    assert build.bends(row | {"name": "board"}, sk) is None
    assert build.bends(row | {"name": "wrist_lead", "link": "palm"}, sk) == []


def test_slim_label_on_baseline_frames_is_caught(tmp_path):
    pytest.importorskip("slim.profile")
    write_export(tmp_path / "in", "mechanism", profile="slim")
    result = build.build(tmp_path / "in", tmp_path / "a.html", HERE.parent, True, BUDGET)
    assert any("frame disagrees" in p for p in result["problems"])


def test_cpu_fallback_and_nails_view_are_bundled(tmp_path, monkeypatch):
    slim_release(tmp_path / "dist", ("balanced", "open"))
    pin_release(monkeypatch, tmp_path, tmp_path / "dist/slim")
    page = tmp_path / "dist/viewer/hand20.html"
    build.main([str(tmp_path / "dist/slim"), str(page), "--root", str(HERE.parent)])
    text = page.read_text()
    assert "createSoftStage" in text and "hasWebGL2" in text
    assert 'data-view="nails"' in text and "nailsBox" in text
    without_licenses = text.split('<template id="licenses">')[0] + text.split("</template>", 1)[1]
    assert "fonts.googleapis.com" not in without_licenses and "@import" not in without_licenses
    assert 'src="http' not in without_licenses and 'href="http' not in without_licenses


def test_only_the_slim_skins_leave_the_side_light():
    """Contour builds on stage.js and soft.js too, so the light they start with is the one it keeps."""
    src = {n: (HERE / f"src/{n}.js").read_text() for n in ("stage", "soft", "app")}
    side, front = (re.search(rf"{n}: {{ from: \[(.+?)\], power: (.+?) }}", src["stage"]).groups() for n in ("side", "front"))
    assert (side, front) == (("-.74, .55, .78", "3.7"), ("-.3, .75, .85", "2.2"))
    assert "shared.key = KEY_LIGHTS.side\n" in src["stage"]
    assert all(src[n].count("= shared.key\n") == src[n].count("keyLight(name)") == 1 for n in ("stage", "soft"))
    assert src["app"].count("stage.keyLight(") == 1 and re.search(r"const skin = SPEC\.profile === 'slim' && cover && .*!canPose\(\)", src["app"])
    assert "keyLight" not in (HERE.parent / "contour/viewer/src/contour.js").read_text()


def test_one_bad_sample_cannot_stay_in_the_average():
    """A single NaN used to leave a black dot that outlived every turn of the hand, since 0 * NaN is NaN."""
    stage = (HERE / "src/stage.js").read_text()
    assert "floatBitsToUint(c) & 0x7f800000u" in stage  # a fast shader compiler may drop isnan()
    assert "return !sound(n) ? p : sound(p) ? mix(p, n, w) : n;" in stage  # a sound pair still blends by plain mix()
    assert "gl_FragColor = w < 1. ? join(texture2D(a, vUv), n, w) : n;" in stage  # a fresh average never reads the old one
    assert stage.count("${JOIN}") == 2 and not re.search(r"mix\(texture2D\(a, vUv\)", stage)


def test_nail_finish_is_distinguished():
    nail_named = dict(name="index_nail_plate", group="organic", process="cast", color="#F4EFEA",
                      material="Satin polymer", meta={})
    nail_meta = dict(name="tip_insert", group="balanced", process="print", color="#F4F3EF",
                     material="PA12", meta={"render": "nail"})
    assert build.finish(nail_named) == "nail"
    assert build.finish(nail_meta) == "nail"


def test_a_skin_that_mentions_its_nails_is_still_a_skin():
    skin = dict(name="organic_skin", group="organic", process="cast", color="#F3EFEA", material="White silicone",
                meta=dict(finish="Micro dots on pads. The nails are separate satin plates"))
    assert build.finish(skin) == "dip"
    assert build.finish(skin | {"name": "organic_nail_index"}) == "nail"


@pytest.mark.parametrize("pose", ["neutral", "fist"])
def test_nail_frames_face_away_from_the_bone_in_any_pose(pose):
    sk = pytest.importorskip("slim.profile")
    frames, tips = sk.frames(sk.pose(pose)), sk.tips(sk.pose(pose))
    last = [j.name for j in sk.joints() if j.digit == "index"][-1]
    to_last = np.linalg.inv(frames[last])
    tip = to_last[:3, :3] @ tips["index"] + to_last[:3, 3]
    # A thin plate on the back of the last bone, written in the palm's frame as a posed cover is.
    plate = (box((10, 12, .6)) - (5, 6, .3) + tip * .8 + (0, 0, 7)) @ frames[last][:3, :3].T + frames[last][:3, 3]
    to_palm = np.linalg.inv(frames["palm"])
    row = dict(name="test_index_nail", group="mechanical", finish="nail", link="palm", body_from_stl=np.eye(4).tolist(),
               soup=plate @ to_palm[:3, :3].T + to_palm[:3, 3])
    found = build.nail_frames([row, row | {"name": "skin", "finish": "skin"}], sk, pose)
    assert list(found) == ["index"] and found["index"]["j"] == last
    n, s, c = (np.array(found["index"][k]) for k in "nsc")
    assert np.allclose(c, tip * .8 + (0, 0, 7), atol=.02)
    assert n[2] > .99 and abs(n @ s) < .01 and abs(np.linalg.norm(s) - 1) < .001


def test_one_fingertip_is_cut_free_of_its_neighbours():
    finger = np.concatenate([capsule((0, -20, 0), (0, 15, 0), 10), capsule((0, -20, 0), (0, 15, 0), 9.5)])
    v, f = mesh.weld(np.concatenate([finger, finger + (20.3, -4, 0)]))
    lo, hi = build.tip_box(v, f, np.array([0, 25, 0]))
    assert lo[1] == 0 and hi[1] == pytest.approx(25.5, abs=.05) and lo[2] == pytest.approx(-10.5, abs=.05)
    assert lo[0] == pytest.approx(-10.5, abs=.05) and 10 <= hi[0] < 10.31  # stops short of the neighbour
    with pytest.raises(build.Rejected, match="another finger"):
        crossed = np.concatenate([finger, finger + (13, 0, 0)])
        build.tip_box(*mesh.weld(crossed), np.array([0, 25, 0]))


def test_an_inside_face_may_start_lower_at_the_cut_but_a_neighbour_may_not():
    """Seam's bent thumb was refused: its inside face began .1 mm nearer the cut than its outside."""
    tip = np.array([0, 25, 0])
    outer = capsule((0, -20.6, 0), (0, 15, 0), 10)

    def start(soup):
        return soup[(soup[:, :, 1] > 0).all(1)][:, :, 1].min()

    inner = capsule((0, -20, 0), (0, 15, 0), 9)
    assert start(inner) < start(outer) - .05  # the case that failed
    alone, both = (build.tip_box(*mesh.weld(s), tip) for s in (outer, np.concatenate([outer, inner])))
    assert both == alone and alone[0][0] == pytest.approx(-10.5, abs=.05) and alone[1][0] == pytest.approx(10.5, abs=.05)
    # Within the finger's bounding box and starting as low, yet outside its round wall.
    stray = capsule((8.7, -20, 8.7), (8.7, 15, 8.7), 1)
    assert start(stray) < start(outer) - .05
    with pytest.raises(build.Rejected, match="another finger"):
        build.tip_box(*mesh.weld(np.concatenate([outer, stray])), tip)


def test_only_a_closed_wall_holds_another_wall():
    a = np.linspace(0, 2 * np.pi, 60, endpoint=False)
    ring = np.stack([10 * np.cos(a), np.zeros(60), 8 * np.sin(a)], 1) + (3, 0, -2)
    mid = np.array([3, 0, -2])
    assert build.within_ring(ring, mid + (ring - mid) * .9)
    assert not build.within_ring(ring, ring + (2, 0, 0)) and not build.within_ring(ring, mid + (ring - mid) * 1.1)
    assert not build.within_ring(ring[:30], mid + (ring - mid) * .9) and not build.within_ring(ring, ring[:0])


def test_white_satin_nails_and_the_thumb_view_are_for_slim_seam_and_pearl_only():
    """Plate, the earlier hand and Contour keep the glossier nail, and the CAD colour in the page stays the exported one."""
    src = {n: (HERE / f"src/{n}.js").read_text() for n in ("stage", "hand", "app")}
    assert "  nail: { roughness: .24, metalness: 0, clearcoat: .58, clearcoatRoughness: .18," in src["stage"]
    assert "FINISHES.satin = { ...FINISHES.nail, roughness: .36, clearcoat: .25, clearcoatRoughness: .35 }" in src["stage"]
    assert "SPEC.profile === 'slim' && p.f === 'nail' && ['balanced', 'organic'].includes(p.y.split('@')[0])" in src["hand"]
    assert src["hand"].count("satinNail(p) ?") == 2 and "satin" not in (HERE / "build.py").read_text().split("def finish", 1)[1].split("\ndef ", 1)[0]
    assert "const thumb = set.length > 1 && !canPose() && set.find(o => o.d === 'thumb')\n  if (!thumb) return [direction, fit(box, direction, 1.02)]" in src["app"]


def test_option_c_section_loads_with_null_gaps_and_fails_closed_on_corruption(tmp_path):
    """Genuine Option C design-target section loads for all 4 fingers with null DIP holes and strict guards."""
    sk = pytest.importorskip("slim.profile")
    oc = pytest.importorskip("verification.fingertips.option_c")

    # 1. Active Option C profile loads genuine verified Option C reference (all 4 fingers, Y/Z mm, null holes).
    report = build.Report(False)
    sec = build.approved_section(HERE.parent, sk, report)
    assert sec is not None and not report.problems
    assert sec["kind"] == "option_c_design_target"
    assert "not CAD" in sec["label"] and sec["units"] == "mm"
    assert "+Y" in sec["axes"]["y"] and "+Z" in sec["axes"]["z"]
    assert set(sec["digits"]) == set(oc.OPTION_C_DIGITS)
    for d in oc.OPTION_C_DIGITS:
        row = sec["digits"][d]
        assert row["y_mm"][0] == 0.0
        assert row["y_mm"][-1] == pytest.approx(float(sk.lengths(d)[2]), abs=0.05)
        assert row["dorsal_z_mm"][0] is None and row["palmar_z_mm"][0] is None  # open DIP preserved as null
    # Must serialize as strict JSON with allow_nan=False (no NaN literals).
    encoded = build.inline(sec)
    assert "NaN" not in encoded and "Infinity" not in encoded

    # 2. Backward display: historical 26.187 mm skeleton loads frozen middle.csv without touching Option C.
    class OldSk:
        @staticmethod
        def lengths(digit):
            return [49.956, 27.344, 26.187]

    old_report = build.Report(False)
    old_sec = build.approved_section(HERE.parent, OldSk(), old_report)
    assert old_sec is not None and not old_report.problems
    assert old_sec["kind"] == "historical_panel_a"
    assert max(old_sec["line"])[0] == pytest.approx(26.187, abs=1e-3)

    # 3. Fail-closed negative fixtures: hash mismatch / stale source (even with matching length!),
    #    NaN literal, wrong axis, wrong digit, truncation.
    src_dir = HERE.parent / "verification/fingertips/data"

    def make_copy(name):
        d = tmp_path / name / "verification/fingertips/data"
        d.mkdir(parents=True)
        shutil.copy(src_dir / "option_c_reference.json", d / "option_c_reference.json")
        shutil.copy(src_dir / "option_c_middle.csv", d / "option_c_middle.csv")
        return tmp_path / name, d / "option_c_reference.json"

    # (a) Hash mismatch / stale source even with identical 29.687 length (1-byte whitespace change).
    r_hash, j_hash = make_copy("stale_same_len")
    j_hash.write_text(j_hash.read_text() + "\n")
    rep = build.Report(True)
    assert build.approved_section(r_hash, sk, rep) is None
    assert any("digest mismatch" in p for p in rep.problems)
    with pytest.raises(build.Rejected, match="digest mismatch"):
        build.approved_section(r_hash, sk, build.Report(False))

    # (b) Bypassing digest pin (monkeypatch) to prove structural guards catch NaN, wrong axis, wrong digit, truncation.
    def check_structural(name, mutate, match_txt):
        r_mut, j_mut = make_copy(name)
        text = mutate(j_mut.read_text())
        j_mut.write_text(text)
        orig = dict(oc.OPTION_C_DIGESTS)
        try:
            oc.OPTION_C_DIGESTS["option_c_reference.json"] = hashlib.sha256(j_mut.read_bytes()).hexdigest()
            rep_m = build.Report(True)
            assert build.approved_section(r_mut, sk, rep_m) is None
            assert any(match_txt in p for p in rep_m.problems), rep_m.problems
        finally:
            oc.OPTION_C_DIGESTS.update(orig)

    check_structural("nan_val", lambda t: t.replace("4.15", "NaN", 1), "invalid JSON")
    check_structural("bad_axis", lambda t: t.replace("+Z dorsal", "+Z palmar", 1), "frame/axes/units")
    check_structural("bad_digit", lambda t: json.dumps({**json.loads(t), "digits": {k: v for k, v in json.loads(t)["digits"].items() if k != "ring"}}), "missing digit")
    def truncate_middle(t):
        doc = json.loads(t)
        doc["digits"]["middle"]["stations"] = doc["digits"]["middle"]["stations"][:-15]
        return json.dumps(doc)
    check_structural("truncated", truncate_middle, "disagrees with active L3")

    # 4. Missing data directory returns None with no error.
    assert build.approved_section(tmp_path / "empty", sk, build.Report(False)) is None


def test_section_path_breaks_across_null_holes_in_js():
    """Verify viewer/src/app.js sectionPath() emits separate M subpaths across null gaps and never outputs NaN."""
    node = shutil.which("node")
    if not node:
        pytest.skip("node not installed")
    app_src = (HERE / "src/app.js").read_text()
    fn = "function sectionPath" + app_src.split("function sectionPath", 1)[1].split("\nlet lens", 1)[0]
    script = fn + """
const d = sectionPath({
  y_mm: [0, 6.5, 6.75, 10, 15, 20, 29.687],
  dorsal_z_mm: [null, null, -5.15, 8.1, null, 8.0, 4.15],
  palmar_z_mm: [null, null, -6.35, -9.2, -9.1, -8.0, 3.85],
});
console.log(JSON.stringify({ d, mCount: (d.match(/M/g) || []).length, hasNaN: d.includes('NaN') }));
"""
    import subprocess
    out = json.loads(subprocess.check_output([node, "-e", script], text=True, timeout=15))
    assert not out["hasNaN"]
    # Dorsal has 2 segments (split at y=15 null) + Palmar has 1 segment = 3 M subpaths, none starting at y=0 or y=6.5
    assert out["mCount"] == 3 and "M0 " not in out["d"] and "M6.5 " not in out["d"] and "M6.75 -5.15L10 8.1M20 8L29.687 4.15M6.75 -6.35" in out["d"]


def test_coupled_curl_and_negative_personal_spread_fixtures():
    """Coupled curl guard covers all 4 limit-cube corners and catches perturbed personal/spread poses."""
    sk = pytest.importorskip("slim.profile")
    coupled = build.coupling(sk)
    corners = coupled["curl_corners"]
    assert set(corners) == set(sk.FINGERS)
    need = sk.CONFIG["spread_plan"]["curl_gap"]
    for f, row in corners.items():
        if row["raw_curl_gap_mm"] < need:
            assert row["repaired_pip_deg"] < sk.CONFIG["finger_limits"]["pip"][1]
            assert row["repaired_curl_gap_mm"] >= need - 1e-3

    # Clean personal and spread named poses pass with 0 warnings.
    for name in ("personal", "spread"):
        assert not sk.motion_warnings(sk.pose(name)), name

    # Negative fixtures: perturbed personal (thumb_cmc floor violated) & spread (neighbor convergence) are caught.
    bad_personal = sk.pose("personal") | {"thumb_cmc": 0.0}
    assert sk.motion_warnings(bad_personal)
    bad_spread = sk.pose("spread") | {"index_spread": 2.0, "middle_spread": -7.0}
    assert sk.motion_warnings(bad_spread)


def test_nail_rims_stay_crisp_and_dots_are_budgeted_each():
    sk = pytest.importorskip("slim.profile")

    def row(name, finish, soup, **meta):
        return dict(name=name, finish=finish, soup=soup, meta=meta, link="palm", group="balanced", bom=0, color="#fff", stack=0, quantity=1,
                    body_from_stl=np.eye(4).tolist(), world_from_stl=np.eye(4).tolist(),
                    bounds_mm=[soup.reshape(-1, 3).min(0).tolist(), soup.reshape(-1, 3).max(0).tolist()])

    # A bevel of 45 degrees: a skin rounds it off, a nail keeps both edges.
    v = np.array([[0, 0, 0], [10, 0, 0], [10, 9, 0], [0, 9, 0], [10, 14, -5], [0, 14, -5]], float)
    bevel = v[np.array([[0, 1, 2], [0, 2, 3], [3, 2, 4], [3, 4, 5]])]
    dots = np.concatenate([capsule((k * 3, 0, 0), (k * 3 + 1, 0, 0), .4) for k in range(4)])
    layers = dict(balanced=[row("a_nail", "nail", bevel), row("a_skin", "skin", bevel * 1.5), row("a_dots", "soft", dots, dots=4), row("b_dots", "soft", dots * 1.5)])
    meshes, _, _ = build.geometry(layers, sk, BUDGET | dict(cover=10**6), dict(balanced="neutral"))
    nail, skin, set_, plain = meshes
    assert (nail["v"], skin["v"]) == (8, 6)
    assert set_["i"] * 5 < plain["i"]


def test_direct_counts_come_only_from_the_matching_report(tmp_path):
    from slim import profile
    source = HERE.parent / "slim/reach/results"

    def summary(name=None, change=None):
        for f in ("waypoints.json", "direct.json", "geometry.json"):
            shutil.copy(source / f, tmp_path / f)
        if name:
            data = json.loads((tmp_path / name).read_text())
            change(data)
            (tmp_path / name).write_text(json.dumps(data))
        return build.motion_data(profile, HERE.parent, tmp_path / "waypoints.json")["summary"]

    good = summary()
    assert good["direct_fail"] + good["direct_pass"] == good["total"] == 44
    for name, change in (("geometry.json", lambda d: d.update(key="old")), ("direct.json", lambda d: d.reverse()),
                         ("direct.json", lambda d: d.pop())):
        stale = summary(name, change)
        assert stale["direct_fail"] is None and stale["direct_pass"] is None


def test_negative_waypoint_fixtures_are_rejected(tmp_path):
    sk = pytest.importorskip("slim.profile")
    src = json.loads((HERE.parent / "slim/reach/results/waypoints.json").read_text())

    bad_schema = tmp_path / "bad_schema.json"
    bad_schema.write_text(json.dumps(src | {"schema": "slim.reach.waypoints/99"}))
    with pytest.raises(build.Rejected, match="Unsupported waypoint schema"):
        build.motion_data(sk, HERE.parent, bad_schema)

    bad_mono = tmp_path / "bad_mono.json"
    m = json.loads(json.dumps(src))
    m["paths"][0]["waypoints"][1]["s"] = 0.95
    m["paths"][0]["waypoints"][2]["s"] = 0.50
    bad_mono.write_text(json.dumps(m))
    with pytest.raises(build.Rejected, match="monotonic"):
        build.motion_data(sk, HERE.parent, bad_mono)

    bad_end = tmp_path / "bad_end.json"
    e = json.loads(json.dumps(src))
    e["endpoints"]["open"][0] += 5.0
    bad_end.write_text(json.dumps(e))
    with pytest.raises(build.Rejected, match="disagrees"):
        build.motion_data(sk, HERE.parent, bad_end)

    with pytest.raises(build.Rejected, match="not found"):
        build.motion_data(sk, HERE.parent, tmp_path / "missing.json")


def test_live_wire_rig_packs_15_bundles_and_checks(tmp_path):
    sk = pytest.importorskip("slim.profile")
    pytest.importorskip("slim.wiring.shapes")
    from slim.wiring import feeds, routes
    folder = tmp_path / "exports" / "mechanism"
    slim_export(folder, "mechanism")
    m = json.loads((folder / "manifest.json").read_text())
    stl = m["parts"][0]["stl"]
    sha = m["parts"][0]["stl_sha256"]
    b_mm = m["parts"][0]["bounds_mm"]
    for digit in feeds.PORTS:
        chain = [j.name for j in routes.CHAIN[digit]]
        for a, b in zip(chain, chain[1:]):
            m["parts"].append(dict(
                name=f"loom_{b}", link=a, group="electronics", material="FEP wire", process="reference",
                color="#20565A", meta=dict(role="loom", crosses=a, destination=b, deformable=True, wire_od_mm=0.63),
                quantity=1, sku=None, stl=stl, stl_sha256=sha,
                body_from_stl=np.eye(4).tolist(), world_from_stl=m["world_from_body"][a],
                bounds_mm=b_mm, pose_mode="posed_world",
            ))
    (folder / "manifest.json").write_text(json.dumps(m))
    page = tmp_path / "wired.html"
    res = build.build(tmp_path / "exports", page, HERE.parent, True, BUDGET)
    text = page.read_text()
    spec = spec_of(text)
    assert res["wire_rig"] == 15
    assert spec["wireRig"]["od"] == 0.63 and len(spec["wireRig"]["bundles"]) == 15
    assert len(spec["wireRig"]["checks"]) >= 12
    assert 'id="geo-wirerig"' in text
    live_parts = [p for p in spec["parts"] if "lr" in p]
    assert len(live_parts) == 15 and all(p["m"] == -1 for p in live_parts)


def test_posed_mechanism_prunes_rigid_static_and_wirerig_duplicates(tmp_path):
    """Optional posed mechanism exports never leak rigid/static electronics or duplicate live wireRig looms."""
    pytest.importorskip("slim.profile")
    pytest.importorskip("slim.wiring.shapes")
    from slim.wiring import feeds, routes

    def add_slim_electronics(folder):
        m = json.loads((folder / "manifest.json").read_text())
        stl, sha, b_mm = m["parts"][0]["stl"], m["parts"][0]["stl_sha256"], m["parts"][0]["bounds_mm"]
        # Remove synthetic default electronics from slim_export so we control the exact set.
        m["parts"] = [p for p in m["parts"] if p["group"] != "electronics"]
        # Rigid electronics (tagged posed_world in posed mechanism exports, just like real CAD exports).
        pose_mode = "posed_world" if m["pose"] != "neutral" else "rigid"
        m["parts"].append(dict(
            name="tap_index_mcp", link="palm", group="electronics", material="FR-4", process="buy",
            color="#14484B", meta=dict(role="rear tap"), quantity=1, sku=None, stl=stl, stl_sha256=sha,
            body_from_stl=np.eye(4).tolist(), world_from_stl=m["world_from_body"]["palm"],
            bounds_mm=b_mm, pose_mode=pose_mode,
        ))
        # Static palm loom (role=loom without crosses).
        m["parts"].append(dict(
            name="loom_j1", link="palm", group="electronics", material="FEP wire", process="reference",
            color="#20565A", meta=dict(role="loom", deformable=True), quantity=1, sku=None, stl=stl, stl_sha256=sha,
            body_from_stl=np.eye(4).tolist(), world_from_stl=m["world_from_body"]["palm"],
            bounds_mm=b_mm, pose_mode="posed_world",
        ))
        # 15 crossing looms covered by wireRig.
        for digit in feeds.PORTS:
            chain = [j.name for j in routes.CHAIN[digit]]
            for a, b in zip(chain, chain[1:]):
                m["parts"].append(dict(
                    name=f"loom_{b}", link=a, group="electronics", material="FEP wire", process="reference",
                    color="#20565A", meta=dict(role="loom", crosses=a, destination=b, deformable=True, wire_od_mm=0.63),
                    quantity=1, sku=None, stl=stl, stl_sha256=sha,
                    body_from_stl=np.eye(4).tolist(), world_from_stl=m["world_from_body"][a],
                    bounds_mm=b_mm, pose_mode="posed_world",
                ))
        (folder / "manifest.json").write_text(json.dumps(m))

    slim_export(tmp_path / "exports/mechanism", "mechanism", "neutral")
    slim_export(tmp_path / "exports/mechanism_hero", "mechanism", "hero")
    add_slim_electronics(tmp_path / "exports/mechanism")
    add_slim_electronics(tmp_path / "exports/mechanism_hero")

    page = tmp_path / "wired_posed.html"
    res = build.build(tmp_path / "exports", page, HERE.parent, True, BUDGET)
    spec = spec_of(page.read_text())
    assert res["wire_rig"] == 15
    assert spec["wires"] == {}
    assert "mechanism@hero" not in res["parts"]
    elec = [p for p in spec["parts"] if p["g"] == "electronics"]
    assert len(elec) == 17 and len({p["n"] for p in elec}) == 17
    assert all(p["y"] == "mechanism" for p in elec)
    assert sum("lr" in p for p in elec) == 15


def test_posed_mechanism_without_wirerig_keeps_only_bending_wires(tmp_path):
    """Without wireRig, mechanism@<pose> keeps only genuinely bending wires and drops rigid/static electronics."""
    pytest.importorskip("slim.profile")
    for folder, pose in ((tmp_path / "exports/mechanism", "neutral"), (tmp_path / "exports/mechanism_open", "open")):
        slim_export(folder, "mechanism", pose)
        m = json.loads((folder / "manifest.json").read_text())
        for p in m["parts"]:
            if p["group"] == "electronics" and pose != "neutral":
                p["pose_mode"] = "posed_world"
        (folder / "manifest.json").write_text(json.dumps(m))

    page = tmp_path / "unrigged_posed.html"
    res = build.build(tmp_path / "exports", page, HERE.parent, True, BUDGET)
    spec = spec_of(page.read_text())
    assert res["wire_rig"] is None
    assert spec["wires"] == {"open": "mechanism@open"}
    posed = [p for p in spec["parts"] if p["y"] == "mechanism@open"]
    assert sorted(p["n"] for p in posed) == ["loom_index_pip", "loom_little_dip"]
    assert all(p.get("w") for p in posed)
    assert "interposer" not in {p["n"] for p in posed}
