"""A Seam knit cover. A few minutes, no mechanism modules are built."""
import io
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest
import trimesh
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).parents[1]))

from handcad.balanced import DIGITS, NAIL_REVEAL, Skin, _closed, drape  # noqa: E402
from handcad.balanced_shape import fit, panel, plan, stations  # noqa: E402
from handcad.core import place  # noqa: E402
from handcad.export_mesh import write_stl  # noqa: E402
from slim import balanced, profile, thumb  # noqa: E402
from slim.wiring import routes, shapes  # noqa: E402
from verification.fingertips.approved import load_approved  # noqa: E402


def _exported(shape):
    """The float32 STL handcad.export_mesh.write_stl would write, or None.

    Deflection must be absolute. `Shape.tessellate` makes it relative to each
    edge, so triangles get 19 mm long and cut through a .6 mm wall.
    """
    for chord, angle in ((.018, .15), (.005, .075)):
        sh = shape.copy()
        BRepMesh_IncrementalMesh(sh.wrapped, chord, False, angle, False)
        v, f = sh.tessellate(chord, angle)
        mesh = trimesh.Trimesh(np.round([q.toTuple() for q in v], 6), f)
        mesh.update_faces(mesh.nondegenerate_faces(height=1e-7))
        mesh.remove_unreferenced_vertices()
        disk = trimesh.load_mesh(io.BytesIO(mesh.export(file_type="stl")), file_type="stl")
        if disk.is_volume:
            return disk
    return None


def _crossings(mesh, depth=.001):
    """Pairs of triangles that share no vertex and pass through each other.

    A closed, valid solid can still fold through itself, and `slim.build --final`
    does not look for that. `depth` in mm is how far the piercing edge must reach
    beyond the other plane, float32 STL rounding stays below it.
    """
    T, faces = mesh.triangles, mesh.faces
    mid = T.mean(1)
    reach = np.linalg.norm(T - mid[:, None], axis=2).max(1)
    small, tree = np.percentile(reach, 99), cKDTree(mid)
    pairs = [tree.query_pairs(2 * small, output_type="ndarray")]
    big = np.flatnonzero(reach > small)
    for b, near in zip(big, tree.query_ball_point(mid[big], reach[big] + reach.max())):
        pairs.append(np.c_[np.full(len(near), b), near].astype(int))
    a, b = np.concatenate(pairs).T
    ok = np.linalg.norm(mid[a] - mid[b], axis=1) < reach[a] + reach[b]
    a, b = a[ok], b[ok]
    ok = ~(faces[a][:, :, None] == faces[b][:, None]).any((1, 2))
    a, b = a[ok], b[ok]
    lo, hi = T.min(1), T.max(1)
    ok = ((lo[a] <= hi[b]) & (lo[b] <= hi[a])).all(1)
    a, b = a[ok], b[ok]
    hit = np.zeros(len(a), bool)
    for P, Q in ((T[a], T[b]), (T[b], T[a])):
        e, f = Q[:, 1] - Q[:, 0], Q[:, 2] - Q[:, 0]
        n = np.cross(e, f)
        n /= np.maximum(np.linalg.norm(n, axis=1), 1e-15)[:, None]
        for k in range(3):                      # Moller-Trumbore, edge k against Q
            p, d = P[:, k], P[:, (k + 1) % 3] - P[:, k]
            h = np.cross(d, f)
            det = np.einsum("ij,ij->i", e, h)
            safe = np.where(np.abs(det) > 1e-12, det, np.inf)
            s = p - Q[:, 0]
            g = np.cross(s, e)
            u, v = np.einsum("ij,ij->i", s, h) / safe, np.einsum("ij,ij->i", d, g) / safe
            t = np.einsum("ij,ij->i", f, g) / safe
            deep = np.abs(np.einsum("ij,ij->i", d, n)) * np.minimum(t, 1 - t)
            hit |= (u > 1e-6) & (v > 1e-6) & (u + v < 1 - 1e-6) & (deep > depth) & np.isfinite(safe)
    return {tuple(sorted(x)) for x in np.c_[a, b][hit].tolist()}


@pytest.fixture(scope="module", params=["neutral", "open", "hero", "rest"])
def posed(request):
    return request.param, balanced.build(request.param)


def test_glove_is_one_hollow_closed_sheet(posed):
    pose, parts = posed
    glove = next(p for p in parts if p.name == "balanced_glove").shape
    assert glove.isValid() and _closed(glove)
    mesh = _exported(glove)
    assert mesh is not None, f"{pose} balanced_glove float32 STL not closed volume"
    bad = _crossings(mesh)
    assert not bad, f"{pose} glove passes through itself {len(bad)} times, first at {_where(mesh, bad)}"
    # A solid block passes isValid too, so check the wall and the cavity.
    assert .4 < 2 * glove.Volume() / glove.Area() < .63
    assert not glove.isInside((0., 60., 0.))


def _where(mesh, pairs):
    return mesh.triangles_center[min(pairs)[0]].round(1).tolist()


def test_crossing_check_sees_a_known_crossing():
    box = trimesh.creation.box((10, 10, 10)).subdivide().subdivide()
    for shift, crosses in ((9.9, True), (10.1, False)):
        other = box.copy()
        other.apply_translation((shift, .37, .21))
        pair = trimesh.util.concatenate([box, other])
        assert pair.is_volume, "each body is closed, only the crossing check can tell"
        assert bool(_crossings(pair)) == crosses


def test_nails_export_watertight_stl(posed):
    """Posed nails must survive link-local float32 STL tessellation as closed volumes."""
    pose, parts = posed
    F = profile.frames(pose)
    for p in parts:
        if p.name.endswith("_nail"):
            local = place(p.shape, np.linalg.inv(F[p.link]))
            mesh = _exported(local)
            assert mesh is not None, f"{pose} {p.name} STL not closed volume"
            bad = _crossings(mesh)
            assert not bad, f"{pose} {p.name} passes through itself, first at {_where(mesh, bad)}"


def test_pads_and_dots_pass_the_export_gate(posed, tmp_path):
    """Through the exporter's own STL check, with its .5% volume limit."""
    pose, parts = posed
    F, count = profile.frames(pose), 0
    for p in parts:
        if not p.name.endswith(("_pad", "_flank")):
            continue
        dots, solids = "dots" in p.name, p.shape.Solids()
        assert len(solids) == (p.meta["dots"] if dots else 1), p.name
        assert all(s.isValid() and s.Volume() > 0 and len(s.Shells()) == 1 for s in solids), p.name
        count += 1
        if dots and p.name != "balanced_dots_index_flank":
            continue                # one dot throughout, and a minute of meshing
        inv = np.linalg.inv(F[p.link])
        row = write_stl(tmp_path / f"{p.name}.stl", place(p.shape, inv), p.shape.Volume(1e-6),
                        p.process == "print", F[p.link])
        assert row["stl_volume_relative_error"] <= .005, p.name
        if dots:
            assert trimesh.load_mesh(tmp_path / f"{p.name}.stl").body_count == len(solids), p.name
    assert count == 12


def test_pads_sit_under_their_own_finger(posed):
    """The box that cuts a pad reaches into the next finger. A closed volume
    does not show that the piece kept came from there."""
    pose, parts = posed
    F = profile.frames(pose)
    pads = {p.link: place(p.shape, np.linalg.inv(F[p.link])).BoundingBox()
            for p in parts if p.name.endswith("_pad") and "dots" not in p.name}
    assert len(pads) == 5
    for link, b in pads.items():
        assert -12 < b.xmin < -8 and 9 < b.xmax < 12, f"{pose} {link} pad spans x {b.xmin:.1f} to {b.xmax:.1f}"


def test_thumb_pad_rests_on_the_cast_sole(posed):
    """Both ship, so the glove's pad has to leave the thumb's own cast pad room."""
    pose, parts = posed
    T = np.linalg.inv(profile.frames(pose)["thumb_ip"])
    pad = place(next(p.shape for p in parts if p.name == "balanced_thumb_pad"), T)
    sole = next(p.shape for p in thumb.terminal() if p.name == "thumb_ip_pad")
    gap = pad.distance(place(sole, np.linalg.inv(profile.frames("neutral")["thumb_ip"])))
    assert .08 < gap < .12, f"{pose} thumb pad is {gap:.3f} mm off the cast sole"


def test_parts_and_links(posed):
    pose, parts = posed
    names = [p.name for p in parts]
    assert len(names) == len(set(names)) == 19
    F = profile.frames(pose)
    for p in parts:
        assert p.shape.isValid(), p.name
        digit = p.name.split("_")[1]
        if p.name.endswith("_nail"):
            assert p.link == f"{digit}_{'ip' if digit == 'thumb' else 'dip'}"
            c = np.linalg.inv(F[p.link]) @ (*p.shape.Center().toTuple(), 1.)
            assert abs(c[0]) < 1. and c[2] > 4.       # centred, on the back
    assert {p.process for p in parts} == {"textile", "print", "cast"}


def test_length_follows_the_skeleton(posed):
    pose, parts = posed
    if pose == "neutral":
        top = next(p for p in parts if p.name == "balanced_glove").shape.BoundingBox().ymax
        assert abs(top - profile.tips()["middle"][1]) < .4


def test_refuses_poses_it_cannot_make():
    pinches = {p for p in profile.POSES if p.startswith("pinch")}
    assert pinches | {"fist"} <= set(balanced.NO_DRAPE)
    deep = dict(profile.pose("rest"), thumb_opposition=28.)
    for pose in (*balanced.NO_DRAPE, "no_such_pose", deep):
        with pytest.raises(ValueError):
            balanced.build(pose)


@pytest.mark.parametrize("pose", balanced.SUPPORTED_POSES)
def test_offered_poses_do_not_fold_through_themselves(pose):
    """On the skin alone, so the poses no export test builds are covered too."""
    skin = Skin(fit(balanced.RIG, pose))
    g = np.linspace(0, 1, 7)
    u, v = (a.ravel() for a in np.meshgrid(g, g))
    quads = np.asarray(skin.shape.layout.cage.quads)
    p = skin.at(np.repeat(np.arange(len(quads)), 49), np.tile(u, len(quads)), np.tile(v, len(quads)))[0]
    a = (np.arange(6)[:, None] * 7 + np.arange(6)).ravel()
    t = np.concatenate([np.c_[a, a + 1, a + 8], np.c_[a, a + 8, a + 7]])
    faces = (t + 49 * np.arange(len(quads))[:, None, None]).reshape(-1, 3)
    mesh = trimesh.Trimesh(p, faces, process=False)
    mesh.merge_vertices(digits_vertex=5)
    mesh.update_faces(mesh.triangles_center[:, 1] > balanced.RIG.hem)
    assert not _crossings(mesh)


@pytest.mark.parametrize("pose", ["neutral", "open", "hero", "rest"])
def test_finger_wires_stay_under_the_knit(pose):
    """The loose wires cross high on the back of -X. A new route can lift them out."""
    shape = fit(balanced.RIG, pose)
    quads, u = np.asarray(shape.layout.cage.quads), np.linspace(.02, .98, 17)
    f, u, v = (x.ravel() for x in np.meshgrid(np.arange(len(quads)), u, u, indexing="ij"))
    p, n, *_ = Skin(shape).at(f, u, v)
    w = np.stack([(1 - u) * (1 - v), u * (1 - v), u * v, (1 - u) * v], 1)
    wall, tree = (shape.thickness[quads[f]] * w).sum(1), cKDTree(p)
    lines = shapes.world(pose)
    for digit in DIGITS:
        for joint in ("pip", "dip") if digit != "thumb" else ("mcp", "ip"):
            x = lines[f"loom_{digit}_{joint}"]
            x = np.concatenate([x[:, :-1] + k * (x[:, 1:] - x[:, :-1]) for k in (0., .5)], 1).reshape(-1, 3)
            i = tree.query(x)[1]
            left = np.einsum("ij,ij->i", p[i] - x, n[i]) - routes.OD / 2
            # Free of the knit on the middle bone. The one before may press in a little.
            spare = (left - wall[i]).min() if joint in ("dip", "mcp", "ip") else left.min() - .35
            assert spare > 0., (pose, digit, joint, round(float(spare), 2))


def test_wide_finger_does_not_exceed_the_drive_reserve():
    shape, _ = drape(balanced.RIG, "neutral")
    x = shape.layout.cage.limit @ shape.control
    F = profile.frames()
    for digit in DIGITS[:4]:
        T = F[f"{digit}_pip"]
        ids = np.unique(np.concatenate([ring for ring, (bone, y) in
                                        zip(shape.layout.rings[digit], stations(balanced.RIG, digit))
                                        if bone == 1 and abs(y) < 9.]))
        assert len(ids) == 48
        q = (x[ids] - T[:3, 3]) @ T[:3, 0]
        assert np.ptp(q) < 24.6


def _medial(glove, frame, y):
    """Highest and lowest outer point of the solid at x = 0 in a bone frame."""
    local = place(glove, np.linalg.inv(frame))
    out = []
    for v in y:
        line = cq.Edge.makeLine(cq.Vector(0, v, -20), cq.Vector(0, v, 20))
        # Not the ends of the line itself. OCC sometimes takes the piece outside for inside.
        z = [q.Z for q in line.intersect(local).Vertices() if abs(q.Z) < 19.99]
        out.append((max(z), min(z)))
    return np.array(out)


def test_panel_table_is_the_approved_curve():
    d = np.genfromtxt(Path(__file__).parents[1] / "verification/fingertips/data/middle.csv",
                      delimiter=",", names=True)
    up, down = panel(d["y_mm"]).T
    assert np.abs(up - d["z_dorsal_mm"]).max() < .06
    assert np.abs(down - d["z_palmar_mm"]).max() < .06
    top = load_approved()
    y = np.linspace(5., 25.9, 40)
    k = np.argsort(top.outer_y)
    assert np.abs(plan(y) - np.interp(y, np.asarray(top.outer_y)[k], np.asarray(top.outer_half_width)[k])).max() < .10


@pytest.mark.parametrize("pose", ["neutral", "open", "hero", "rest"])
def test_fingertips_are_slim_beside_the_nail(pose):
    """Seen from above, half way along the nail. The chosen cover is 16.5 mm wide there."""
    shape = fit(balanced.RIG, pose)
    skin, F = Skin(shape), profile.frames(pose)
    u, v = (g.ravel() for g in np.meshgrid(np.linspace(0, 1, 9), np.linspace(0, 1, 9)))
    quads = np.asarray(shape.layout.cage.quads)
    for digit, limit in {"index": 17.7, "middle": 17.3, "ring": 17.8, "little": 18.4}.items():
        own = np.unique(np.concatenate([np.ravel(r) for r in shape.layout.rings[digit][-7:]]))
        f = np.flatnonzero(np.isin(quads, own).all(1))
        T, c = F[digit + "_dip"], balanced.RIG.sk.lengths(digit)[2]
        p = (skin.at(np.repeat(f, 81), np.tile(u, len(f)), np.tile(v, len(f)))[0] - T[:3, 3]) @ T[:3, :3]
        middle = .5 * (balanced.RIG.long_tips[digit][1] + c - NAIL_REVEAL)
        beside = p[np.abs(p[:, 1] - middle) < .4, 0]
        assert 14. < np.ptp(beside) < limit, (digit, round(float(np.ptp(beside)), 2))


# Shape C, chosen for the longer fingertips. Medial line of its middle finger cover, mm
# from the DIP hinge: distance, back, pad.
SHAPE_C = np.array([(14., 7.85, -9.02), (16., 7.72, -8.72), (18., 7.58, -8.18), (20., 7.48, -7.16),
                    (22., 7.27, -5.76), (24., 7.01, -4.08), (26., 6.60, -1.86), (28., 5.91, .81)])


def test_middle_fingertip_follows_shape_c(posed):
    pose, parts = posed
    glove = next(p for p in parts if p.name == "balanced_glove").shape
    off = _medial(glove, profile.frames(pose)["middle_dip"], SHAPE_C[:, 0]) - SHAPE_C[:, 1:]
    assert np.abs(off).max() < .30, off.round(2).tolist()


def test_longer_fingertips_keep_the_reach():
    """The finger bases moved back by what the tips grew."""
    top = {d: profile.tips("neutral")[d][1] for d in DIGITS[:4]}
    for digit, y in {"index": 188.37, "middle": 198.24, "ring": 185.26, "little": 154.24}.items():
        assert abs(top[digit] - y) < .30, digit
    drawn = {"index": 24.61, "middle": 26.187, "ring": 23.857, "little": 21.455}
    for digit, (extra, root, _) in balanced.RIG.long_tips.items():
        assert profile.lengths(digit)[2] - extra == pytest.approx(drawn[digit], abs=1e-6)
        assert root > 11.3          # skin, not nail, over the swept drive


@pytest.mark.parametrize("pose", ["neutral", "open", "hero", "rest"])
def test_no_visible_crease_between_patches(pose):
    shape = fit(balanced.RIG, pose)
    skin, quads, sides = Skin(shape), shape.layout.cage.quads, {}
    t = np.linspace(.05, .95, 7)
    walk = ((t, 0 * t), (0 * t + 1, t), (1 - t, 0 * t + 1), (0 * t, 1 - t))
    for f, q in enumerate(quads):
        for k in range(4):
            a, b = int(q[k]), int(q[(k + 1) % 4])
            n = skin.at(np.full(7, f), *walk[k])[1]
            sides.setdefault((min(a, b), max(a, b)), []).append(n if a < b else n[::-1])
    a, b = np.array(list(sides.values())).transpose(1, 0, 2, 3)
    assert np.degrees(np.arccos(np.clip((a * b).sum(-1), -1, 1))).max() < 1.
