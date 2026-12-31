"""Independent clearance of live Slim CAD against the finished inner skin.

No hard part and no moving wire may touch the inner skin in any offered pose. Pinch does not
clear, so the module refuses it (see test_organic_slim).
"""
import numpy as np
import pytest

from handcad.organic_fit import fit_report, inner_mesh, triangles, wire_room
from slim import drives, electronics, fingers, palm, thumb
from slim import organic as pearl

LIMIT = dict.fromkeys(("open", "spread", "neutral", "personal", "rest", "hero"), .20)


def _gaps(pose, parts):
    """Triangle-to-triangle distances. Signed sampling separately checks containment."""
    import fcl

    def mesh(t):
        bvh = fcl.BVHModel()
        bvh.beginModel(len(t), 3 * len(t))
        bvh.addSubModel(np.ascontiguousarray(t.reshape(-1, 3), dtype=float),
                        np.arange(3 * len(t), dtype=np.int32).reshape(-1, 3))
        bvh.endModel()
        return fcl.CollisionObject(bvh)

    skin = mesh(inner_mesh(pearl.hand(), pose, 10))
    return sorted((fcl.distance(skin, mesh(t)), name) for name, t in parts)


@pytest.fixture(scope="module")
def hard():
    return triangles([q for m in (fingers, thumb, palm, drives) for q in m.build()], .04, .16)


@pytest.mark.parametrize("pose", LIMIT)
def test_hard_parts_stay_inside(hard, pose):
    r = fit_report(pearl.hand(), pose, hard, 2.)
    assert r["hard_parts"] == 351
    assert r["min_gap_mm"] >= LIMIT[pose], r["closest"][:4]
    T = pearl.hand().skeleton.delta(pose)
    gaps = _gaps(pose, ((n, t @ T[k][:3, :3].T + T[k][:3, 3]) for n, k, _, t in hard
                        if not n.startswith("palm_cuff_")))   # cuff checked on the assembled lip
    assert len(gaps) == 351
    assert gaps[0][0] >= LIMIT[pose], gaps[:4]


def _wires(pose):
    return triangles([q for q in electronics.build(pose) if q.link != "palm"
                      and any(k in q.name for k in ("loom", "tap"))], .05, .2)


@pytest.mark.parametrize("pose", LIMIT)
def test_wires_stay_inside(pose):
    wires = _wires(pose)
    rows = wire_room(pearl.hand(), pose, wires)
    assert len(rows) == len({r["part"] for r in rows}) == 30
    assert rows[0]["gap_mm"] > 0, rows[:4]
    gaps = _gaps(pose, ((n, t) for n, _, _, t in wires))
    assert gaps[0][0] > 0, gaps[:4]


@pytest.mark.parametrize("pose", LIMIT)
def test_fixed_electronics_stay_inside(pose):
    """The feed at the heel and the tap behind the thumb cannot pierce the palm."""
    fixed = triangles([q for q in electronics.build(pose) if q.link == "palm"], .05, .2)
    gaps = _gaps(pose, ((n, t) for n, _, _, t in fixed))
    assert len(gaps) == len({name for _, name in gaps}) == 27
    assert gaps[0][0] > 0., gaps[:4]
    exposed = {"loom_little_spread", "tap_thumb_opposition"}
    rows = wire_room(pearl.hand(), pose, [r for r in fixed if r[0] in exposed])
    assert {row["part"] for row in rows} == exposed and rows[0]["gap_mm"] > 0., rows


def test_wire_check_sees_a_real_clash():
    """Negative control: one finger wire pushed 1.5 mm toward its nearest skin and 1.5 mm back."""
    wires = [w for w in _wires("open") if w[0] == "loom_little_dip"]
    worst = [wire_room(pearl.hand(), "open", [(n, k, g, t + (dx, 0, 0)) for n, k, g, t in wires])[0]["gap_mm"]
             for dx in (-1.5, 1.5)]
    assert min(worst) < -1.


def test_every_offered_pose_is_measured():
    assert set(LIMIT) == set(pearl.SUPPORTED_POSES)


def test_checker_sees_a_real_clash(hard):
    """Negative control: the same skin over a motor pushed 3.0 and 3.5 mm sideways."""
    moved30 = [(n, link, g, t + (3.0, 0, 0)) for n, link, g, t in hard if n.startswith("drive_index_pip")]
    assert fit_report(pearl.hand(), "open", moved30, 2.)["min_gap_mm"] < -1.0
    moved35 = [(n, link, g, t + (3.5, 0, 0)) for n, link, g, t in hard if n.startswith("drive_index_pip")]
    assert fit_report(pearl.hand(), "open", moved35, 2.)["min_gap_mm"] < -1.5
