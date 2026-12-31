"""Slim Pearl solids. About 40 s on one core, split with `-k`."""
import pytest

import cadquery as cq

from handcad import organic
from handcad.organic_fit import neighbour_gap, sample, wall
from slim import assembly
from slim import organic as pearl
from slim import profile


@pytest.mark.parametrize("pose", pearl.SUPPORTED_POSES)
def test_every_pose_is_one_thin_valid_solid(pose):
    parts = pearl.build(pose)
    by_name = {q.name: q for q in parts}
    assert all(isinstance(q, profile.Part) and q.group == "organic" for q in parts)
    skin, cuff = by_name["organic_skin"], by_name["organic_cuff"]
    nails = [by_name[f"organic_nail_{d}"] for d in ("index", "middle", "ring", "little", "thumb")]
    assert len(parts) == 7
    for q in parts:
        assert q.shape.isValid() and len(q.shape.Solids()) == 1
    assert len(skin.shape.Shells()) == 1
    assert 100 < len(skin.shape.Faces()) < 400           # patches, not triangles
    assert 28e3 < skin.shape.Volume() < 38e3
    box = skin.shape.BoundingBox()
    assert 197 < box.ymax < 200 or pose in ("rest", "pinch", "hero")
    assert skin.shape.intersect(cuff.shape).Volume() < .1
    for nail in nails:
        assert nail.meta.get("render") == "nail"
        assert 0.78 <= nail.meta["width_ratio"] <= 0.86
        assert 0.10 <= nail.meta["proud_free_edge_mm"] <= 0.15
        # Nail sits up to 0.14 mm proud along the dorsal normal; in curled poses
        # (rest/hero) that normal tilts toward +Y by up to ~0.14 mm.
        assert nail.shape.BoundingBox().ymax <= box.ymax + 0.18


@pytest.fixture(scope="module")
def assembled():
    """What the Slim assembly really hands to the exporter and the viewers."""
    return {q.name: q for q in assembly.build("organic", "neutral", modules=("organic",))}


def test_assembled_skin_is_tagged_as_plain_silicone(assembled):
    skin = assembled["organic_skin"]
    assert skin.meta["render"] == "silicone"
    assert skin.meta["finish"] == "Fine matte white shell, smooth pads. Nails are separate satin plates"
    assert sum(q.meta.get("render") == "nail" for q in assembled.values()) == 5


def test_assembled_wrist_ring_is_the_petg_collar(assembled):
    if "organic_cuff" not in getattr(assembly, "COLLARED", ()):
        pytest.skip("this tree has no openable collar yet")
    ring = assembled["organic_cuff"]
    assert (ring.material, ring.color) == ("White PETG", "#EFF0F1")


def test_nail_3d_normal_proudness_matches_spec():
    """Verify actual 3D nail outer proudness along the dorsal skin normal (0.14 mm spec)."""
    import numpy as np
    from scipy.spatial import cKDTree

    parts = {q.name: q for q in pearl.build("open")}
    d = sample(pearl.hand(), "open", m=7)
    tree = cKDTree(d["outer"])
    for digit in ("index", "middle", "ring", "little", "thumb"):
        v, _ = parts[f"organic_nail_{digit}"].shape.tessellate(0.12, 0.35)
        pts = np.array([a.toTuple() for a in v])
        _, k = tree.query(pts)
        # Signed height along outward dorsal skin normal (top face has h > 0)
        h = np.einsum("ij,ij->i", pts - d["outer"][k], d["outer_n"][k])
        top = h[h > 0.0]
        med, p95 = float(np.median(top)), float(np.percentile(top, 95))
        assert 0.03 <= med <= 0.16, f"{digit}: median 3D normal proudness {med:.3f} mm"
        assert 0.10 <= p95 <= 0.20, f"{digit}: p95 3D normal proudness {p95:.3f} mm"


@pytest.mark.parametrize("pose", ("open", "spread"))
def test_wall_and_finger_air(pose):
    d = sample(pearl.hand(), pose)
    w = wall(d)
    assert w.min() > .14 and w.max() < 1.35
    assert .60 < sorted(w)[len(w) // 2] < .70


def test_step_round_trip(tmp_path):
    body = organic.skin(pearl.hand(), "open")
    path = tmp_path / "skin.step"
    cq.exporters.export(cq.Workplane(obj=body), str(path))
    back = cq.importers.importStep(str(path)).val()
    assert back.ShapeType() == "Solid" and back.isValid()
    assert back.Volume() == pytest.approx(body.Volume(), rel=1e-5)
    assert path.stat().st_size < 4e6


def test_pinch_is_refused_for_a_reason_that_is_still_true():
    """The index contact target uses the same angles under both registered names."""
    assert profile.pose("pinch") == profile.pose("pinch_index")
    for alias in ("pinch", "pinch_index"):
        assert alias not in pearl.SUPPORTED_POSES
        with pytest.raises(ValueError, match="no verified drape"):
            pearl.build(alias)
    d = sample(pearl.hand(), "pinch", m=5)
    gaps = neighbour_gap(d)
    assert gaps["index-thumb"] < -.5, gaps
    assert gaps["index-middle"] > .05, gaps
    assert d["report"]["crossed"] > 0 or d["report"]["envelope_shortfall_mm"] > organic.MAX_SHORTFALL


def test_neighbour_gap_detects_index_middle_overlap():
    """Preserve a separate signed overlap control for the two long fingers."""
    import numpy as np

    d = sample(pearl.hand(), "open", m=5)
    assert neighbour_gap(d)["index-middle"] > .05
    moved = d["outer"].copy()
    x, y = moved[:, 0], moved[:, 1]
    moved[:, 0] += 18. * np.clip((y - 125.) / 20., 0., 1.) * (x < -26.)
    gaps = neighbour_gap(dict(d, outer=moved))
    assert gaps["index-middle"] < -.5, gaps


def test_unverified_poses_are_refused():
    with pytest.raises(ValueError, match="no verified drape"):
        pearl.build("fist")
    with pytest.raises(ValueError):
        pearl.build({f"little_{j}": a for j, a in (("mcp", 95), ("pip", 110), ("dip", 80))})
