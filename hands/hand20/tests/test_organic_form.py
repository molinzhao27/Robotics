"""Form of the Slim Pearl skin: no hidden crossings, approved side line, seated nails.

Run one pose per process with ``-k`` to spread the load.
"""
import numpy as np
import pytest

from handcad import organic, organic_shape
from handcad import organic_fit as fit
from handcad.organic_nails import _Dorsum, build_nails
from handcad.organic_shape import DIGITS, creased
from slim import organic as pearl
from slim import profile
from verification.fingertips import option_c

POSES = pearl.SUPPORTED_POSES            # every pose on offer
PLATE = .14                     # nail plate standing proud of the skin


@pytest.mark.parametrize("pose", (*POSES, "pinch_index"))
def test_thumb_targets_follow_the_lifted_carrier_and_rolled_seat(pose):
    """The carrier tips before the MCP origin. The roll changes only the seat."""
    from scipy.spatial.transform import Rotation

    hand = pearl.hand()
    lay = organic_shape.layout(hand)
    xyz, _ = organic_shape.targets(lay, profile.pose(pose))
    frames = profile.frames(pose)
    cmc, mcp = frames["thumb_cmc"], frames["thumb_mcp"]
    lift = Rotation.from_euler("x", -8., degrees=True).as_matrix()
    roll = Rotation.from_euler("y", -120., degrees=True).as_matrix()
    beam = cmc[:3, :3] @ lift
    seat = profile.drive_frame("thumb_mcp", pose)
    origin = cmc[:3, 3] + beam[:, 1] * profile.lengths("thumb")[0]
    np.testing.assert_allclose(seat[:3, 3], origin, atol=1e-10, rtol=0)
    np.testing.assert_allclose(seat[:3, :3], beam @ roll, atol=1e-10, rtol=0)

    rings = lay.rings["thumb"]
    # The last root ring is circular around the beam. At +4 mm the entire
    # ring has followed MCP flexion, including the nail-facing direction.
    centre = cmc[:3, 3] + beam[:, 1] * hand.thenar[-1][0]
    np.testing.assert_allclose(xyz[rings[4]].mean(0), centre, atol=1e-10, rtol=0)
    bone, y = organic_shape.stations(hand, "thumb")[6]
    assert (bone, y) == (1, 4.)
    x, z = organic_shape._ring(hand.section(hand, "thumb", bone, y))
    expected = np.column_stack((x, np.full_like(x, y), z)) @ mcp[:3, :3].T + origin
    np.testing.assert_allclose(xyz[rings[6]], expected, atol=1e-10, rtol=0)


@pytest.mark.parametrize("pose", POSES)
def test_skin_never_passes_through_itself(pose):
    _, _, s = organic.control(pearl.hand(), pose)
    assert not s.report["slipped"]
    for m in (5, 7, 9):
        assert not len(creased(s, m)), (pose, m)
    tri, ids, _ = fit.skin_mesh(pearl.hand(), pose)
    edges = np.sort(np.concatenate([ids[:, [0, 1]], ids[:, [1, 2]], ids[:, [2, 0]]]), axis=1)
    assert (np.unique(edges, axis=0, return_counts=True)[1] == 2).all()      # closed, manifold
    assert np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1).min() > 0
    assert len(fit.crossings(tri, ids)) == 0


def test_crossing_check_sees_a_real_crossing():
    """Negative control: the same skin with one fingertip pushed into the next."""
    tri, ids, _ = fit.skin_mesh(pearl.hand(), "open")
    moved = tri.copy()
    x, y = tri[..., 0], tri[..., 1]
    moved[..., 0] += 18. * np.clip((y - 125.) / 20., 0, 1) * (x < -26.)     # index into middle
    assert len(fit.crossings(moved, ids)) > 20


@pytest.mark.parametrize("pose", POSES)
def test_wall_and_neighbours(pose):
    d = fit.sample(pearl.hand(), pose, m=5)
    assert fit.wall(d).min() > .25
    gaps = fit.neighbour_gap(d)
    assert min(gaps.values()) > .05, gaps


@pytest.mark.parametrize("pose", ("neutral", "hero"))
def test_fingertips_follow_option_c(pose):
    """The chosen longer tips: same reach, the nail line on the last 10 mm and the pad under it.
    Nearer the joint the square stator plate is taller than the drawing."""
    H = pearl.hand()
    F, outer = H.skeleton.frames(pose), fit.outside_mesh(H, pose)
    for digit in ("index", "middle", "ring", "little"):
        ref = option_c.load_option_c_reference(digit)
        y = np.arange(8., ref.L3_mm, .2)
        nail, pad = ref.eval_nail(y)[0] - PLATE, ref.eval_sagittal(y)[1]
        on = np.isfinite(nail) & (y > ref.L3_mm - 10.2)
        # The drawing stops at an open joint. The pad starts past the rolled edge of that opening.
        under = np.isfinite(pad) & (y >= y[np.nanargmin(pad)])
        e = fit.side_error(outer, F[f"{digit}_dip"], y, np.nan_to_num(nail), np.nan_to_num(pad))
        assert e["apex_y"] == pytest.approx(ref.L3_mm, abs=.06), digit
        assert under.sum() > 50 and e["palmar"][under].max() < .60, digit
        if digit == "middle":
            assert on.sum() > 40 and e["dorsal"][on].max() < .35


@pytest.mark.parametrize("pose", ("neutral", "hero"))
def test_no_hood_behind_a_fingertip(pose):
    """The outline runs to the tip without a hollow, from the side, the back and between."""
    H = pearl.hand()
    F = H.skeleton.frames(pose)
    for digit in DIGITS:
        frame, reach = F["thumb_ip" if digit == "thumb" else f"{digit}_dip"], H.skeleton.lengths(digit)[2]
        dip = fit.outline_dip(fit.digit_mesh(H, pose, digit), frame, reach)
        assert max(d for d, _ in dip.values()) < .25, (digit, dip)


def test_hood_check_sees_a_hollow():
    """Negative control: the same tip with a shallow .6 mm waist pressed in."""
    H = pearl.hand()
    frame, reach = H.skeleton.frames("neutral")["middle_dip"], H.skeleton.lengths("middle")[2]
    tri = (fit.digit_mesh(H, "neutral", "middle") - frame[:3, 3]) @ frame[:3, :3]
    tri[..., [0, 2]] *= 1 - .07 * np.exp(-((tri[..., 1:2] - 17.) / 3.)**2)
    dip = fit.outline_dip(tri @ frame[:3, :3].T + frame[:3, 3], frame, reach)
    assert all(dip[a][0] > .25 for a in (0, 45, 90, 135, 180)), dip


@pytest.mark.parametrize("pose", ("neutral", "hero"))
def test_thumb_has_the_raised_lip(pose):
    """Same half pointed side view as the fingers: the lip is well above centre."""
    H = pearl.hand()
    line = fit.side_line(fit.outside_mesh(H, pose), H.skeleton.frames(pose)["thumb_ip"])
    reach = H.skeleton.lengths("thumb")[2]
    lip = line[line[:, 0] > line[:, 0].max() - .1]
    assert line[:, 0].max() == pytest.approx(reach, abs=.06)
    assert 3.2 < .5 * (lip[:, 1].min() + lip[:, 1].max()) < 4.2


@pytest.mark.parametrize("pose", ("neutral", "hero"))
def test_nails_are_broad_with_skin_beside_them(pose):
    """Plan width of the finished plate against the full skin width under it."""
    H = pearl.hand()
    cage, C, s = organic.control(H, pose)
    F = H.skeleton.frames(pose)
    for d, nail in enumerate(build_nails(H, pose, cage, C, s, profile.Part)):
        frame = F["thumb_ip" if DIGITS[d] == "thumb" else f"{DIGITS[d]}_dip"]
        tip = _Dorsum(s, d, frame)
        rim = np.array([p.toTuple() for e in nail.shape.Edges() for p in e.positions(np.linspace(0, 1, 200))])
        rim = (rim - frame[:3, 3]) @ frame[:3, :3]
        lo, hi = rim[:, 1].min(), rim[:, 1].max()
        for y in np.linspace(lo + 2., hi - 2., 9):
            near = rim[np.abs(rim[:, 1] - y) < .25, 0]
            left, right = tip.half_widths([y])
            assert near.min() - left[0] > .8 and right[0] - near.max() > .8, (DIGITS[d], y)
            if abs(y - .5 * (lo + hi)) < .1:
                share = np.ptp(near) / (right[0] - left[0])
                assert (.78 if d == 4 else .80) < share < .84, (DIGITS[d], share)


@pytest.mark.parametrize("pose", ("neutral", "hero"))
def test_nails_lie_on_the_skin(pose):
    """Every underside and the whole rim touch the skin, the top stays proud."""
    H = pearl.hand()
    cage, C, s = organic.control(H, pose)
    F = H.skeleton.frames(pose)
    for d, nail in enumerate(build_nails(H, pose, cage, C, s, profile.Part)):
        frame = F["thumb_ip" if DIGITS[d] == "thumb" else f"{DIGITS[d]}_dip"]
        tip = _Dorsum(s, d, frame)

        def height(points):
            q = (np.array([p.toTuple() for p in points]) - frame[:3, 3]) @ frame[:3, :3]
            P, N = tip.height(q[:, :2])
            return np.einsum("ij,ij->i", q - P, N)
        h = height(nail.shape.tessellate(.02, .15)[0])
        rim = height([p for e in nail.shape.Edges() for p in e.positions(np.linspace(0, 1, 40))])
        assert -.05 < h.min() and .10 < h.max() < .20, DIGITS[d]
        assert -.05 < rim.min() < 0. and rim.max() < .16, DIGITS[d]
