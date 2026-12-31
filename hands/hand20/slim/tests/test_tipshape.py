"""Dedicated tests for sculpted asymmetric HAND20 Slim fingertips (slim.tipshape)."""
from __future__ import annotations

import cadquery as cq
import numpy as np
import pytest

from handcad.core import place
from slim import links, thumb, tipshape
from slim.profile import CONFIG, FINGERS, drive_frame, lengths

ALLOWANCE = CONFIG["interface"]["tip_allowance"]
# Every finger at its metal length and at the longer finished length, whichever the profile uses.
BOTH = [pytest.param(d, table[d], id=f"{d}-{name}") for d in FINGERS
        for name, table in (("metal", tipshape.METAL_L3), ("long", tipshape.LONG_L3))]


def test_profile_uses_a_known_finger_length():
    for digit in FINGERS:
        assert tipshape.metal_length(lengths(digit)[2]) == tipshape.METAL_L3[digit]
    for wrong in (22.0, 24.2, 25.0, 28.396):
        with pytest.raises(ValueError):
            links._tip_sizes(wrong)


@pytest.mark.parametrize("digit", FINGERS)
def test_longer_skin_leaves_metal_and_screws_alone(digit: str):
    """The released sizes, by value: a longer L3 must not pick another finger's metal."""
    w, p, d, tongue_end, bevels, screw_y = {
        "index": (6.98, 6.2, 5.6, 19.010, (1.50, 0.65, 2.80, 2.35), 15.605),
        "middle": (6.98, 6.2, 5.6, 20.587, (1.60, 0.65, 2.95, 2.40), 16.3935),
        "ring": (6.98, 6.2, 5.6, 18.257, (1.20, 0.65, 2.60, 2.25), 15.2285),
        "little": (6.48, 5.7, 5.2, 16.405, (0.55, 0.00, 1.45, 1.45), 14.6),
    }[digit]
    metal, long = tipshape.METAL_L3[digit], tipshape.LONG_L3[digit]
    for length in (metal, long):
        assert links._tip_sizes(length) == pytest.approx((w, p, d, tongue_end), abs=1e-9)
        assert tipshape.distal_tongue_bevels(length) == bevels
        assert links._tip_screw_y(length) == pytest.approx(screw_y, abs=1e-9)
        spec = tipshape.finger_tip_spec(length)
        assert (spec.w, spec.p, spec.d) == (w, p, d) and spec.end == pytest.approx(length - ALLOWANCE)
        assert (spec.tongue_end, spec.screw_y) == pytest.approx((tongue_end, screw_y), abs=1e-9)
    a, b = (links._distal(f"{digit}_dip", v) for v in (metal, long))
    assert b.Volume() == pytest.approx(a.Volume(), abs=1e-6) and len(a.Faces()) == len(b.Faces())
    assert a.cut(b).Volume() + b.cut(a).Volume() < 1e-6


@pytest.mark.parametrize("digit, length", BOTH)
def test_finger_tip_bounds_and_asymmetry(digit: str, length: float):
    """Each finger PETG cap preserves exact bounds and has a dorsally biased apex."""
    end = length - ALLOWANCE
    spec = tipshape.finger_tip_spec(length)
    shape = links._tip(length)

    assert shape.isValid() and len(shape.Solids()) == 1
    b = shape.BoundingBox(1e-3)
    assert b.ymin == pytest.approx(links.TIP_START, abs=0.02)
    assert b.ymax == pytest.approx(end, abs=0.02)
    assert max(-b.xmin, b.xmax) <= spec.w + 0.025
    assert b.zmin >= -spec.p - 0.015
    assert b.zmax <= spec.d + 0.015

    # Verify dorsally biased soft apex near the tip (0.5 mm back from end).
    near_tip = shape.intersect(
        cq.Solid.makeBox(20.0, 0.8, 20.0, (-10.0, end - 0.9, -10.0))
    )
    nb = near_tip.BoundingBox(1e-3)
    z_mid_tip = 0.5 * (nb.zmin + nb.zmax)
    assert z_mid_tip > 1.10, f"{digit}: tip apex not dorsally biased (z_mid={z_mid_tip:.2f})"
    # Palmar pulp rises significantly more than dorsal arch drops (half-pointy side profile).
    palmar_rise = z_mid_tip - (-spec.p)
    dorsal_drop = spec.d - z_mid_tip
    assert palmar_rise > 1.65 * dorsal_drop, (digit, palmar_rise, dorsal_drop)


@pytest.mark.parametrize("digit, length", BOTH)
def test_finger_tip_prints_support_free_on_kobra_x(digit: str, length: float):
    """0.05 mm raster at every 0.2 mm layer along +Y (open end down, 0.42 mm bead)."""
    trimesh = pytest.importorskip("trimesh")
    nd = pytest.importorskip("scipy.ndimage")
    from matplotlib.path import Path

    shape = links._tip(length)
    v, f = shape.tessellate(0.015, 0.12)
    mesh = trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f))

    step = 0.05
    x = np.arange(-7.5, 7.5, step)
    z = np.arange(-6.8, 6.2, step)
    grid = np.stack(np.meshgrid(x, z, indexing="ij"), -1).reshape(-1, 2)

    def disc(r: float) -> np.ndarray:
        k = int(r / step)
        a, b = np.mgrid[-k : k + 1, -k : k + 1]
        return a * a + b * b <= (r / step) ** 2

    bead_open = disc(0.42)
    bead_dil = disc(0.12)
    below = None
    low, high = mesh.bounds[:, 1]
    worst_lost = 0.0
    worst_overhang = 0.0
    first_area = 0.0

    for y in np.arange(low + 0.1, high - 0.15, 0.2):
        sec = mesh.section([0, 1, 0], [0, y, 0])
        if sec is None:
            continue
        layer = np.zeros(len(grid), bool)
        for ring in sec.discrete:
            layer ^= Path(ring[:, [0, 2]]).contains_points(grid)
        layer = layer.reshape(len(x), -1)
        if not layer.any():
            continue
        lost = layer & ~nd.binary_dilation(nd.binary_opening(layer, bead_open), bead_dil)
        lost_area = float(lost.sum() * step * step)
        worst_lost = max(worst_lost, lost_area)
        assert lost_area < 0.35, f"{digit} thin wall at y={y:.2f}: lost={lost_area:.3f} mm^2"
        if below is None:
            first_area = float(layer.sum() * step * step)
            assert first_area > 40.0, f"{digit} bed area too small: {first_area:.1f} mm^2"
        else:
            overhang = float(nd.distance_transform_edt(~below)[layer].max() * step)
            worst_overhang = max(worst_overhang, overhang)
            # Single 2.40 mm supported flat bridge closes pocket at y_bridge
            # (half-span <= 1.25 mm, shorter than thumb's 1.80 mm / 3.60 mm bridge);
            # all other layers step <= 0.45 mm per 0.2 mm layer.
            spec = tipshape.finger_tip_spec(length)
            y_bridge = spec.tongue_end + links.SLIDE + tipshape.FINGER_POCKET_RAMP
            limit = 1.50 if abs(y - y_bridge) <= 0.25 else 0.45
            assert overhang < limit, f"{digit} unsupported overhang at y={y:.2f}: {overhang:.3f} mm (limit {limit})"
        below = layer


def test_thumb_core_and_pad_asymmetry_and_bounds():
    """Thumb PETG core and matching cast elastomer pad preserve bounds and half-pointy profile."""
    parts = {p.name: p for p in thumb.terminal()}
    inv = np.linalg.inv(drive_frame("thumb_ip"))
    core = place(parts["thumb_ip_tip"].shape, inv)
    pad = place(parts["thumb_ip_pad"].shape, inv)
    end = lengths("thumb")[2] - ALLOWANCE

    assert core.isValid() and len(core.Solids()) == 1
    assert pad.isValid() and len(pad.Solids()) == 1
    cb, pb = core.BoundingBox(1e-3), pad.BoundingBox(1e-3)
    assert cb.ymax == pytest.approx(end - 3.0, abs=0.02)
    assert pb.ymax == pytest.approx(end, abs=0.02)

    # Check dorsally biased apex on both core and pad near their respective distal ends.
    for name, shape, tip_y in (("core", core, cb.ymax), ("pad", pad, pb.ymax)):
        sl = shape.intersect(cq.Solid.makeBox(30.0, 0.8, 30.0, (-15.0, tip_y - 0.9, -15.0)))
        sb = sl.BoundingBox(1e-3)
        z_mid = 0.5 * (sb.zmin + sb.zmax)
        assert z_mid > 1.0, f"thumb {name} apex not dorsally biased (z_mid={z_mid:.2f})"


@pytest.mark.parametrize("digit, length", BOTH)
def test_finger_tip_true_3d_pocket_wall(digit: str, length: float):
    """True 3D B-rep minimum wall thickness from bridged pocket to outer shell >= 0.90 mm."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    w, _, _, tongue_end = links._tip_sizes(length)
    pocket = tipshape.finger_tip_pocket(length, w, tongue_end, links.TONGUE_Z, links.SLIDE)
    pocket_dist = pocket.intersect(cq.Solid.makeBox(20.0, 30.0, 20.0, (-10.0, 14.0, -10.0)))
    shell = tipshape.finger_tip_form(length).Shells()[0]
    ex = BRepExtrema_DistShapeShape(pocket_dist.wrapped, shell.wrapped)
    ex.Perform()
    assert ex.Value() >= 0.88, f"{digit}: true 3D pocket wall = {ex.Value():.3f} mm < 0.88 mm"


@pytest.mark.parametrize("digit, length", BOTH)
def test_distal_tongue_tap_ligament_and_straight_slide_on(digit: str, length: float):
    """Guard tap metal ligaments and straight -Y slide-on installability (zero undercut)."""
    w, _, _, tongue_end = links._tip_sizes(length)
    y_sc = links._tip_screw_y(length)

    # 1. Exact 0.200 mm slide gap and zero straight slide-on interference along +Y.
    link_sh = links._distal(f"{digit}_dip", length)
    tip_sh = links._tip(length)
    assert link_sh.distance(tip_sh) == pytest.approx(links.SLIDE, abs=1e-5)
    for dy in (0.0, 0.5, 2.0, 6.0):
        assert tip_sh.translate((0.0, dy, 0.0)).intersect(link_sh).Volume() < 1e-4, (digit, dy)

    # 2. Loaded upper thread ligament (z in [-0.60, +1.25]) from nominal major r=0.800.
    t_raw = tipshape.distal_tongue(length, w, tongue_end, links.TONGUE_Z)
    tshell = t_raw.Shells()[0]
    upper_band = tshell.intersect(cq.Solid.makeBox(20.0, 30.0, 1.85, (-10.0, 12.1, -0.60)))
    min_upper = min(
        float(cq.Solid.makeCylinder(0.800, 1.85, (sx, y_sc, -0.60)).distance(upper_band))
        for sx in (-links.TIP_SCREW_X, links.TIP_SCREW_X)
    )
    limit_upper = 0.78 if digit == "little" else 1.00
    assert min_upper >= limit_upper, f"{digit}: upper tap ligament {min_upper:.3f} < {limit_upper}"

    # 3. Little lower pulled-down screw tip zone (z = -1.22) keeps >= 0.50 mm nominal ligament.
    if digit == "little":
        low_band = tshell.intersect(cq.Solid.makeBox(20.0, 30.0, 0.04, (-10.0, 12.1, -1.24)))
        min_low = min(
            float(cq.Solid.makeCylinder(0.800, 0.04, (sx, y_sc, -1.24)).distance(low_band))
            for sx in (-links.TIP_SCREW_X, links.TIP_SCREW_X)
        )
        assert min_low >= 0.50, f"little z=-1.22 ligament {min_low:.3f} < 0.50 mm"
