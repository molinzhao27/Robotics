"""Test a rendered capture and a non-vertical pinhole camera with known truth."""

import cv2
import numpy as np
import pytest

from deskarm.geometry import ROOT
from deskarm.vision import BOARD_SIDE, CENTRES, MARK, TAG_SIDE, calibrate, corners, detect, localize
from scripts.camera_demo import KNOWN, LENS


def test_saved_example():
    frame = cv2.imread(str(ROOT / "docs/images/overhead.png"))
    estimate, yaw, err = localize(detect(frame), LENS)
    assert err < 0.20
    assert np.linalg.norm(estimate - KNOWN.start) < 0.2
    assert abs(yaw - KNOWN.yaw) < 0.004
    with pytest.raises(ValueError):
        detect(np.zeros_like(frame))


def perspective():
    # Slanted camera. Pixel homography is exact on the base plane only.
    lens = np.asarray([67.0, -45.0, 562.0])
    projection = np.array([[0.1, -3.3, 576.0], [-3.0, 0.1, 961.0], [0.0004, 0.00011, 1.0]])

    def uv(xy, z):
        floor = lens[:2] + (xy - lens[:2]) * (lens[2] / (lens[2] - z))
        return cv2.perspectiveTransform(floor[None], projection)[0]

    data = {i: uv(corners(p, BOARD_SIDE), 0) for i, p in CENTRES.items()}
    angle = -0.52
    c, s = np.cos(angle), np.sin(angle)
    data[MARK] = uv(corners((0, 0), TAG_SIDE) @ np.array([[c, s], [-s, c]]) + KNOWN.start, 24)
    return lens, data, angle


def test_elevated_tag():
    camera, data, yaw = perspective()
    point, angle, error = localize(data, camera)
    assert error < 0.0001
    np.testing.assert_allclose(point, KNOWN.start, atol=0.0001)
    assert angle == pytest.approx(yaw, abs=1e-6)
    floor, _ = calibrate(data)
    wrong = cv2.perspectiveTransform(data[MARK][None], floor)[0].mean(0)
    assert np.linalg.norm(wrong - point) > 4


def test_checks_are_independent():
    camera, tags, _ = perspective()
    for i in (*CENTRES, MARK):
        partial = tags.copy()
        del partial[i]
        with pytest.raises(ValueError):
            localize(partial, camera)
    with pytest.raises(ValueError, match="above"):
        localize(tags, [0, 0, 15])
    tags[4] += 15.0
    with pytest.raises(ValueError, match="mat error"):
        calibrate(tags)
    with pytest.raises(ValueError, match="degenerate"):
        calibrate({i: np.zeros((4, 2)) for i in CENTRES})
