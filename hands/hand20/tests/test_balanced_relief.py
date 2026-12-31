"""R120 L8 Seam interfaces. Use the wire bank matching the installed geometry."""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))

from handcad import balanced as sleeve, balanced_shape as shape
from slim import balanced, profile
from slim.balanced_relief import _width


POSES = ("neutral", "open", "hero", "rest", "personal", "spread")


def test_named_and_expanded_pinches_are_rejected():
    assert set(balanced.SUPPORTED_POSES) == set(POSES)
    assert profile.pose("pinch") == profile.pose("pinch_index")
    with pytest.raises(ValueError, match="no fitted Seam contacts"):
        balanced.build({"thumb_opposition": .1})
    for key in ("fist", *(k for k in profile.POSES if k.startswith("pinch"))):
        for pose in (key, profile.pose(key)):
            with pytest.raises(ValueError):
                balanced.build(pose)


def test_neutral_web_uses_the_canted_seat_and_new_thumb_contacts():
    rig = balanced.RIG
    expected = shape._rot(0, np.radians(-8)) @ shape._rot(1, np.radians(-120))
    np.testing.assert_allclose(rig.rest[2]["thumb_mcp"], expected, rtol=0, atol=1.e-12)
    data = shape.contact_samples(rig)
    keys = {name for name in data if name.startswith("thumb_")}
    assert keys == {"thumb_opposition", "thumb_cmc", "thumb_mcp", "thumb_ip"}
    with np.load(rig.thumb_contacts) as cloud, np.load(rig.contacts) as base:
        assert set(cloud.files) == keys
        assert set(data) - keys == {k for k in base.files if not k.startswith("thumb_")}
        for k in data:
            np.testing.assert_array_equal(data[k], (cloud if k in keys else base)[k])


def check_fit(sh, pose):
    assert sh.pattern is not None and sh.lining is not None
    assert sh.report["pose"] == pose
    for key in ("relief_mm", "lining_relief_mm"):
        assert 0 < sh.report[key] <= .420
    assert _width(sh, pose, sh.control)[2].max(initial=0.) < .04
    assert np.isfinite(sh.lining).all() and np.isfinite(sh.control).all()
    assert sleeve._lining_control(sh) is sh.lining


@pytest.mark.parametrize("pose", POSES)
def test_canonical_fit(pose):
    check_fit(shape.fit(balanced.RIG, pose), pose)
