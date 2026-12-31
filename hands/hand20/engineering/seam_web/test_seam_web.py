"""python -m pytest -q engineering/seam_web    (about a minute with HAND20_CACHE set to a folder that holds mechanism.pkl)"""
import os
import numpy as np
import pytest
from handcad import balanced_shape as S
from slim import profile
from engineering.seam_web import check as C, web
from engineering.seam_web.parts import PALM, RIG, hard

LAY = S.layout(RIG)


@pytest.fixture(scope='module')
def cache(tmp_path_factory): return os.environ.get('HAND20_CACHE') or tmp_path_factory.mktemp('mechanism')


@pytest.fixture(scope='module')
def little(cache):
    steps, parts = [], hard(cache, 'pinch_little'); return web.fit(RIG, 'pinch_little', parts, lambda a, c: steps.append((a, c))), parts, steps


def test_offered_poses_are_untouched():
    for p in ('neutral', 'open', 'rest', 'hero', 'personal', 'spread'): assert np.array_equal(web.fit(RIG, p, {}).control, S.fit(RIG, p).control)


def test_only_the_patch_moves(little):
    """Fingers and palm outside the patch stay, the thumb past its MCP motor turns as one piece, so its tip keeps the accepted shape."""
    q = profile.pose('pinch_little'); first = S.fit(RIG, tuple(sorted(dict(q, thumb_opposition=web.START).items()))).control; moves, turn, _ = web.patch(LAY, web.graph(LAY)); M = web.turning(RIG, q, web.START, q['thumb_opposition']); now = little[0].control
    assert np.allclose(now[~moves & ~turn], first[~moves & ~turn], atol=1e-9); assert np.allclose(now[turn], first[turn] @ M[:3, :3].T + M[:3, 3], atol=1e-6); assert 100 < moves.sum() < 400


def test_web_does_not_cross_itself(little):
    assert C.crossed(little[0])['web'] == {} == C.crossed(C.inner(little[0]))['web']
    old = C.crossed(S.fit(RIG, 'pinch_little'))['web']; assert sum(old.values()) > 300, 'the check must see the fault in the accepted solver'


def test_nothing_crosses_on_the_way(little):
    for a, c in little[2][3::6]: assert C.crossed(S.Shape(LAY, c, little[0].thickness, {}))['web'] == {}, a


def test_motors_and_yokes_near_the_web_are_covered(little):
    got = C.cover(little[0], little[1]); old = C.cover(S.fit(RIG, 'pinch_little'), little[1]); near = [n for n in little[1] if n.startswith(('drive_thumb_cmc', 'drive_thumb_mcp', 'drive_thumb_opposition', 'drive_index_spread', 'thumb_cmc', 'thumb_opposition', 'palm_index_spread', 'palm_thumb'))]
    assert len(near) > 20 and all(got.get(n, dict(mm=9))['mm'] >= .6 for n in near); assert sum(old.get(n, dict(mm=9))['mm'] < .1 for n in near) > 10


def test_known_faults_still_show(little):
    """This web does not repair the fingertips or the wires. If one of these goes away, update the README."""
    assert sum(C.crossed(little[0])['other'].values()) > 0; assert C.cover(little[0], little[1])['loom_little_spread']['mm'] < .6
