"""Rebuilds the governing links from the current CAD and checks the note against them."""
import json
from pathlib import Path

import pytest

from engineering.small_taps import small_taps as S

DATA = json.loads((Path(__file__).parent / 'results.json').read_text())


def test_results_belong_to_this_cad():
    root = Path(__file__).parents[2]
    import hashlib
    assert DATA['sources'] == {p: hashlib.sha256((root / p).read_bytes()).hexdigest() for p in S.SOURCES}


def test_little_pip_wall_and_drill_window():
    got = S.tidy(S.blind('little', 'pip'))
    assert got == DATA['blind']['little_pip_link']
    for hole in got.values():
        assert hole['past_seat'] == pytest.approx(.158, abs=.001)
        assert hole['beside_seat'] == pytest.approx(1.116, abs=.001)
        assert hole['deepest_drill_wall'] == pytest.approx(.308, abs=.001)


def test_wall_check_sees_a_breakout():
    """Negative controls: a tool moved into the distal face, and one drilled out through the front."""
    shape, y, z = S.metal('little', 'pip')
    s = S.filled(shape, y, z)
    assert S.wall(s, S.drilled(1.30, 3.5, y, z)) > .30
    assert S.wall(s, S.drilled(1.30, 3.5, y + .35, z)) < 0
    assert S.wall(s, S.drilled(1.30, 9.5, y, z)) < 0


def test_thread_and_depth_arithmetic():
    P = .35
    t = S.THREAD['M1.6x0.35']
    assert t['D1'][0] == pytest.approx(1.6 - 1.082532 * P, abs=1e-3)
    assert t['D2'][0] == pytest.approx(1.6 - .649519 * P, abs=1e-3)
    assert t['D1'][0] < S.DRILL[0] and S.DRILL[1] < t['D1'][1]
    need = S.depth_demand()
    flat = need['flat-ended tap, one pitch clear (Kennametal)']
    assert 3.40 < flat <= S.DEPTH[0]                    # so 3.30 +/-0.10 misses the rule even at its deepest
    assert need['external centre 0.80, one pitch clear, 140 deg drill'] <= S.DEPTH[1]
    assert need['thread mill, tip at most one flute length ahead'] < 3.20
    rows = S.screws()
    assert min(r['spare_full_thread'] for k, r in rows.items() if 'rejected' not in k) > 0
    assert rows['4.24, rejected by the sort']['spare_full_thread'] < 0


def test_through_exits_keep_an_edge():
    for hole in S.through().values():
        assert min(hole['exit_edge'].values()) > .30
        assert hole['runout_blocked_mm3'] < 1e-6
