"""Builds the mold once in a scratch folder and reads it back."""
import json
import os
from pathlib import Path

import pytest

from qualification.thumb_pad_tool import build, tool, verify


@pytest.fixture(scope='module')
def report(tmp_path_factory):
    out, release = tmp_path_factory.mktemp('mold'), os.environ.get('HAND20_MECHANISM')
    build.build(out)
    return out, verify.verify(out, Path(release) if release else None), bool(release)


def test_all_checks_pass(report):
    _, r, _ = report
    assert {k: v['passed'] for k, v in r['checks'].items()} == dict.fromkeys(r['checks'], True)


def test_pass_needs_the_release_files(report):
    _, r, release = report
    assert r['passed'] is release and ('canonical_pad' in r['checks']) is release


def test_controls_fail_where_they_should(report):
    c = report[1]['checks']
    assert c['support']['control_no_rails_drop'] == 'falls free'
    assert len(c['air']['control_no_button_vents_trapped']) == 2
    assert c['air']['control_poured_lying_flat_trapped']
    assert min(c['release']['control_one_piece_core_mm3'].values()) > 6
    assert max(c['fit']['control_headless_peg_mm2']) < .02


def test_a_shifted_pad_is_caught(report):
    pad = verify.solid_of(verify.mesh_of(tool.source()['pad']))
    block = verify.solid_of(verify.mesh_of(tool.tool()['block']))
    assert verify.overlap(block, pad.translate((0, 0, -.2))) > 10


def test_exports_are_relative(report):
    out, _, _ = report
    parts = json.loads((out / 'build.json').read_text())['parts']
    assert set(parts) == set(build.NAMES.values())
    assert all((out / p[k]).is_file() for p in parts.values() for k in ('step', 'stl'))
