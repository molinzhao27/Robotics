"""The audit takes waypoints as input only, and never joins results made for different hands."""
import copy
import json

import pytest

from slim import profile as P, reach
from slim.architecture import motion_audit as A
from slim.architecture import motion_guard as G


@pytest.fixture
def table():
    """The committed table with its named ends moved to this profile. Not a solved table."""
    data = copy.deepcopy(reach.load_table(verify_endpoints=False))
    for row in data['paths']:
        for w in (row['waypoints'][0], row['waypoints'][-1]):
            pose = P.POSES[w['name'].removesuffix('+fan').replace('contact_', 'pinch_')]
            w['q_deg'] = [q if w['name'].endswith('+fan') and j.endswith('_spread') else pose[j]
                          for j, q in zip(P.JOINTS, w['q_deg'])]
    return data


def test_a_table_with_the_ends_of_this_profile_fits(table):
    A.check_table(table)


@pytest.mark.parametrize('end, joint', [('contact_ring', 'ring_pip'), ('fist+fan', 'thumb_cmc'), ('rest', 'index_mcp')])
def test_one_old_pose_refuses_the_table(table, end, joint):
    for row in table['paths']:
        for w in row['waypoints']:
            if w['name'] == end:
                w['q_deg'][P.JOINTS.index(joint)] += .5
    with pytest.raises(SystemExit, match='differs from the profile'):
        A.check_table(table)


def test_seeds_repeats_and_mixed_ends_are_refused(table):
    for change, error in ((dict(schema='caudit197.seed/1'), 'seed or a proxy'), (dict(joints=P.JOINTS[::-1]), 'seed or a proxy'),
                          (dict(paths=table['paths'] + table['paths'][:1]), 'listed twice')):
        with pytest.raises(SystemExit, match=error):
            A.check_table(table | change)
    row = next(r for r in table['paths'] if r['id'].endswith('>fist+fan'))
    row['waypoints'][-1]['q_deg'][P.JOINTS.index('ring_spread')] += 1       # allowed alone, but not twice
    with pytest.raises(SystemExit, match='two sets of angles'):
        A.check_table(table)
    row['waypoints'].pop()
    with pytest.raises(SystemExit, match='are not its ends'):
        A.check_table(table)


@pytest.fixture
def audit(monkeypatch, tmp_path, table):
    """A stand-in scene that calls everything clear, to test the bookkeeping only."""
    class Scene:
        method_sha256, scene_sha256, parts = 'm' * 64, 's', {}
        single = dict.fromkeys(P.JOINTS)
        calls = []

        def __init__(self, export):
            pass

        def sweep_hinge(self, joint):
            return dict(state='clear')

        def check(self, poses, **meets):
            self.calls.append(poses)
            return G.Report('clear', (), (dict(state='clear', samples=1, tight={}),))
    Scene.calls.clear()
    monkeypatch.setattr(G, 'Guard', Scene)
    monkeypatch.setattr(G, 'ALLOWLIST', tmp_path / 'allow.json')
    monkeypatch.setattr(G, 'pinned', lambda: {})
    monkeypatch.setattr(reach, 'load_table', lambda *a, **k: table)
    return Scene, tmp_path / 'work'


def test_only_results_for_these_inputs_are_written(audit, table):
    scene, work = audit
    A.run(None, work, 1e9)
    assert len(scene.calls) == 44
    A.write(None, work)
    assert len(json.loads(G.ALLOWLIST.read_text())['moves']) == 44
    G.ALLOWLIST.unlink()

    table['paths'][0]['waypoints'][1]['q_deg'][0] += .1                     # another route
    with pytest.raises(SystemExit, match='no result for these waypoints'):
        A.write(None, work)
    A.run(None, work, 1e9)
    assert len(scene.calls) == 45                                          # that one again, no other
    A.write(None, work)
    G.ALLOWLIST.unlink()

    old = work / scene.method_sha256[:16]                                  # results copied from another export
    scene.method_sha256 = 'n' * 64
    old.rename(work / scene.method_sha256[:16])
    with pytest.raises(SystemExit, match='hinge result is missing or belongs to another export'):
        A.write(None, work)
    A.run(None, work, 1e9)
    assert len(scene.calls) == 45 + 44
    seed = next((work / scene.method_sha256[:16]).glob('move_*.json'))     # a proxy record put in by hand
    seed.write_text(json.dumps(dict(state='clear', proxy_clear=True, verdict='clear')))
    with pytest.raises(SystemExit, match='no result for these waypoints'):
        A.write(None, work)
    assert not G.ALLOWLIST.exists()
