"""Motion audit of the working hand. The first half needs no export. The rest needs python-fcl and

    HAND20_WORKING_EXPORT=HAND python -m pytest -q tools/working_hand/test_motion.py

where HAND is the pinned neutral export. HAND20_PLATE_EXPORT=PLATE adds the check that Plate is refused here.
"""
from copy import deepcopy
import json
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from slim import mechanical_digits, profile as P, reach
from slim.architecture import motion_audit, motion_guard as G, motion_sources
from slim.architecture.test_motion_guard import COLLIDERS, SAME_HAND, TOO_FAR, _curl
from tools.tip_study.core import BARE_GUARD_SCREW_SPEC, GUARD_SCREW_IDS, PLATE_GUARD_SCREW_SPEC
from tools.working_hand import core, motion as M
from tools.working_hand.test_working_hand import _row, _screws

EXPORT, PLATE = os.environ.get('HAND20_WORKING_EXPORT'), os.environ.get('HAND20_PLATE_EXPORT')
CUP, SCREW, LOOM = 'plate_index_dip_cup', GUARD_SCREW_IDS[0], 'loom_index_dip'


# ---- a stand-in manifest and made-up results. Nothing here is a measurement ----
@pytest.fixture
def made_up(monkeypatch, tmp_path):
    bare = [_row('palm_frame', 'palm', 'neutral'), *_screws('neutral', BARE_GUARD_SCREW_SPEC),
            _row(LOOM, 'index_pip', 'neutral', 'reference', 'four loose insulated wires', mode='posed_world', role='loom'),
            _row(core.THUMB_PAD, 'thumb_ip', 'neutral', 'cast', 'Polyurethane elastomer, nominal Shore A 40', 'thumb')]
    cups = [_row(n, j, 'neutral', mechanical_digits.CUP_PROCESS, mechanical_digits.CUP_MATERIAL, 'mechanical', joint=j)
            for n, j in core.CUPS.items()]
    monkeypatch.setattr(core, 'PART_IDS', core.PART_IDS | {'mechanism': core.part_ids(bare)})
    monkeypatch.setattr(M, 'INVENTORY', tmp_path / 'inventory.json')
    monkeypatch.setattr(M, 'ALLOWLIST', tmp_path / 'allowlist.json')
    m = json.loads(json.dumps({**core._head(core.VARIANT, 'neutral'), 'motion': core.MOTION, 'parts': [*bare, *cups]}))
    files = {n: motion_sources.file_sha(motion_sources.PROJECT / n) for n in ('tools/working_hand/core.py',)}
    data = dict(schema=M.PIN_SCHEMA, variant=core.VARIANT, skeleton_sha256=G.profile_sha(), manifest_sha256=G._sha(m),
                sources_sha256=motion_sources.table(), working_files_sha256=files, mesh_allowance_mm={},
                parts=json.loads(json.dumps(M.inventory(m))))
    M.INVENTORY.write_text(json.dumps(data))
    out = SimpleNamespace(m=m, pin=data, tmp=tmp_path)
    out.row = lambda name: next(p for p in out.m['parts'] if p['name'] == name)

    def check():
        g = object.__new__(M.Hand)
        g.manifest, g._pin = out.m, M.pinned()
        g._check(G._sha(out.m))
    out.check = check
    return out


def test_the_pinned_hand_is_accepted(made_up):
    made_up.check()


def _drop(name):
    return lambda u: u.m['parts'].remove(u.row(name))


def _set(name, **values):
    return lambda u: u.row(name).update(values)


def _plate_screw(u):
    row = _screws('neutral', PLATE_GUARD_SCREW_SPEC)[0]
    row['stl_sha256'] = u.row(SCREW)['stl_sha256']                      # even with the short mesh
    u.m['parts'][u.m['parts'].index(u.row(SCREW))] = row


@pytest.mark.parametrize('change, why', [
    (_set(CUP, stl_sha256='0' * 64), 'parts changed: plate_index_dip_cup'),
    (_set(SCREW, stl_sha256='0' * 64), 'parts changed: palm_guard_1_screw'),
    (_set(LOOM, stl_sha256='0' * 64), 'parts changed: loom_index_dip'),
    (_set('palm_frame', material='PLA'), 'parts changed: palm_frame'),
    (_set(CUP, material='TPU 95A, soft warm white', process='print'), 'not the declared cast cup'),
    (_set(CUP, link='middle_dip'), 'not the declared cast cup'),
    (_plate_screw, 'not the short bare guard screw'),
    (_drop(SCREW), 'not the short bare guard screw'), (_drop(CUP), 'not the declared cast cup'),
    (_drop(core.THUMB_PAD), 'not the known bare hand'), (_drop(LOOM), 'not the known bare hand'),
    (lambda u: u.m['parts'].append(dict(u.row(CUP), name='plate_index_dip_nail')), 'not the known bare hand'),
    (lambda u: u.m['parts'].append(deepcopy(u.row(CUP))), 'repeated'),
    (lambda u: u.m.update(variant='mechanical'), "variant is 'mechanical'"),
    (lambda u: u.m.update(variant='mechanism'), "variant is 'mechanism'"),
    (lambda u: u.m.update(pose='hero'), 'pose is not'), (lambda u: u.m.update(diagnostic=True), 'diagnostic is not'),
    (lambda u: u.m.update(skeleton_sha256='0'), 'skeleton_sha256 is not'),
    (lambda u: u.m.update(sources_sha256=motion_sources.table()), 'source table of a Plate hand'),
    (lambda u: u.m.update(motion=core.MOTION | {'audited': True}), 'motion policy'),
    (lambda u: u.m.update(note='a rebuilt export'), 'not the pinned one')])
def test_any_other_hand_is_refused(made_up, change, why):
    change(made_up)
    with pytest.raises(G.SceneError, match=why):
        made_up.check()


@pytest.mark.parametrize('change, why', [
    (lambda d: d['sources_sha256'].update({'slim/palm.py': '0'}), 'slim/palm.py'),
    (lambda d: d['sources_sha256'].update({'slim/wiring/shapes.npz': '0'}), 'shapes.npz'),
    (lambda d: d['working_files_sha256'].update({'tools/working_hand/core.py': '0'}), 'working_hand/core.py'),
    (lambda d: d.update(sources_sha256={}), 'does not name'), (lambda d: d.update(working_files_sha256={}), 'does not name'),
    (lambda d: d.update(skeleton_sha256='0'), 'another skeleton'),
    (lambda d: d.update(schema=G.PIN_SCHEMA), 'not an inventory of the working hand')])
def test_a_stale_or_foreign_pin_is_refused(made_up, change, why):
    change(made_up.pin)
    M.INVENTORY.write_text(json.dumps(made_up.pin))
    with pytest.raises(G.SceneError, match=why):
        M.pinned()


def test_nothing_falls_back_to_the_plate_files(made_up, monkeypatch):
    M.INVENTORY.write_bytes(G.INVENTORY.read_bytes())
    M.ALLOWLIST.write_bytes(G.ALLOWLIST.read_bytes())
    for read in (M.pinned, M.allowlist):
        with pytest.raises(G.SceneError, match='not an? (inventory|allowlist) of the working hand'):
            read()
    M.INVENTORY.unlink()
    M.ALLOWLIST.unlink()
    for read in (M.pinned, M.allowlist, lambda: M.staged_move('rest', 'fist')):
        with pytest.raises(G.SceneError, match='the working hand has no motion'):
            read()
    assert M._method_sha('one scene', made_up.pin) != G._method_sha('one scene', made_up.pin)


def _results(u, monkeypatch, joints=P.JOINTS, state='clear', refuse='rest>fist'):
    """Made-up result files of every hinge and path, and a Hand that needs no solids."""
    sha = M._method_sha('scene', u.pin)
    g = SimpleNamespace(method_sha256=sha, scene_sha256='scene', single=dict.fromkeys(joints, ()), parts=u.pin['parts'])
    monkeypatch.setattr(M, 'Hand', lambda export: g)
    work = u.tmp / 'work' / sha[:16]
    work.mkdir(parents=True)
    for j in P.JOINTS:
        (work / f'hinge_{j}.json').write_text(json.dumps(dict(state=state, method_sha256=sha)))
    for name, row, _, meets in motion_audit._moves():
        (work / f"move_{name.replace('>', '_to_')}.json").write_text(json.dumps(dict(
            verdict='blocked' if name == refuse else 'clear', cause='made up', reasons=['made up'], method_sha256=sha,
            waypoints_sha256=G._waypoint_sha(row), meets=meets)))
    return work


def test_write_and_read_back_a_made_up_audit(made_up, monkeypatch):
    _results(made_up, monkeypatch)
    M.write(None, made_up.tmp / 'work')
    data = M.allowlist()
    assert len(data['moves']) == 44 and set(data['hinges']) == set(P.JOINTS) and data['variant'] == 'working'
    assert data['plate_curl_gap_mm'] >= 2.2 and not any('Only the Plate cover' in x for x in data['not_checked'])
    for ends in (('rest', 'hero'), ('hero', 'rest')):
        assert M.staged_move(*ends)['guard']['verdict'] == 'clear'
    with pytest.raises(KeyError, match='refused'):
        M.staged_move('rest', 'fist')
    # The Plate reader refuses this list too.
    monkeypatch.setattr(G, 'ALLOWLIST', M.ALLOWLIST)
    with pytest.raises(G.SceneError, match='unsupported allowlist'):
        G.allowlist()


@pytest.mark.parametrize('change, why', [
    (lambda d: d.update(inventory_sha256='0'), 'another export'), (lambda d: d.update(scene_sha256='0'), 'another method'),
    (lambda d: d.update(method_sha256='0'), 'another method'), (lambda d: d.update(schema=G.ALLOW_SCHEMA), 'not an allowlist'),
    (lambda d: d['moves']['rest>hero'].update(waypoints_sha256='0'), 'waypoints changed')])
def test_an_altered_list_is_refused(made_up, monkeypatch, change, why):
    _results(made_up, monkeypatch)
    M.write(None, made_up.tmp / 'work')
    data = json.loads(M.ALLOWLIST.read_text())
    change(data)
    M.ALLOWLIST.write_text(json.dumps(data))
    with pytest.raises(G.SceneError, match=why):
        M.staged_move('rest', 'hero')


def test_write_needs_every_hinge_and_every_path(made_up, monkeypatch):
    work = _results(made_up, monkeypatch)
    hinge, move = work / 'hinge_thumb_opposition.json', work / 'move_open_to_fist.json'
    for file, text, why in ((hinge, None, 'hinge result is missing'), (move, None, 'no result'),
                            (hinge, dict(json.loads(hinge.read_text()), state='blocked'), 'hinges not clear'),
                            (move, dict(json.loads(move.read_text()), waypoints_sha256='0'), 'no result'),
                            (move, dict(json.loads(move.read_text()), method_sha256='0'), 'no result')):
        keep = file.read_text()
        file.unlink() if text is None else file.write_text(json.dumps(text))
        with pytest.raises(SystemExit, match=why):
            M.write(None, made_up.tmp / 'work')
        file.write_text(keep)
    assert not M.ALLOWLIST.exists()


def test_a_list_cannot_clear_a_deep_curl(made_up, monkeypatch):
    _results(made_up, monkeypatch)
    M.write(None, made_up.tmp / 'work')
    monkeypatch.setattr(G, '_plate_refusal', lambda w: 'the curl rule refuses it')
    with pytest.raises(G.SceneError, match='curl rule'):
        M.allowlist()


def test_a_deep_curl_is_blocked_before_any_solid_is_asked():
    hand = object.__new__(M.Hand)
    hand.scene_sha256, hand.parts = 'none', {}
    for row in TOO_FAR.values():
        assert P.motion_warnings(_curl(*row)) == ()                     # the bare rule allows it
        r = hand.check([P.pose('neutral'), _curl(*row)])
        assert (r.verdict, r.cause) == ('blocked', 'screen') and 'Plate' in r.reasons[0]


def test_committed_audit_is_complete_or_refused():
    if not M.ALLOWLIST.is_file():
        with pytest.raises(G.SceneError):
            M.staged_move('rest', 'fist')
        return
    try:
        data = M.allowlist()
    except G.SceneError:
        return                                                          # stale, and staged_move refuses with it
    assert set(data['moves']) == set(reach.list_paths()) and len(data['hinges']) == 20 and data['parts'] == 416


# ---- on the exported solids --------------------------------------------------
SOLID = pytest.mark.skipif(not EXPORT, reason='set HAND20_WORKING_EXPORT to the pinned working hand')


@pytest.fixture(scope='module')
def guard():
    pytest.importorskip('fcl')
    return M.Hand(EXPORT)


@SOLID
def test_every_part_wire_and_moving_pair_is_in_the_scene(guard):
    assert len(guard.parts) == 416 == len({n for b in guard.bodies for n in b.names})
    assert set(guard.single) == set(P.JOINTS) and sum(b.loom for b in guard.bodies) == 25
    for a, b, why in guard.exempt:
        kinds = {a.key[1], b.key[1]}
        assert (why == 'motor inside' and kinds == {'stator', 'rotor'} and a.key[2] == b.key[2]
                or why == 'wire on its own terminal' and kinds == {'loom', 'tap'})
    moving = sum(guard.chain[a.link] != guard.chain[b.link] or bool(a.flex or b.flex)
                 for i, a in enumerate(guard.bodies) for b in guard.bodies[i + 1:])
    assert moving == len(guard.pairs) + len(guard.exempt) + sum(map(len, guard.single.values()))


@SOLID
def test_the_four_short_screws_are_checked_against_everything_that_moves(guard):
    body, = {id(b): b for b in guard.bodies if set(b.names) & set(GUARD_SCREW_IDS)}.values()
    assert set(GUARD_SCREW_IDS) <= set(body.names) and body.link == 'palm'
    for n in GUARD_SCREW_IDS:
        z = guard.parts[n][1].reshape(-1, 3)[:, 2]
        assert np.ptp(z) == pytest.approx(6., abs=.05), (n, np.ptp(z))   # an M2x8 is 2 mm longer
    pairs = [*guard.pairs, *sum(guard.single.values(), [])]
    met = {id(x) for pair in pairs if any(b is body for b in pair) for x in pair}
    assert all(id(b) in met for b in guard.bodies if b.link != 'palm' or b.flex)


@SOLID
@SAME_HAND
@pytest.mark.parametrize('name', ['index tip in thumb motor', 'little cover in thumb motor'])
def test_known_unsafe_poses_are_contact(guard, name):
    v = np.array([COLLIDERS[name][0][j] for j in P.JOINTS])
    kinds = [guard._kind(a, b, ()) for a, b in guard.pairs]
    leg = guard._leg(v, v, guard.pairs, [G.NEED[k] for k in kinds], kinds)
    assert leg['state'] == 'blocked' and leg['cause'] == 'contact'
    r = guard.check([COLLIDERS[name][0]] * 2)
    assert r.verdict == 'blocked' and not r.accepted


@SOLID
def test_the_straight_way_from_open_to_fist_is_blocked(guard):
    v = [np.array([P.pose(n)[j] for j in P.JOINTS]) for n in ('open', 'fist')]
    kinds = [guard._kind(a, b, ()) for a, b in guard.pairs]
    leg = guard._leg(*v, guard.pairs, [G.NEED[k] for k in kinds], kinds)
    assert leg['state'] == 'blocked' and 0 < (leg.get('contact') or leg['below_target'][0])['t'] < 1


@SOLID
def test_a_replaced_mesh_file_is_refused(tmp_path):
    pytest.importorskip('fcl')
    raw, m = (Path(EXPORT) / 'manifest.json').read_bytes(), M.pinned()
    (tmp_path / 'manifest.json').write_bytes(raw)
    assert m['manifest_sha256'] == G._sha(raw)
    first = json.loads(raw)['parts'][0]['stl']                          # so the refusal comes before the long load
    for sub in ('stl', 'reference'):
        if Path(first).parent.name != sub:
            (tmp_path / sub).symlink_to((Path(EXPORT) / sub).resolve())
    bent = bytearray((Path(EXPORT) / first).read_bytes())
    bent[100] ^= 1
    (tmp_path / first).parent.mkdir()
    (tmp_path / first).write_bytes(bent)
    with pytest.raises(G.SceneError, match='differs from the manifest'):
        M.Hand(tmp_path)


@SOLID
def test_the_two_hands_refuse_each_other(monkeypatch):
    pytest.importorskip('fcl')
    monkeypatch.setattr(G, 'pinned', lambda: dict(mesh_allowance_mm={}, parts={}, sources_sha256={'a': 'b'}))
    with pytest.raises(G.SceneError, match='variant'):
        G.Guard(EXPORT)
    if PLATE:
        with pytest.raises(G.SceneError, match="variant is 'mechanical'"):
            M.Hand(PLATE)


@SOLID
def test_the_audited_scene_is_this_export(guard):
    data = M.allowlist()
    assert (guard.method_sha256, guard.scene_sha256) == (data['method_sha256'], data['scene_sha256'])
