"""Run from hand20: python -m pytest qualification/cuff_release. The Pearl tests solve that skin, about a minute.

The last test reads a full report when CUFF_REPORT names one made by check.py from this checkout.
"""
import copy, json, os, subprocess, sys
from pathlib import Path
import numpy as np
import pytest
from slim import palm as SP
from slim.profile import Part
from . import check as K, collar as C, fit, flex as F, pattern, production


@pytest.fixture(scope='module')
def frame(): return next(p.shape for p in SP.build() if p.name == 'palm_frame')


@pytest.fixture(scope='module')
def world(frame):
    m, k = F.mesh(frame, .05, .25), F.mesh(C.cord(), .03); return fit.Solids(dict(palm_frame=(m.vertices, m.faces), cord=(k.vertices, k.faces)))


def test_collar_fits_the_palm(frame):
    c = C.collar(); assert c.isValid() and len(c.Solids()) == 1 and K.volume(c, frame) == 0
    assert c.distance(frame) < 1e-6                                       # the two pads rest on the palm's lands
    assert c.cut(C.tube(C.Y0, 6, 0)).Volume() < 1e-3                      # nothing outside the closed ring's outline
    for s in C.screws(): assert K.volume(c, s) == 0 and c.distance(s) < 1e-6
    assert K.volume(c, C.cord()) == K.volume(c, C.skirt_band()) == K.volume(C.cord(), frame) == 0


def test_fit_check_can_fail(frame, monkeypatch):
    c = C.collar(); assert K.volume(c.translate((0, 1, 0)), frame) > .1 and K.volume(c.translate((0, 0, 1)), frame) > .1
    turned = c.rotate((0, 0, 0), (0, 0, 1), 180); assert K.volume(turned, frame) > .1          # put on back to front
    monkeypatch.setattr(C, 'KEY_X', -26.2); assert K.volume(C.collar(), frame) > .1            # tongue too long for the slot


def test_slides_on_and_closes(world):
    s, _ = fit.slide(world, steps=range(60, 0, -6)); assert min(r[1] for r in s['rows']) > .3 and s['peak_strain'] < .012
    assert min(r[1] for r in fit.slide(world, .27, range(60, 0, -6))[0]['rows']) == 0          # not opened far enough
    rows = fit.close(world, (7, 3, 1, 0)); assert all(r['push_out_N'] is not None and r['push_out_N'] <= 1.5 for r in rows) and rows[2]['push_out_N'] > 0


def test_material_and_stiffener_matter():
    r = K.retention(); assert r['petg']['pull_N'][0] > 4 and r['tpu_95a_stiff']['pull_N'][1] < 1
    _, u, P, S = F.model(); _, _, _, T = F.model(False); back = P[:, 1] > 13
    assert F.hold(u, P, T, F.E['petg'])[back].max() > 2 * F.hold(u, P, S, F.E['petg'])[back].max()
    assert F.hold(u, P, S, F.E['petg'], ends=False).max() > 20 * F.hold(u, P, S, F.E['petg']).max()        # the key slot does real work


def test_beam_against_hand_formula():
    u = np.linspace(0, 40, 161); P = np.c_[np.full(161, 0.), u]; sec = np.tile([7., 1., .6, .6], (161, 1)); P[:, 0] = 30         # straight arm, held at z 0
    Q, th, e = F.bend(u, P, sec, ((0, 0), (.01, 0)), 1000.); assert abs(Q[-1, 0] - 30) == pytest.approx(.01 * 40**3 / 3 / 1000, rel=.01)
    assert e.max() == pytest.approx(.01 * 40 * .6 / 1000, rel=.01)


def test_prints_without_support():
    q = K.layers(C.collar()); assert not q['islands'] and q['longest_reach_mm'] <= .5
    shelf = C.collar().fuse(C.box(-3, 3, 1, 3, 14, 18)); assert K.layers(shelf)['longest_reach_mm'] > 2     # the check can fail


def test_stub_is_the_real_wrist_and_stands_alone(frame):
    s, c = C.stub(), C.collar(); q = K.layers(s); assert not q['islands'] and q['bed_contact_mm2'] > 1500
    assert q['longest_reach_mm'] <= 1.15 and all(d <= .6 or C.GROOVE[1] < y < C.GROOVE[1] + .2 for d, y in q['reaches_over_quarter_mm'])     # only the groove roof
    assert K.volume(s, c) == K.volume(s, C.cord()) == K.volume(s, C.skirt_band()) == 0 and c.distance(s) < 1e-6
    ring = C.tube(C.SP.SHOULDER_Y, 0, -1).cut(C.tube(C.SP.SHOULDER_Y - 1, 1, 3.2)); a, b = s.intersect(ring), frame.intersect(ring)
    assert sum(x.Volume() for x in (*a.cut(b).Solids(), *b.cut(a).Solids())) < .01               # shoulder, groove, neck and key slot


def test_lip_clears_collar_and_heads():
    assert K.volume(C.pearl_lip(), C.collar()) == 0 and all(K.volume(C.pearl_lip(), s) == 0 for s in C.screws())


def test_pattern():
    q = pattern.strip(); assert [h[0] for h in q['holes']] == ['key', 'screw', 'screw'] and q['cord'] < q['length'] < 150
    assert all(0 < a < b < q['length'] and pattern.WRAP < c < d < q['height'] - pattern.BOND for _, a, b, c, d in q['holes'])
    a, b = q['holes'][1:]; assert b[1] - a[1] == pytest.approx(32 * pattern.EASE, abs=.1) and f'width="{q["length"]:.2f}"' in pattern.svg() and 'DO NOT CUT' in pattern.svg()


@pytest.mark.parametrize('name', production.COVERS)
def test_switch_keeps_name_count_link_and_group(name):
    group = production.COVERS[name]; ring = Part(name, 'palm', SP.cuff_tongue(), 'TPU 95A', 'print', '#FFFFFF', group, {}); other = Part('x', 'palm', SP.cuff_tongue(), 'a', 'print', '#FFFFFF', group, {})
    new = production.with_collar([other, ring]); assert [p.name for p in new] == ['x', name] and new[0] is other
    assert (new[1].link, new[1].group, new[1].process, new[1].meta['deformable']) == ('palm', group, 'print', False) and new[1].shape.Volume() == pytest.approx(C.collar().Volume())
    for wrong in ([other], [ring, ring]):
        with pytest.raises(ValueError): production.with_collar(wrong)


def test_only_the_slim_assembly_uses_it():
    from slim import assembly
    root = C.HERE.parents[1]; assert [p.relative_to(root).as_posix() for d in ('slim', 'handcad') for p in (root / d).rglob('*.py') if 'cuff_release' in p.read_text()] == ['slim/assembly.py']
    assert assembly.COLLARED == set(production.COVERS)


@pytest.fixture(scope='module')
def pearl():
    from slim import assembly
    return {p.name: p for p in assembly.build('organic', 'neutral', 'organic')}


def test_slim_pearl_is_built_with_collar_and_lip(pearl):
    from slim import organic
    assert set(pearl) == {'organic_skin', 'organic_cuff', *(f'organic_nail_{d}' for d in ('index', 'middle', 'ring', 'little', 'thumb'))}
    ring, skin = pearl['organic_cuff'], pearl['organic_skin']; assert ring.material == 'White PETG' and ring.shape.Volume() == pytest.approx(C.collar().Volume())
    assert skin.shape.isValid() and len(skin.shape.Solids()) == len(skin.shape.Shells()) == 1 and skin.meta['deformable']
    bare = next(p for p in organic.build() if p.name == 'organic_skin').shape; inner = C.pearl_lip().cut(bare).Volume(); assert inner > 100 and skin.shape.Volume() - bare.Volume() == pytest.approx(inner, rel=.02)
    assert skin.shape.distance(ring.shape) < 1e-6
    assert K.volume(skin.shape, ring.shape) == 0 and min(skin.shape.distance(s) for s in C.screws()) > .1


def test_slim_seam_is_built_with_collar():
    from slim import assembly
    parts = {p.name: p for p in assembly.build('balanced', 'neutral', 'balanced')}; ring = parts['balanced_cuff']
    assert len(parts) == 19 and ring.material == 'White PETG' and ring.shape.Volume() == pytest.approx(C.collar().Volume())
    assert K.volume(ring.shape, parts['balanced_glove'].shape) == 0 and min(parts['balanced_glove'].shape.distance(s) for s in C.screws()) > .1


def test_pearl_opening_is_current(pearl):
    """Renew data/pearl_opening.json when the Pearl wrist moves. Finger edits do not matter."""
    from handcad import organic as shape
    from slim import organic
    for y, q in C.pearl_opening().items():
        now = np.array([(v.X, v.Z) for v in shape._opening(organic.hand(), 'neutral', 0., y).Vertices()]); assert np.abs(now - q).max() < .05


def test_lip_that_misses_or_pierces_the_skin_is_refused(monkeypatch):
    wall = C._one(C.tube(-3, 0, -2.2).cut(C.tube(-4, 1, -1.6)), 'wall'); skin = Part('organic_skin', 'palm', wall, 'silicone', 'cast', '#FFFFFF', 'organic', {}); lip = C._one(C.tube(-2.5, -.5, -1.9).cut(C.tube(-3, 0, 0)), 'lip')
    monkeypatch.setattr(C, 'pearl_lip', lambda: lip); assert production.with_lip(skin).shape.Volume() > wall.Volume()
    for inset, why in ((-1.3, 'does not join'), (-2.6, 'cuts through')):
        monkeypatch.setattr(C, 'pearl_lip', lambda: C._one(C.tube(-2.5, -.5, inset).cut(C.tube(-3, 0, 0)), 'lip'))
        with pytest.raises(ValueError, match=why): production.with_lip(skin)


def test_report_hashes_every_file_the_builds_load():
    """Nails do not change the skin, package files are empty of geometry."""
    code = ("import sys, pathlib; r = pathlib.Path('.').resolve()\nfrom slim import fingers, thumb, palm, drives, electronics, assembly, organic, balanced\n"
            "print(*{pathlib.Path(m.__file__).resolve().relative_to(r).as_posix() for m in list(sys.modules.values()) if getattr(m, '__file__', None) and str(m.__file__).startswith(str(r))})")
    seen = set(subprocess.run([sys.executable, '-B', '-c', code], cwd=K.ROOT, env={**os.environ, 'PYTHONPATH': '.'}, capture_output=True, text=True, check=True).stdout.split())
    assert {'slim/wiring/shapes.py', 'slim/organic.py'} <= seen and {p for p in seen if not p.endswith('__init__.py')} - set(K.SOURCES) <= {'handcad/organic_nails.py'}
    assert {'slim/electronics.py', 'slim/wiring/shapes.npz'} <= set(K.COVER_SOURCES['pearl']) and not {'handcad/balanced.py'} & set(K.COVER_SOURCES['pearl'])


def good():
    r = dict(valid=True, solids=1, collar_mm3=0, screws_mm3=[0, 0], screw_air_mm=[.12, .14]); far = [5., 'x']
    return dict(solids=dict(valid=True, overlap_mm3={}, must_be_clear_mm3={}, seam_knit_mm3=dict(collar=0, closed_ring=0)), mechanism_parts=412, slide=dict(least_mm=.4, peak_strain=.009), close=[dict(push_out_N=1.)], too_little_force_hits=True,
                poses=dict(neutral=far), print=dict(islands=[], longest_reach_mm=.4), covers={k: {p: dict(r, **(dict(lip_mm3=150., lip_in_palm_mm3=0) if k == 'pearl' else {})) for p in K.POSES} for k in K.COVER})


@pytest.mark.parametrize('kind', K.COVER)
@pytest.mark.parametrize('pose', K.POSES)
def test_every_glove_pose_can_be_refused(kind, pose):
    assert K.failures(good()) == []
    for change, says in ((dict(collar_mm3=.01), 'overlap'), (dict(screws_mm3=[0, .01]), 'overlap'), (dict(screw_air_mm=[.12, .05]), 'cuff screw'), (dict(solids=2), 'one valid body'), (dict(valid=False), 'one valid body')):
        q = good(); q['covers'][kind][pose].update(change); assert K.failures(q) == [f for f in K.failures(q) if f.startswith(f'{kind} {pose}') and says in f] != []
    q = good(); del q['covers'][kind][pose]; assert K.failures(q) == ['a glove or pose is missing']


def test_both_gloves_are_checked_in_every_pose_on_offer():
    from slim import balanced, organic
    assert set(K.POSES) == set(organic.SUPPORTED_POSES) and not set(K.POSES) & set(balanced.NO_DRAPE)


def test_no_closed_loop_passes_the_hand():
    q = K.passing(); r = {n: v['stretch_target'] for n, v in q['closed'].items()}; assert q['loop_mm'] == {'target': 300.} and set(r) == {'old_ring', 'cord', 'skirt', 'seam_hem', 'pearl_lip'}
    assert r['seam_hem'] == pytest.approx(.749, abs=.002) and r['pearl_lip'] == pytest.approx(.855, abs=.002) and r['seam_hem'] < r['pearl_lip'] < r['old_ring'] < r['skirt'] < r['cord'] and 'Pearl no way on' in q['note']


@pytest.mark.skipif('CUFF_REPORT' not in os.environ, reason='no report given')
def test_report():
    q = json.loads(Path(os.environ['CUFF_REPORT']).read_text()); assert q['sources'] == K.digest(K.SOURCES) and K.failures(q) == q['failures'] == []
    assert all(len(v) == 6 for v in q['covers'].values()) and q['mechanism_parts'] == 412
    for spoil in (lambda r: r['solids']['overlap_mm3'].update(palm_frame=1.), lambda r: r['close'][0].update(push_out_N=None), lambda r: r['slide'].update(least_mm=0), lambda r: r.update(mechanism_parts=411)):
        r = copy.deepcopy(q); spoil(r); assert K.failures(r)
