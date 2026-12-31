"""The list of files behind a Plate export: complete, portable and free of its own results."""
from pathlib import Path
import json
import shutil

import pytest

from slim.architecture import motion_sources as S


@pytest.fixture
def copy(tmp_path):
    """Only the listed files, in another folder."""
    for name in (*S.files(), S.PINS):
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(S.PROJECT / name, tmp_path / name)
    return tmp_path


def test_list_is_portable(copy):
    now = S.table()
    assert 'missing' not in now.values()
    assert S.table(copy) == now and list(now)[:-1] == sorted(list(now)[:-1])
    assert not any(k.startswith(('/', '.')) or '\\' in k for k in now)
    text = copy / 'slim/palm.py'
    text.write_bytes(text.read_bytes().replace(b'\n', b'\r\n'))
    assert S.changed(now, copy) == []


def test_every_listed_file_counts(copy):
    now = S.table()
    for name in S.files():
        path, raw = copy / name, (copy / name).read_bytes()
        path.write_bytes(raw + b'\n')
        assert S.changed(now, copy) == [name]
        path.write_bytes(raw)
    (copy / 'slim/links.py').unlink()
    assert S.changed(now, copy) == ['slim/links.py']


def test_new_files_and_new_cad_versions_count(copy):
    now = S.table()
    (copy / 'slim/extra.py').write_text('SIZE = 1\n')
    assert S.changed(now, copy) == []                # nothing uses it yet
    palm = copy / 'slim/palm.py'
    palm.write_text(palm.read_text() + '\ndef late():\n    from .extra import SIZE\n    return SIZE\n')
    assert S.changed(now, copy) == ['slim/extra.py', 'slim/palm.py']
    pins = copy / S.PINS
    pins.write_text(pins.read_text().replace('Pillow==', 'Pillow>='))
    assert f'{S.PINS}#cad' not in S.changed(now, copy)
    pins.write_text(pins.read_text().replace('cadquery==', 'cadquery==9'))
    assert f'{S.PINS}#cad' in S.changed(now, copy)


def test_a_half_edited_file_is_a_change_not_a_crash(copy):
    (copy / 'slim/thumb.py').write_text('def broken(:\n')
    assert 'slim/thumb.py' in S.changed(S.table(), copy)


def test_the_audit_does_not_depend_on_itself():
    names = S.files()
    for own in ('motion_guard.py', 'motion_audit.py', 'motion_inventory.json', 'motion_allowlist.json'):
        assert f'slim/architecture/{own}' not in names
    assert not any('test' in n or n.startswith(('slim/reach/', 'qualification/')) for n in names)


def test_roots_are_what_a_plate_build_loads():
    pytest.importorskip('cadquery')
    from slim import assembly
    names = {f'slim.{m}' for m in (*assembly.selection('mechanical'), *assembly.FASTENERS.values())}
    assert names <= set(S.ROOTS)


def _manifest_extra(monkeypatch, variant, **kwargs):
    from slim import assembly, export
    seen = {}

    def write(out, variant, modules, pose, *, project, **rest):
        monkeypatch.setattr(assembly, 'check', lambda parts, modules: ['kept'])
        if project.check is not None and project is not export.SLIM:
            assert project.check([], modules) == ['kept']
        seen.update(project.extra)
        return seen
    monkeypatch.setattr(export, 'write', write)
    export.export('unused', variant, **kwargs)
    return json.loads(json.dumps(seen))


def test_full_plate_exports_name_their_sources(monkeypatch):
    pytest.importorskip('cadquery')
    from slim import export
    assert _manifest_extra(monkeypatch, 'mechanical')['sources_sha256'] == S.table()
    assert _manifest_extra(monkeypatch, 'mechanical', modules='all')['sources_sha256'] == S.table()
    assert 'sources_sha256' not in _manifest_extra(monkeypatch, 'mechanical', modules='palm')
    assert 'sources_sha256' not in _manifest_extra(monkeypatch, 'mechanism')
    assert 'sources_sha256' not in export.SLIM.extra
    monkeypatch.setitem(export._LOADED, 'slim/palm.py', '0')       # edited while the build ran
    assert _manifest_extra(monkeypatch, 'mechanical')['sources_sha256'] is None


def test_pin_refuses_exports_without_matching_sources(tmp_path):
    from slim.architecture import motion_audit
    before = motion_audit.G.INVENTORY.read_bytes()
    for built, error in ((None, 'does not name its source files'), ({'slim/palm.py': '0'}, 'changed since the export')):
        (tmp_path / 'manifest.json').write_text(json.dumps(dict(sources_sha256=built)))
        with pytest.raises(SystemExit, match=error):
            motion_audit.pin(tmp_path)
    assert motion_audit.G.INVENTORY.read_bytes() == before


def test_pin_refuses_a_build_that_reads_an_unlisted_file(monkeypatch, tmp_path):
    pytest.importorskip('cadquery')
    from slim import assembly
    from slim.architecture import motion_audit
    monkeypatch.setattr(motion_audit, 'sys', type('Sys', (), dict(
        modules={}, addaudithook=staticmethod(motion_audit.sys.addaudithook))))

    def build(name):
        def collect(variant):
            (S.PROJECT / name).read_bytes()
            return ['part']
        monkeypatch.setattr(assembly, 'collect', collect)
        return motion_audit._collect(tmp_path)
    assert build('slim/wiring/shapes.npz') == ['part']
    with pytest.raises(SystemExit, match='README.md'):
        build('README.md')


def test_the_files_pin_leaves_out_cannot_change_a_wire_or_a_version(monkeypatch, tmp_path):
    """motion_audit.CHECKED_ONLY: one is listed under another name, the other can only stop a build."""
    from slim.architecture import motion_audit
    from slim.wiring import shapes
    assert motion_audit.CHECKED_ONLY == ('requirements.txt', 'slim/wiring/summary.json')
    assert 'requirements.txt#cad' in S.table()
    readers = [n for n in S.files() if n.endswith('.py') and 'requirements.txt' in (S.PROJECT / n).read_text()]
    assert readers == ['slim/architecture/motion_sources.py']
    readers = [n for n in S.files() if n.endswith('.py') and 'SUMMARY' in (S.PROJECT / n).read_text()]
    assert readers == ['slim/wiring/shapes.py', 'slim/wiring/simulate.py']      # simulate writes it, and is no builder
    monkeypatch.setattr(shapes, 'SUMMARY', tmp_path / 'summary.json')
    fresh, meta = shapes._data.__wrapped__, json.loads((S.PROJECT / 'slim/wiring/summary.json').read_text())
    want = fresh()                                                             # without the file at all
    gate = {k: meta[k] for k in ('stamp', 'sources', 'solver')}
    for text, ok in ((gate, True), (gate | dict(crossings='x', fixed='y'), True), (gate | dict(stamp='0'), False)):
        shapes.SUMMARY.write_text(json.dumps(text))
        if ok:
            got = fresh()
            assert set(got) == set(want) and all((got[k] == want[k]).all() for k in want)
        else:
            with pytest.raises(RuntimeError, match='stale'):
                fresh()
