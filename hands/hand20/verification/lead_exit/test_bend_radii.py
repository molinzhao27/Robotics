"""The bend radii this check reports come from the released route, and the docs quote them correctly."""
import csv
import json
import re
from pathlib import Path

import pytest

np = pytest.importorskip('numpy')
for module in ('cadquery', 'fcl', 'trimesh'):
    pytest.importorskip(module)

from slim.electronics import _arcs
from slim.wiring import shapes
from verification.lead_exit.analyze import released_bend_radii

ROOT = Path(__file__).resolve().parents[2]
SUMMARY = json.loads((ROOT / 'slim/wiring/summary.json').read_text(encoding='utf8'))
WIRING = (ROOT / 'slim/docs/wiring.md').read_text(encoding='utf8')
LOOM = (ROOT / 'docs/evidence/research/loom.md').read_text(encoding='utf8')
# A 4x figure presented as a published fixed-bend floor, alone or as the start of a range.
FLOOR = re.compile(r'(?:floor|limit)s?\s*\(?`?4\s?[×x]|4\s?[×x]`?[^.|]{0,25}(?:fixed|install)[^.|]{0,12}(?:floor|limit)', re.I)


@pytest.fixture(scope='module')
def radii():
    return released_bend_radii(SUMMARY)


def test_radii_agree_with_the_fabricator_schedule(radii):
    with (ROOT / 'electronics/fabricator_schedule.csv').open(encoding='utf8') as f:
        rows = [r for r in csv.DictReader(f) if re.fullmatch(r'B\d-S[01]', r['span'])]
    assert len(rows) == 10
    for key, column in (('solver_header_fan_and_palm', 'solver_Rc_mm'), ('exported_arcs', 'exported_arc_Rc_mm'),
                        ('stored_nodes', 'stored_point_Rc_mm')):
        assert radii['static_mm'][key] == pytest.approx(min(float(r[column]) for r in rows), abs=.006), key
    assert radii['static_binding_mm'] == pytest.approx(min(float(r['min_Rc_mm']) for r in rows), abs=.006)


def test_header_fan_alone_is_not_the_floor(radii):
    static = radii['static_mm']
    assert radii['static_binding_mm'] == static['stored_nodes'] < static['exported_arcs'] < static['solver_header_fan_and_palm']
    assert radii['moving_binding_mm'] == min(radii['moving_mm'].values())


def test_a_tighter_wire_lowers_the_floor(monkeypatch):
    """Control. One feed becomes an arc of known radius, while summary.json stays as released."""
    lines, a = shapes.world('neutral'), np.linspace(0, np.pi / 2, 60)
    arc = 1.5 * np.stack((0 * a, np.sin(a), np.cos(a)), 1)
    monkeypatch.setattr(shapes, 'world', lambda p='neutral': {**lines, 'loom_j3': np.stack([arc] * 4)})
    got = released_bend_radii(SUMMARY)
    assert got['static_mm']['stored_nodes'] == pytest.approx(1.5, rel=.002)
    assert got['static_mm']['exported_arcs'] == pytest.approx(1.5, rel=.05)
    assert got['static_binding_mm'] < 1.51


def test_wiring_doc_names_the_binding_reading(radii):
    note = WIRING.split('**Static wrist radius caveat:**')[1].split('\n- ')[0]
    row = {k: next(l for l in note.splitlines() if l.strip().startswith(f'| {k}')) for k in
           ('Stored nodes (binding)', 'Exported CAD', '`summary.json`')}
    for label, key in zip(row, ('stored_nodes', 'exported_arcs', 'solver_header_fan_and_palm')):
        r = radii['static_mm'][key]
        assert f'{r:.2f} mm' in row[label], label
        assert f"{(r - SUMMARY['wire_od'] / 2) / SUMMARY['wire_od']:.1f}×" in row[label], label
    assert f"Use `{radii['static_binding_mm']:.2f} mm`" in note and 'HOLD' in note


def test_wiring_doc_holds_the_moving_radii(radii):
    note = WIRING.split('### Moving Joint Crossings')[1].split('\n- ')[0]
    assert 'HOLD' in note
    rows = re.findall(r'^\| `(\w+)` \| `([\d.]+) mm` \| \**`([\d.]+) mm`\** \| \**`([\d.]+)×`', note, re.M)
    assert len(rows) == 5
    od = SUMMARY['wire_od']
    for name, solver, exported, ratio in rows:
        r = min(e.radius() for x in shapes._data()[f'{name}.nodes'] for w in shapes._tails(x)
                for e in _arcs(w)[0].Edges() if e.geomType() == 'CIRCLE')
        assert float(solver) == pytest.approx(SUMMARY['crossings'][name]['min_radius'], abs=.006), name
        assert float(exported) == pytest.approx(r, abs=.006), name
        assert float(ratio) == pytest.approx((r - od / 2) / od, abs=.06), name
    worst = f"{radii['moving_mm']['exported_arcs']:.2f} mm"
    assert worst in note and worst in LOOM


def test_docs_do_not_present_4x_as_a_published_floor():
    assert not FLOOR.search(WIRING) and not FLOOR.search(LOOM)
    assert FLOOR.search('at or below fixed-install floors (`4×–7× d`) and far below')
    assert FLOOR.search("OKI's `4×` fixed floor")
