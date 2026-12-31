"""Immutable historical observations. No archived curve is solved with current hardware."""
import csv
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pytest

from verification.cmc_equilibrium import audit, current, solve as S

HERE = Path(__file__).resolve().parent
FILES = {
    'results.json': 'e64c2c198cedf45608e33f9f984359a82034bf3f5f6c4f161907d1102c98d41f',
    'travel.csv': 'da63deea26963ffb7e951a2a1857a9b2b7c08bca58af2f3a23b9e1fdbb02485a',
    'shapes65.npz': '9f8880f4ea91e690353353a5b8dde023819c077eca2073e6a052fb2250e1c21b',
}


@pytest.fixture(scope='module')
def archive():
    for name, digest in FILES.items():
        assert sha256((HERE / name).read_bytes()).hexdigest() == digest, name
    results = json.loads((HERE / 'results.json').read_text())
    assert results['base'] == '0404b41c32f5232c2d9801a32957a729f668460e'
    assert results['wire']['cut_lengths_free_mm'] == [33.7, 33.85, 34.01, 34.2]
    sources = results['sources']
    assert sources['slim/wiring/shapes.npz'] == results['audit_release']['shapes_sha256']
    for name in ('slim/architecture/profile.json', 'slim/wiring/routes.py', 'slim/wiring/shapes.npz'):
        assert sources[name] != current.PINS[name]
    # Curvature and distances depend only on the stored node arrays.
    assert sources['slim/wiring/rod.py'] == current.PINS['slim/wiring/rod.py']
    with (HERE / 'travel.csv').open(newline='') as f:
        travel = list(csv.DictReader(f))
    with np.load(HERE / 'shapes65.npz', allow_pickle=False) as z:
        return results, travel, dict(z)


def test_archived_audit_still_refuses_the_unsettled_release(archive):
    results, travel, _ = archive
    assert len(results['sweeps']) == 12
    assert all(r['angles'] == r['settled'] == 33 for r in results['sweeps'])
    assert len(travel) == 396 and max(float(r['leftover_force']) for r in travel) <= 1e-5
    assert not results['audit_route168']['refused']
    report = results['audit_release']
    rows = report['rows']
    assert report['planes'] and len(rows) == 11
    assert rows[5]['q'] == 25 and rows[5]['moved'] > 4 and not rows[5]['at_rest']
    assert rows[-1]['q'] == 65 and rows[-1]['moved'] < audit.REST and rows[-1]['at_rest']
    assert all(r['at_rest'] == (r['settled'] and r['moved'] < audit.REST) for r in rows)
    refused = audit.verdict(rows, {r['q']: r['from_study'] for r in rows})
    # results.json rounds to four significant figures after formatting the verdict text.
    assert len(refused) == len(report['refused']) == 14
    assert [v.split(',')[0] for v in refused] == [v.split(',')[0] for v in report['refused']]


def test_archived_alternate_branch_and_plane_witness(archive):
    results, travel, shapes = archive
    first, second, held = (shapes[key] for key in ('first', 'second', 'held'))
    witness = results['second_shape_65']
    assert S.radius(first)['R'] == pytest.approx(witness['first']['R'], abs=.0005)
    assert S.radius(second)['R'] == pytest.approx(witness['second']['R'], abs=.0005)
    assert S.radius(second)['R'] < S.radius(first)['R'] - .2
    assert S.distance(first, second) == pytest.approx(witness['apart_mm'], abs=.00005)
    distance = S.distance(S.resample(first, 120), S.resample(second, 120))
    assert distance > audit.JUMP and 'another shape' in audit.verdict([], {65.: distance})[0]
    assert min(witness['past_zone_first'], witness['past_zone_second']) > .5
    [wall] = [r for r in travel if (r['planes'], r['nodes'], r['path'], r['deg']) == ('1', '44', 'up', '65')]
    assert S.radius(held)['R'] == pytest.approx(float(wall['radius_mm']), abs=.0005)
    assert float(wall['past_zone_mm']) == pytest.approx(-.4, abs=.01)
    assert float(wall['past_zone_mm']) + .4 == pytest.approx(0., abs=.01)


def test_archived_fixtures_are_refused_before_any_live_relaxation(archive):
    current.bank()
    _, _, shapes = archive
    assert set(shapes) == {'first', 'second', 'held'}
    for x in shapes.values():
        assert current.pin_error(x, 65.) > 10.
        with pytest.raises(ValueError, match='clamps alone'):
            current.station(65., x)
