"""Partition an interrupted native verification by complete registered routes.

Prepare only after the single verifier has exited. Each worker calls the same
native audit with a separate output directory. The table, contacts and CAD
cache stay read-only. This program starts no worker processes itself.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import reach_bodies as B
import audit
import reach
import report

HERE = Path(__file__).resolve().parent
REV = 'full_plate'
require = report.check


def fingerprint(data):
    return sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def part_name(k, n):
    return f'verify-{k}of{n}.json'


def registration(a):
    from slim import profile as P
    cache = a.work/'cache'/REV
    rec = report.read(cache/'bodies.json')
    sources = B.source_hashes(a.root)
    key = fingerprint([sources, B.LINEAR, B.ANGULAR, Path(B.__file__).read_text()])
    require(rec['key'] == key and rec['source_sha256'] == sources and rec['revision'] == REV,
            'changed native cache or CAD sources')
    method = reach.code_hash()
    table = reach.audit_table(SimpleNamespace(record=rec,P=P), a, None)
    require(len(table['paths']) == len({p['id'] for p in table['paths']}) == 44, 'incorrect paths')
    require(report.encode(report.register(P,table),False) == a.contacts.read_bytes(), 'stale contact register')
    baseline = dict(rec, code_sha256=method)
    require(report.read(a.work/REV/'geometry.json') == baseline, 'prior audit used another method')
    files = [a.table, a.contacts, HERE/'audit.py', HERE/'shards.py', cache/'bodies.json', cache/'mesh.npz']
    hashes = {p.name: report.digest(p.read_bytes()) for p in files}
    expected = {p['id']: fingerprint([rec,method,p]) for p in table['paths']}
    record = dict(geometry_key=key, code_sha256=method, files=hashes, parts=a.parts,
                  routes=[dict(id=k,inputs_sha256=v,part=i % a.parts+1) for i,(k,v) in enumerate(expected.items())])
    return record, baseline


def validated(rows, allowed, full=False):
    """Return rows in canonical form without changing any native verdict."""
    mapping = {r['id']:r for r in rows}
    require(len(mapping) == len(rows) and set(mapping) <= set(allowed), 'duplicate or foreign route')
    if full:
        require(set(mapping) == set(allowed), 'incomplete worker')
    for name,r in mapping.items():
        require(r['inputs_sha256'] == allowed[name], 'stale route '+name)
        require(type(r['ok']) is bool and set(r['lag']['signed']) == {'thumb_lags','fingers_lag'}
                and r['lag']['out_of_step'] == .1, 'incomplete native evidence '+name)
        start,end = name.split('>')
        require(('touchdown' in r) == end.startswith('contact_')
                and ('reverse_touchdown' in r) == start.startswith('contact_'), 'missing contact '+name)
    return mapping


def main(a):
    a.root = B.use_root(a.root)
    a.work = a.work.resolve()
    jobs = a.work/'shards'
    plan = jobs/'plan.json'
    initial = a.work/REV/part_name(1,1)
    require(2 <= a.parts <= 44, 'use a valid partition')
    doc, geometry = registration(a)
    ids = {r['id']:r['inputs_sha256'] for r in doc['routes']}
    prior = validated(report.read(initial), ids)
    doc['checkpoint_sha256'] = report.digest(initial.read_bytes())
    doc['prior_ids'] = list(prior)
    def subset(k):
        return {r['id']:r['inputs_sha256'] for r in doc['routes'] if r['part'] == k}
    def directory(k):
        return jobs/str(k)
    def output(k):
        return directory(k)/REV/part_name(k,a.parts)
    if a.command == 'prepare':
        require(not jobs.exists(), 'existing partition, continue its unfinished workers')
        jobs.mkdir()
        for k in range(1,a.parts+1):
            directory(k).mkdir()
            (directory(k)/'cache').symlink_to((a.work/'cache').resolve(),target_is_directory=True)
            done = [prior[i] for i in subset(k) if i in prior]
            reach.save(directory(k)/REV/'geometry.json', geometry)
            reach.save(output(k), done)
            print(k,'resume',len(done),'new',len(subset(k))-len(done))
        reach.save(plan,doc)
        return 0
    require(report.read(plan) == doc, 'registered sources or original checkpoint changed')
    if a.command == 'run':
        k = a.part
        require(k and 1 <= k <= a.parts, 'choose a worker number')
        require((directory(k)/'cache').resolve() == (a.work/'cache').resolve(), 'foreign cache')
        own = subset(k)
        partial = validated(report.read(output(k)),own)
        require(all(prior[i] == partial.get(i) for i in own if i in prior), 'lost or changed prior row')
        if len(partial) == len(own):
            print('Worker already complete',k)
            return int(any(not r['ok'] for r in partial.values()))
        args = SimpleNamespace(root=a.root, work=directory(k), table=a.table, contacts=a.contacts, revision=REV,
                               steps=['verify'], part=f'{k}/{a.parts}', resume=True)
        return audit.run(args)
    rows = {}
    for k in range(1,a.parts+1):
        require(report.read(directory(k)/REV/'geometry.json') == geometry, 'changed worker geometry')
        complete = validated(report.read(output(k)),subset(k),full=True)
        require(not rows.keys() & complete.keys(), 'overlapping worker outputs')
        rows.update(complete)
    require(rows.keys() == ids.keys() and all(rows[i] == r for i,r in prior.items()), 'lost or replaced result')
    ordered = [rows[i] for i in ids]
    reach.save(jobs/'initial.json',list(prior.values()))
    reach.save(initial,ordered)
    print(len(ordered),'complete, held', [r['id'] for r in ordered if not r['ok']])
    return int(any(not r['ok'] for r in ordered))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=('prepare','run','collect'))
    parser.add_argument('--root',type=Path,default=HERE.parents[1])
    parser.add_argument('--work',type=Path,required=True)
    parser.add_argument('--table',type=Path,default=HERE/'results/waypoints.json')
    parser.add_argument('--contacts',type=Path,default=HERE/'results/contacts.json')
    parser.add_argument('--parts',type=int,required=True)
    parser.add_argument('--part',type=int)
    raise SystemExit(main(parser.parse_args()))
