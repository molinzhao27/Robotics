"""Pin the audited export and recheck the published staged moves with `motion_guard`.

Run from the HAND20 root in a process that has CadQuery and python-fcl, one thread:

    python -m slim.build --variant mechanical --out EXPORT
    python -m slim.architecture.motion_audit pin EXPORT      # after any geometry change
    python -m slim.architecture.motion_audit run EXPORT --work DIR
    python -m slim.architecture.motion_audit write EXPORT --work DIR

`run` keeps one small file per joint and move in DIR, so it can stop and resume.
`write` refuses unless all twenty hinges are clear and every published move has a result.
Nothing here changes geometry, poses or `slim.reach`.

The export names every file it was built from (`motion_sources`). `pin` keeps those hashes. After an
edit to any of them all three steps and `motion_guard` refuse, so finish CAD, wires and poses first,
then export, pin, run and write from the same files. Waypoints may still change after `pin`, up to
`run`. The two JSON files written here are not on the list, so writing them does not undo the audit.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import os
import re
import sys
import time

import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.architecture import motion_sources


def _kind(part):
    """Identical purchased parts share one measurement."""
    joint = next((j for j in P.JOINTS if f'{j}_' in f'{part.name}_'), None)
    if joint and part.process in ('buy', 'reference'):
        return re.sub(r'_\d$', '', part.name.replace(joint, '@'))
    return part.name


def mesh_error(shape, triangles):
    """Largest distance from sampled triangle centres to the exact surface, in mm."""
    import cadquery as cq
    from OCP.BRep import BRep_Builder
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.TopoDS import TopoDS_Compound
    a, b, c = triangles.transpose(1, 0, 2)
    order = np.argsort(-np.linalg.norm(np.cross(b - a, c - a), axis=1), kind='stable')
    pick = np.unique(np.r_[order[:50], order[50::max(1, len(order) // 70)]])
    shell, make = TopoDS_Compound(), BRep_Builder()
    make.MakeCompound(shell)                         # shells, so a point inside still measures
    for s in shape.Shells():
        make.Add(shell, s.wrapped)
    return max(BRepExtrema_DistShapeShape(cq.Vertex.makeVertex(*x).wrapped, shell).Value()
               for x in triangles[pick].mean(1))


# Read during a build, but no shape can depend on them. A test holds both statements.
# requirements.txt is read by motion_sources only, which lists its CAD versions as `requirements.txt#cad`.
# slim.wiring.shapes compares summary.json with the wire stamp and stops on a difference. It uses no number of it.
CHECKED_ONLY = ('requirements.txt', 'slim/wiring/summary.json')
OWN = ('slim/architecture/motion_audit.py', 'slim/architecture/motion_guard.py', 'slim/architecture/__init__.py')


def _project_files(paths, root=motion_sources.PROJECT):
    """The files of this project among `paths`, relative to it. Compiled copies and folders are left out."""
    out = set()
    for p in paths:
        p = Path(p).resolve()
        if p.is_relative_to(root) and p.is_file() and '__pycache__' not in p.parts:
            out.add(p.relative_to(root).as_posix())
    return out


def _collect(export: Path):
    """Build every part, and refuse if the build read a project file that `motion_sources` misses."""
    opened, active = set(), [True]

    def watch(event, args):                      # an audit hook cannot be removed, only silenced
        if active[0] and event == 'open' and isinstance(args[0], (str, os.PathLike)):
            opened.add(os.path.abspath(os.fspath(args[0])))
    sys.addaudithook(watch)
    from slim import assembly
    from slim import export as _                 # noqa: F401  the module that wrote the manifest
    parts = assembly.collect('mechanical')
    active[0] = False
    loaded = {m.__file__ for m in list(sys.modules.values()) if getattr(m, '__file__', None)}
    away = _project_files(p for p in opened if Path(p).is_relative_to(export.resolve()))
    missed = _project_files(opened | loaded) - away - set(motion_sources.files()) - {*OWN, *CHECKED_ONLY}
    if missed:
        raise SystemExit(f'the build reads files that motion_sources does not list: {sorted(missed)}')
    return parts


def pin(export: Path):
    """Record every part and measure how far its mesh sits from the CAD built right now."""
    manifest = json.loads((export / 'manifest.json').read_text())
    built = manifest.get('sources_sha256')
    if not built:
        raise SystemExit('the export does not name its source files, or one changed while it was built. Export again')
    if motion_sources.changed(built):
        raise SystemExit(f'source files changed since the export: {motion_sources.changed(built)}. Export again')
    if manifest['skeleton_sha256'] != G.profile_sha() or manifest['errors'] or manifest['diagnostic']:
        raise SystemExit('export is stale or incomplete')
    rows, worst = {p['name']: p for p in manifest['parts']}, {}
    parts = _collect(export)
    if {p.name for p in parts} != set(rows):
        raise SystemExit('export and current builders hold different parts')
    kinds = {}
    for part in parts:
        if part.meta.get('role') == 'loom':
            continue                                 # motion_guard compares these itself
        kind = _kind(part)
        if kind not in kinds:
            m = rows[part.name]
            T = np.array(m['world_from_stl'])
            kinds[kind] = mesh_error(part.shape, G._stl(export / m['stl'], m['stl_sha256']) @ T[:3, :3].T + T[:3, 3])
        if kinds[kind] * 1.1 > G.MESH:               # sampled, so keep a tenth in hand
            worst[part.name] = round(kinds[kind] * 1.1, 4)
    data = dict(schema=G.PIN_SCHEMA, skeleton_sha256=G.profile_sha(), variant='mechanical',
                note='Exact meshes the motion audit used. Regenerate with motion_audit pin, then audit.',
                sources_sha256=built,
                columns=['link', 'group', 'pose_mode', 'role', 'stl_sha256'],
                mesh_allowance_mm=worst, parts=dict(sorted(G.inventory(manifest).items())))
    if motion_sources.changed(built):
        raise SystemExit('source files changed while pinning, nothing written')
    body = ',\n'.join(f'  {json.dumps(k)}: {json.dumps(v)}' for k, v in data.pop('parts').items())
    head = json.dumps(data, indent=1)[:-2]
    G.INVENTORY.write_text(f'{head},\n "parts": {{\n{body}\n }}\n}}\n')
    print(f'{len(rows)} parts pinned, {len(kinds)} distinct shapes measured, allowances above {G.MESH}: {worst}')


def check_table(table):
    """Refuse a waypoint table that does not belong to the poses of this profile.

    Waypoints are only a proposal here. Every leg is checked again on the audited meshes, and a gap or
    verdict that came with the table is never read. What must fit are the ends: all of them, with
    `+fan`, where only the four finger spreads may differ from the named pose.
    """
    if table.get('schema') != 'slim.reach.waypoints/1' or list(table.get('joints', ())) != list(P.JOINTS):
        raise SystemExit('not a slim.reach table. A seed or a proxy result cannot be audited as it is')
    bad, seen, ids = set(), {}, [r['id'] for r in table['paths']]
    if len(set(ids)) != len(ids):
        bad.add('a path is listed twice')
    for row in table['paths']:
        W = row['waypoints']
        if [W[0]['name'], W[-1]['name']] != row['id'].split('>') or len(W) < 2:
            bad.add(f"{row['id']}: first and last waypoint are not its ends")
        for i, w in enumerate(W):
            name, q = w['name'], dict(zip(P.JOINTS, w['q_deg'], strict=True))
            pose = name.removesuffix('+fan').replace('contact_', 'pinch_')
            if name.startswith(('via', 'pregrasp_')) and 0 < i < len(W) - 1:
                continue
            if pose not in P.POSES:
                bad.add(f"{row['id']}: {name} is not a pose of the profile")
                continue
            spread = {f'{f}_spread' for f in P.FINGERS} if name.endswith('+fan') else set()
            off = [j for j in P.JOINTS if j not in spread and abs(q[j] - P.POSES[pose][j]) > 1e-6]
            if off:
                bad.add(f'{name} differs from the profile at {off[0]}')
            if max(abs(q[j] - v) for j, v in seen.setdefault(name, q).items()) > 1e-6:
                bad.add(f'{name} has two sets of angles')
    if bad:
        raise SystemExit(f"waypoints do not fit this profile: {'; '.join(sorted(bad)[:8])}. Solve slim.reach again")


def _moves():
    from slim import reach
    table = reach.load_table()
    check_table(table)
    for name in reach.list_paths(table):
        row = next(r for r in table['paths'] if r['id'] == name)
        ends = [e.removesuffix('+fan') for e in name.split('>')]
        meets = [e.removeprefix('contact_') if e.startswith('contact_') else None for e in ends]
        yield name, row, [dict(zip(P.JOINTS, w['q_deg'], strict=True)) for w in row['waypoints']], meets


def _tight(legs):
    out = {}
    for i, leg in enumerate(legs, 1):
        for kind, v in leg['tight'].items():
            if kind not in out or v['gap_mm'] < out[kind]['gap_mm']:
                out[kind] = dict(v, pair=list(v['pair']), leg=i)
    return out


def _stored(file: Path, **want):
    """A result kept in the work folder, or None if it is absent or belongs to other inputs."""
    if not file.exists():
        return None
    data = json.loads(file.read_text())
    return data if all(data.get(k) == v for k, v in want.items()) else None


def run(export: Path, work: Path, seconds: float):
    began, g = time.time(), G.Guard(export)
    work = work / g.method_sha256[:16]
    work.mkdir(parents=True, exist_ok=True)
    for joint in g.single:
        file = work / f'hinge_{joint}.json'
        if _stored(file, method_sha256=g.method_sha256) is None:
            if time.time() - began > seconds:
                return print('time is up, run again to go on')
            file.write_text(json.dumps(dict(g.sweep_hinge(joint), method_sha256=g.method_sha256)))
            print(joint, json.loads(file.read_text())['state'], round(time.time() - began), 's', flush=True)
    g._hinges = {j: json.loads((work / f'hinge_{j}.json').read_text()) for j in g.single}
    for name, row, poses, meets in _moves():
        file = work / f"move_{name.replace('>', '_to_')}.json"
        same = dict(method_sha256=g.method_sha256, waypoints_sha256=G._waypoint_sha(row), meets=meets)
        if _stored(file, **same) is not None:
            continue
        if time.time() - began > seconds:
            return print('time is up, run again to go on')
        r = g.check(poses, start_meets=meets[0], goal_meets=meets[1])
        file.write_text(json.dumps(dict(
            verdict=r.verdict, cause=r.cause, reasons=list(r.reasons), **same,
            samples=sum(leg['samples'] for leg in r.legs), smallest_sampled_gap=_tight(r.legs))))
        print(name, r.verdict, *r.reasons, round(time.time() - began), 's', flush=True)
    print('done')


def write(export: Path, work: Path):
    g = G.Guard(export)
    work = work / g.method_sha256[:16]
    mine = dict(method_sha256=g.method_sha256)
    hinges = {j: _stored(work / f'hinge_{j}.json', **mine) for j in sorted(g.single)}
    if None in hinges.values():
        raise SystemExit('a hinge result is missing or belongs to another export, run again')
    bad = [j for j, r in hinges.items() if r['state'] != 'clear']
    if bad or len(hinges) != 20:
        raise SystemExit(f'hinges not clear: {bad}')
    moves = {}
    for name, row, _, meets in _moves():
        moves[name] = _stored(work / f"move_{name.replace('>', '_to_')}.json",
                              **mine, waypoints_sha256=G._waypoint_sha(row), meets=meets)
        if moves[name] is None:
            raise SystemExit(f'{name}: no result for these waypoints on this export, run again')
    G.pinned()                                       # sources may have changed while this ran
    data = dict(schema=G.ALLOW_SCHEMA, skeleton_sha256=G.profile_sha(), inventory_sha256=G._sha(G.pinned()),
                scene_sha256=g.scene_sha256, method_sha256=g.method_sha256, parts=len(g.parts),
                rule='Straight joint-space legs between the listed slim.reach waypoints, in order or exactly '
                     'reversed. Nominal geometry only. Not a time law and not a motor approval.',
                required_gap_mm=G.NEED, evidence=G.EVIDENCE, not_checked=list(G.LIMITS), hinges=hinges, moves=moves)
    G.ALLOWLIST.write_text(json.dumps(data, indent=1) + '\n')
    print(len(moves), 'moves,', sum(m['verdict'] == 'clear' for m in moves.values()), 'clear')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', choices=('pin', 'run', 'write'))
    p.add_argument('export', type=Path)
    p.add_argument('--work', type=Path, help='scratch folder outside the repository')
    p.add_argument('--seconds', type=float, default=1e9, help='stop starting new work after this long')
    a = p.parse_args()
    if a.step == 'pin':
        return pin(a.export)
    if a.work is None:
        p.error('--work is needed')
    run(a.export, a.work, a.seconds) if a.step == 'run' else write(a.export, a.work)


if __name__ == '__main__':
    main()
