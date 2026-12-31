"""Motion audit of the 416-part working hand. Its own export, pin, sweeps and list, nothing from Plate.

Run from hands/hand20 in a process that has CadQuery and python-fcl, one thread:

    python -m tools.working_hand.motion pin HAND --bare B --bare-sha256 HEX --plate P --plate-sha256 HEX
    python -m tools.working_hand.motion run HAND --work DIR        # can stop and resume
    python -m tools.working_hand.motion write HAND --work DIR

HAND is a neutral export of `tools.working_hand build`, B and P are its two parents. `pin` proves HAND
against them, builds the 416 parts again from the live CAD and measures every mesh. `run` and `write` need
HAND alone, because the pin names its one manifest.

The method is that of `slim.architecture.motion_guard`, unchanged: the same gaps, sweeps, moving wires, 2.2 mm
curl rule and 44 published paths. All 20 hinges and all 44 paths are run on these 416 solids, the four short
guard screws included. No result of the 443-part Plate hand or the 412-part bare hand is read, and this list is
never one for them.

A clear result is a sampled check of nominal geometry. It is not a physical test and not a motor approval.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import time

import numpy as np

from slim import mechanical_digits, profile as P
from slim.architecture import motion_audit as A, motion_guard as G, motion_sources
from tools.tip_study.core import BARE_GUARD_SCREW_SPEC, GUARD_SCREW_IDS, _matches_guard_spec
from tools.working_hand import core

HERE = Path(__file__).resolve().parent
INVENTORY, ALLOWLIST = HERE / 'motion_inventory.json', HERE / 'motion_allowlist.json'
PIN_SCHEMA, ALLOW_SCHEMA = 'hand20.working_hand.motion_inventory.v1', 'hand20.working_hand.motion_allowlist.v1'
COLUMNS = ['link', 'group', 'pose_mode', 'role', 'stl_sha256', 'process', 'material', 'sku']
LIMITS = (*(x for x in G.LIMITS if not x.startswith('Only the Plate cover')),
          'Only the 416-part working hand: the bare mechanism with four fingertip cups. No nail, panel, clamp, '
          'shield or skin is covered.')


def _files_changed(recorded) -> list[str]:
    return sorted(k for k, v in recorded.items() if motion_sources.file_sha(motion_sources.PROJECT / k) != v)


def inventory(manifest) -> dict:
    rows = G.inventory(manifest)
    return {p['name']: [*rows[p['name']], p['process'], p['material'], p['sku']] for p in manifest['parts']}


def identity_errors(m) -> list[str]:
    """Is this the complete neutral working hand of this checkout? Nothing here falls back to another variant."""
    if m.get('variant') != core.VARIANT:
        return [f"variant is {m.get('variant')!r}, not {core.VARIANT!r}"]
    want = core._head(core.VARIANT, 'neutral')
    want.pop('not_checked')                          # the working hand has a longer list of its own
    errors = [f'{k} is not that of a complete neutral working hand of this checkout'
              for k, v in want.items() if not core._same(m.get(k), v)]
    if m.get('motion') != core.MOTION or 'sources_sha256' in m:
        errors.append('motion policy differs, or the export carries the source table of a Plate hand')
    rows = {p['name']: p for p in m['parts']}
    if len(rows) != len(m['parts']):
        errors.append('a part name is repeated')
    if core.part_ids([p for p in m['parts'] if p['name'] not in core.CUPS]) != core.PART_IDS['mechanism']:
        errors.append('the parts besides the four cups are not the known bare hand')
    for name, link in core.CUPS.items():
        p = rows.get(name, {})
        if (p.get('link'), p.get('process'), p.get('material')) != (
                link, mechanical_digits.CUP_PROCESS, mechanical_digits.CUP_MATERIAL):
            errors.append(f'{name}: not the declared cast cup on {link}')
    errors += [f'{n}: not the short bare guard screw' for n in GUARD_SCREW_IDS
               if not _matches_guard_spec(rows.get(n, {}), BARE_GUARD_SCREW_SPEC)]
    return errors


def pinned() -> dict:
    """The one audited working hand. Raises unless every file behind it is still the audited one."""
    try:
        data = json.loads(INVENTORY.read_text())
    except OSError as exc:
        raise G.SceneError('the working hand has no motion inventory, pin and audit it') from exc
    if data.get('schema') != PIN_SCHEMA or data.get('variant') != core.VARIANT:
        raise G.SceneError(f"not an inventory of the working hand: {data.get('schema')!r}")
    if data['skeleton_sha256'] != G.profile_sha():
        raise G.SceneError('inventory was pinned for another skeleton, pin and audit again')
    if not data['sources_sha256'] or not data['working_files_sha256']:
        raise G.SceneError('inventory does not name its source files')
    stale = motion_sources.changed(data['sources_sha256']) + _files_changed(data['working_files_sha256'])
    if stale:
        raise G.SceneError(f'{len(stale)} source files changed since the audit: {G._names(stale)}. '
                           'Export, pin and audit again')
    return data


def _method_sha(scene: str, data) -> str:
    """The method of motion_guard, bound to this variant, manifest and file. Never equal to one of Plate."""
    return G._sha([ALLOW_SCHEMA, G._method_sha(scene, data), data['manifest_sha256'], data['working_files_sha256'],
                   motion_sources.file_sha(Path(__file__))])


def allowlist() -> dict:
    """The list written for this hand, or SceneError. The list of the Plate hand is never read."""
    try:
        data = json.loads(ALLOWLIST.read_text())
    except OSError as exc:
        raise G.SceneError('the working hand has no motion allowlist, run its audit') from exc
    if data.get('schema') != ALLOW_SCHEMA or data.get('variant') != core.VARIANT:
        raise G.SceneError(f"not an allowlist of the working hand: {data.get('schema')!r}")
    now = pinned()
    if data['inventory_sha256'] != G._sha(now):
        raise G.SceneError('allowlist was made for another export, run the audit again')
    if data['method_sha256'] != _method_sha(data['scene_sha256'], now):
        raise G.SceneError('allowlist was made with other gaps or another method, run the audit again')
    from slim.reach import paths
    for row in paths.load_table(verify_endpoints=False)['paths']:
        entry = data['moves'].get(row['id'])
        if entry and entry['verdict'] == 'clear' and entry['waypoints_sha256'] == G._waypoint_sha(row):
            why = G._plate_refusal(tuple(tuple(w['q_deg']) for w in row['waypoints']))
            if why:
                raise G.SceneError(f"allowlist calls {row['id']} clear, but {why}")
    return data


def staged_move(start: str, end: str, *, fan: str = 'slim') -> dict:
    """A `slim.reach` path, only if it was checked clear on the working hand. See motion_guard.staged_move."""
    from slim import reach
    listed, row = allowlist()['moves'], reach.get_path(start, end, fan=fan)
    stored = '>'.join(reversed(row['id'].split('>'))) if row['reversed'] else row['id']
    forward = dict(row, waypoints=row['waypoints'][::-1]) if row['reversed'] else row
    entry = listed.get(stored)
    if entry is None:
        raise KeyError(f"{row['id']} is not on the checked list")
    if entry['verdict'] != 'clear':
        raise KeyError(f"{row['id']} was checked and refused, {entry['cause']}: {'; '.join(entry['reasons'])}")
    if entry['waypoints_sha256'] != G._waypoint_sha(forward):
        raise G.SceneError(f"{row['id']}: waypoints changed since they were checked")
    return dict(row, guard=entry)


class Hand(G.Guard):
    """`motion_guard.Guard` on one neutral working-hand export. Bodies, pairs, sweeps and gaps are inherited."""

    def __init__(self, export: str | Path):          # as Guard.__init__, with the pin and checks of this hand
        try:
            import fcl
        except ImportError as exc:
            raise G.SceneError('python-fcl is missing, so no move can be checked') from exc
        self.fcl, self.root = fcl, Path(export)
        try:
            raw = (self.root / 'manifest.json').read_bytes()
            self.manifest = json.loads(raw)
        except (OSError, ValueError) as exc:
            raise G.SceneError(f'no readable export manifest in {self.root}') from exc
        self._pin = pinned()
        self._allow = self._pin['mesh_allowance_mm']
        self._check(G._sha(raw))
        self.J = {j.name: j for j in P.joints()}
        self.chain = {'palm': ()}
        for n, j in self.J.items():
            self.chain[n] = (*self.chain[j.parent], n)
        self._load()
        self.method_sha256 = _method_sha(self.scene_sha256, self._pin)
        self._pairs()
        self._hinges, self._rates, self._legs = None, {}, {}

    def _check(self, digest):
        errors = identity_errors(self.manifest)
        if errors:
            raise G.SceneError(f"unusable export: {'; '.join(errors[:6])}")
        got, want = inventory(self.manifest), self._pin['parts']
        for label, names in (('missing', set(want) - set(got)), ('unknown', set(got) - set(want)),
                             ('changed', {k for k in set(got) & set(want) if got[k] != want[k]})):
            if names:
                raise G.SceneError(f'{len(names)} parts {label}: {G._names(sorted(names))}')
        if digest != self._pin['manifest_sha256']:
            raise G.SceneError('manifest.json is not the pinned one')

    def hinges(self) -> dict:
        """All twenty sweeps of this hand, from its own list when scene and method are the same."""
        if self._hinges is None:
            try:
                stored = allowlist()
            except G.SceneError:
                stored = {}
            if stored.get('method_sha256') == self.method_sha256 and set(stored['hinges']) == set(self.single):
                self._hinges = stored['hinges']
            else:
                self._hinges = {j: self.sweep_hinge(j) for j in self.single}
        return self._hinges


# ---- the three steps -------------------------------------------------------
def _collect(ignore):
    """Build the 416 parts, and name every project file this used beyond the list of the Plate export."""
    opened, active = set(), [True]

    def watch(event, args):                          # an audit hook cannot be removed, only silenced
        if active[0] and event == 'open' and isinstance(args[0], (str, os.PathLike)):
            opened.add(os.path.abspath(os.fspath(args[0])))
    sys.addaudithook(watch)
    parts = [c.part for c in core._Assembly.components(core.VARIANT, 'neutral', None)]
    active[0] = False
    loaded = {m.__file__ for m in list(sys.modules.values()) if getattr(m, '__file__', None)}
    away = {p for p in opened if any(Path(p).resolve().is_relative_to(Path(r).resolve()) for r in ignore)}
    more = A._project_files((opened | loaded) - away) - set(motion_sources.files()) - set(A.CHECKED_ONLY)
    return parts, {n: motion_sources.file_sha(motion_sources.PROJECT / n) for n in sorted(more)}


def pin(export: Path, bare: Path, bare_sha256: str, plate: Path, plate_sha256: str):
    """Prove the export against its parents, then measure every mesh against the CAD built right now."""
    parents = core.load_parents(bare, bare_sha256, plate, plate_sha256, 'neutral')
    proof = core.verify(export, parents)
    raw = (export / 'manifest.json').read_bytes()
    manifest = json.loads(raw)
    errors = identity_errors(manifest)
    parts, files = _collect((export, bare, plate))
    rows = {p['name']: p for p in manifest['parts']}
    errors += core._set_errors((p.name for p in parts), rows)
    if errors or G._sha(raw) != proof['manifest_sha256']:
        raise SystemExit(f"not a working hand of this checkout: {'; '.join(errors) or 'manifest changed'}")
    kinds, worst = {}, {}
    for part in parts:
        if part.meta.get('role') == 'loom':
            continue                                 # the guard compares these itself
        kind = A._kind(part)
        if kind not in kinds:
            r = rows[part.name]
            T = np.array(r['world_from_stl'])
            kinds[kind] = A.mesh_error(part.shape, G._stl(export / r['stl'], r['stl_sha256']) @ T[:3, :3].T + T[:3, 3])
        if kinds[kind] * 1.1 > G.MESH:               # sampled, so keep a tenth in hand
            worst[part.name] = round(kinds[kind] * 1.1, 4)
    if motion_sources.changed(parents.sources) or _files_changed(files):
        raise SystemExit('source files changed while pinning, nothing written')
    data = dict(schema=PIN_SCHEMA, variant=core.VARIANT, skeleton_sha256=G.profile_sha(),
                manifest_sha256=proof['manifest_sha256'], parents=proof['parents'],
                note='The one working-hand export its motion audit used. Not a pin of the bare or the Plate hand.',
                sources_sha256=parents.sources, working_files_sha256=files, columns=COLUMNS,
                mesh_allowance_mm=worst, parts=dict(sorted(inventory(manifest).items())))
    body = ',\n'.join(f'  {json.dumps(k)}: {json.dumps(v)}' for k, v in data.pop('parts').items())
    INVENTORY.write_text(f'{json.dumps(data, indent=1)[:-2]},\n "parts": {{\n{body}\n }}\n}}\n')
    print(f'{len(rows)} parts pinned, {len(kinds)} distinct shapes measured, allowances above {G.MESH}: {worst}')


def run(export: Path, work: Path, seconds: float):
    """As motion_audit.run, on the working hand."""
    began, g = time.time(), Hand(export)
    work = work / g.method_sha256[:16]
    work.mkdir(parents=True, exist_ok=True)
    mine = dict(method_sha256=g.method_sha256)
    for joint in g.single:
        file = work / f'hinge_{joint}.json'
        if A._stored(file, **mine) is None:
            if time.time() - began > seconds:
                return print('time is up, run again to go on')
            file.write_text(json.dumps(dict(g.sweep_hinge(joint), **mine)))
            print(joint, json.loads(file.read_text())['state'], round(time.time() - began), 's', flush=True)
    g._hinges = {j: json.loads((work / f'hinge_{j}.json').read_text()) for j in g.single}
    for name, row, poses, meets in A._moves():
        file = work / f"move_{name.replace('>', '_to_')}.json"
        same = dict(mine, waypoints_sha256=G._waypoint_sha(row), meets=meets)
        if A._stored(file, **same) is not None:
            continue
        if time.time() - began > seconds:
            return print('time is up, run again to go on')
        r = g.check(poses, start_meets=meets[0], goal_meets=meets[1])
        file.write_text(json.dumps(dict(
            verdict=r.verdict, cause=r.cause, reasons=list(r.reasons), **same,
            samples=sum(leg['samples'] for leg in r.legs), smallest_sampled_gap=A._tight(r.legs))))
        print(name, r.verdict, *r.reasons, round(time.time() - began), 's', flush=True)
    print('done')


def write(export: Path, work: Path):
    """As motion_audit.write. Refuses unless all hinges are clear and every path has a result on this hand."""
    g = Hand(export)
    work, mine = work / g.method_sha256[:16], dict(method_sha256=g.method_sha256)
    hinges = {j: A._stored(work / f'hinge_{j}.json', **mine) for j in sorted(g.single)}
    if None in hinges.values():
        raise SystemExit('a hinge result is missing or belongs to another export, run again')
    bad = [j for j, r in hinges.items() if r['state'] != 'clear']
    if bad or set(hinges) != set(P.JOINTS):
        raise SystemExit(f'hinges not clear: {bad}')
    moves = {}
    for name, row, _, meets in A._moves():
        moves[name] = A._stored(work / f"move_{name.replace('>', '_to_')}.json",
                                **mine, waypoints_sha256=G._waypoint_sha(row), meets=meets)
        if moves[name] is None:
            raise SystemExit(f'{name}: no result for these waypoints on this export, run again')
    data = dict(schema=ALLOW_SCHEMA, variant=core.VARIANT, skeleton_sha256=G.profile_sha(),
                inventory_sha256=G._sha(pinned()), scene_sha256=g.scene_sha256, method_sha256=g.method_sha256,
                parts=len(g.parts),
                rule='Straight joint-space legs between the listed slim.reach waypoints, in order or exactly '
                     'reversed, on the 416-part working hand only. Nominal geometry, sampled wires. Not a time law, '
                     'not a physical test and not a motor approval.',
                required_gap_mm=G.NEED, plate_curl_gap_mm=G.PLATE_CURL_GAP, evidence=G.EVIDENCE,
                not_checked=list(LIMITS), hinges=hinges, moves=moves)
    ALLOWLIST.write_text(json.dumps(data, indent=1) + '\n')
    print(len(moves), 'moves,', sum(m['verdict'] == 'clear' for m in moves.values()), 'clear')


def main(argv=None):
    p = argparse.ArgumentParser(prog='python -m tools.working_hand.motion', description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='step', required=True)
    for step in ('pin', 'run', 'write'):
        s = sub.add_parser(step)
        s.add_argument('export', type=Path)
        if step == 'pin':
            for name in ('bare', 'plate'):
                s.add_argument(f'--{name}', type=Path, required=True)
                s.add_argument(f'--{name}-sha256', required=True, metavar='HEX')
            continue
        s.add_argument('--work', type=Path, required=True, help='scratch folder outside the repository')
        if step == 'run':
            s.add_argument('--seconds', type=float, default=1e9, help='stop starting new work after this long')
    a = p.parse_args(argv)
    try:
        if a.step == 'pin':
            pin(a.export, a.bare, a.bare_sha256, a.plate, a.plate_sha256)
        elif a.step == 'run':
            run(a.export, a.work, a.seconds)
        else:
            write(a.export, a.work)
    except (ValueError, OSError, KeyError, RuntimeError) as exc:      # SceneError and ProofError are ValueErrors
        p.exit(1, f'working hand motion: {type(exc).__name__}: {exc}\n')


if __name__ == '__main__':
    main()
