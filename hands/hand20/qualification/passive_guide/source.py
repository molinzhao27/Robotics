"""Read one verified R120 L8 fit-hand export and check its printed assembly card.

    python -m qualification.passive_guide.source --kit KIT

All hand parts, including the two wrist halves, come from that export. The
coloured cuff reference illustrates the groove. It stays out of the hand count.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from slim import profile as P

CARD = json.loads((HERE / 'card.json').read_text())
DIGITS = ('index', 'middle', 'ring', 'little', 'thumb')
LINKS = {d: (('1_base', '2_cross', '3_proximal') if d == 'thumb' else ('1_knuckle', '2_proximal', '3_middle')) for d in DIGITS}
JOINTS = {d: (('opposition', 'cmc', 'mcp', 'ip') if d == 'thumb' else ('spread', 'mcp', 'pip', 'dip')) for d in DIGITS}


def sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def check_inputs(kit: Path) -> dict:
    """Fail closed when the profile, geometry, input STLs or named assembly change."""
    kit = Path(kit)
    m = json.loads((kit / 'manifest.json').read_text())
    repo = CARD['repo']
    path, want = repo['profile']
    if m.get('schema') != 'hand20.passive_kit.manifest.v4' or m.get('profile_sha256') != want or sha(HAND20 / path) != want:
        raise ValueError('R120 L8 profile changed, review the card')
    if not (m['skeleton_sha256'] == repo['skeleton_canonical'] ==
            hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()):
        raise ValueError('canonical skeleton changed')
    if m['target']['geometry_sha256'] != repo['geometry'] or m['generator_hashes'] != repo['generators']:
        raise ValueError('geometry or generator changed')
    if m['hardware_bom']['hardware_set'] != 'revised-18-14-washer':
        raise ValueError('requires all 15 head washers')
    if not (m['reslice_sha256'] == CARD['reslice_sha256'] == sha(kit / 'reslice.json')):
        raise ValueError('replacement plate layout changed')
    assembly = (m.get('assemblies') or {}).get('assembly_with_hardware_step')
    if not assembly or not assembly['verified_ok'] or assembly['readback_solids'] != 82:
        raise ValueError('requires the 82-solid neutral assembly')
    if sha(kit / 'assembly_with_hardware.step') != assembly['sha256']:
        raise ValueError('hardware assembly digest changed')
    if {r['name']: r['stl_sha256'] for r in m['parts']} != CARD['printed_stl_sha256'] or len(m['parts']) != 24:
        raise ValueError('part manifest changed')
    check_kit(kit)
    return m


def check_kit(kit: Path) -> int:
    """Require exactly 23 full-length hand parts and the separate fit gauge."""
    paths = {kit / ('gauge' if n == 'gauge' else 'stl') / f'{n}.stl': want
             for n, want in CARD['printed_stl_sha256'].items()}
    if set(kit.rglob('*.stl')) != set(paths):
        raise ValueError('printed inventory changed')
    for path, want in paths.items():
        if sha(path) != want:
            raise ValueError(f'{path.name} digest changed')
    return len(paths)


def mesh(solid) -> trimesh.Trimesh:
    v, f = solid.tessellate(.01, .1)
    return trimesh.Trimesh([p.toTuple() for p in v], f, process=True)


def named_solids(path: Path) -> dict:
    """{name: CadQuery solid in the palm world frame} from a named assembly STEP."""
    import cadquery as cq

    def walk(node, at):
        at = at * node.loc
        if node.obj is not None:
            shapes = node.obj.vals() if isinstance(node.obj, cq.Workplane) else [node.obj]
            if len(shapes) != 1:
                raise ValueError(f'{node.name}: {len(shapes)} shapes')
            yield node.name, shapes[0].moved(at)
        for child in node.children:
            yield from walk(child, at)

    out = {}
    for name, solid in walk(cq.Assembly.importStep(str(path)), cq.Location()):
        if name in out:
            raise ValueError(f'{name}: listed twice')
        out[name] = solid
    return out


def card_name(name: str) -> str:
    """'index_dip_screw' -> 'index_dip_screw_bolt', 'wrist_nut_a' -> 'wrist_screw_a_nut'."""
    if name.endswith('_head_washer'):
        return name.removesuffix('_head_washer') + '_screw_washer'
    if name.endswith('_screw'):
        return f'{name}_bolt'
    if name.endswith('_nut'):
        return f'{name[:-4]}_screw_nut'
    for group in ('wrist', 'stand'):
        for kind, end in (('screw', 'bolt'), ('nut', 'nut')):
            if name.startswith(f'{group}_{kind}_'):
                return f'{group}_screw_{name.rsplit("_", 1)[1]}_{end}'
    return name


def load(kit: Path) -> dict[str, trimesh.Trimesh]:
    """Read the real 82 placed solids. Check each printed mesh against its link frame."""
    from qualification.true_cuff.true_cuff_cad import real_cuff_tongue
    manifest = check_inputs(kit)
    bodies = named_solids(kit / 'assembly_with_hardware.step')
    if len(bodies) != 82 or any(len(sh.Solids()) != 1 or not sh.isValid() for sh in bodies.values()):
        raise ValueError('expected 82 individually named, valid bodies')
    parts = {card_name(n): mesh(s) for n, s in bodies.items()}
    frames = P.frames()
    for r in manifest['parts']:
        if r['role'] == 'gauge':
            continue
        m = trimesh.load(kit / r['stl'], force='mesh')
        expected = frames[r['slim_link']] @ np.linalg.inv(r['print_from_local'])
        m.apply_transform(expected)
        step = parts[r['name']]
        if (not np.allclose(step.bounds, m.bounds, rtol=0., atol=.08)
                or abs(step.volume / m.volume - 1.) > .004):
            raise ValueError(f"{r['name']} does not register with its pinned STL")
    parts['slim_cuff_tongue_dryfit'] = mesh(real_cuff_tongue())
    return parts


def screw_length(m: trimesh.Trimesh) -> int:
    """Shank length from the mesh: along the axis, minus the 3 mm head."""
    axis = np.linalg.svd(m.vertices - m.vertices.mean(0), full_matrices=False)[2][0]
    return round(float(np.ptp(m.vertices @ axis)) - 3.)


def is_flex(screw: str) -> bool:
    """One of the 15 bend joints, the only ones that take a washer."""
    return not screw.startswith(('stand', 'wrist')) and not any(k in screw for k in ('_spread_', '_opposition_'))


def screw_axis(bolt: trimesh.Trimesh):
    """Centre of the tip and unit direction from head to tip."""
    c = bolt.vertices.mean(0)
    a = np.linalg.svd(bolt.vertices - c, full_matrices=False)[2][0]
    t = (bolt.vertices - c) @ a
    wide = lambda k: np.linalg.norm((bolt.vertices[k] - c) - np.outer(t[k], a), axis=1).max()
    if wide(t > t.max() - 1) > wide(t < t.min() + 1):
        a, t = -a, -t
    mid = (bolt.vertices[t > t.max() - 1].min(0) + bolt.vertices[t > t.max() - 1].max(0)) / 2
    return mid + a * (t.max() - (mid - c) @ a), a


def count(parts: dict[str, trimesh.Trimesh]) -> dict:
    """The card's numbers, derived only from part names and mesh sizes."""
    bolts = {n: screw_length(m) for n, m in parts.items() if n.endswith('_bolt')}
    nuts = [n for n in parts if n.endswith('_nut')]
    washers = [n for n in parts if n.endswith('_washer')]
    body = set(parts) - set(bolts) - set(nuts) - set(washers)
    ref = sorted(n for n in body if 'cuff_tongue' in n)
    tips = [f'passive_{d}_tip' for d in DIGITS]
    links = [f'{d}_{suffix}' for d in DIGITS for suffix in LINKS[d]]
    halves = ['true_cuff_wrist_proximal', 'true_cuff_wrist_distal']
    known = {'palm', *CARD['reference_only'], *tips, *links, *halves}
    if body != known:
        raise ValueError(f'parts the card does not cover: {sorted(body ^ known)}')
    if {n[:-5] for n in bolts} != {n[:-4] for n in nuts}:
        raise ValueError('a screw has no locknut, or the other way round')
    if {n[:-7] for n in washers} != {n[:-5] for n in bolts if is_flex(n)}:
        raise ValueError('washers must sit on the bend screws and nowhere else')
    wanted = {f'{d}_{j}_screw_bolt' for d in DIGITS for j in JOINTS[d]} | {'wrist_screw_a_bolt', 'wrist_screw_b_bolt'}
    if set(bolts) != wanted:
        raise ValueError('wrong bolt inventory')
    for bolt, length in bolts.items():
        if length != (18 if is_flex(bolt) or bolt.startswith('wrist') else 14):
            raise ValueError(f'{bolt} length')
        if is_flex(bolt):
            washer = parts[bolt[:-5] + '_washer']
            tip, axis = screw_axis(parts[bolt])
            z = (washer.vertices - tip) @ axis
            if (not np.allclose([z.min(), z.max()], [-18, -17.5], rtol=0., atol=.025)
                    or abs(washer.volume - np.pi * (3.**2 - 1.6**2) * .5) > .05):
                raise ValueError(f'{bolt} washer position or size')
    stand = lambda n: n.startswith('stand')
    wrist = lambda n: n.startswith('wrist')
    of = lambda length, keep=lambda n: True: sum(v == length and keep(n) for n, v in bolts.items())
    hand_nuts = sum(not stand(n) for n in nuts)
    printed = 1 + len(links) + len(tips) + len(halves)
    hardware = sum(not stand(n) for n in bolts) + hand_nuts + len(washers)
    return dict(
        printed=dict(palm=1, links=len(links), swept_tips=len(tips), wrist_halves=len(halves), hand=printed,
                     stand=int('stand' in body)),
        reference_only=ref,
        hardware=dict(M3x18=dict(hinges=of(18, is_flex), wrist=of(18, wrist), hand=of(18)),
                      M3x14=dict(digit_bases=of(14, lambda n: not is_flex(n) and not wrist(n)), hand=of(14)),
                      washer=dict(hinges=sum(map(is_flex, washers)), hand=len(washers)),
                      M3_locknut=dict(hand=hand_nuts)),
        other_lengths=sorted(set(bolts.values()) - {12, 14, 18}),
        solids=dict(printed=printed, hardware=hardware, hand=printed + hardware),
        tip_length_mm=tip_lengths(parts))


def tip_frame(digit: str) -> np.ndarray:
    return P.frames('neutral')[f'{digit}_{JOINTS[digit][-1]}']


def local(m: trimesh.Trimesh, frame: np.ndarray) -> trimesh.Trimesh:
    return m.copy().apply_transform(np.linalg.inv(frame))


def longest_first(lengths: dict) -> dict[str, float]:
    return dict(sorted(lengths.items(), key=lambda kv: -kv[1]))


def tip_lengths(parts) -> dict[str, float]:
    """End to end along the finger, what a ruler or caliper reads."""
    return longest_first({d: round(float(local(parts[f'passive_{d}_tip'], tip_frame(d)).extents[1]), 1) for d in DIGITS})


def reconcile(parts) -> dict:
    """Compare the drawn bodies and measurements with the text on the card."""
    got = count(parts)
    for key in ('printed', 'reference_only', 'solids', 'tip_length_mm'):
        if got[key] != CARD[key]:
            raise ValueError(f'{key} mismatch, expected {CARD[key]}, found {got[key]}')
    for key, want in got['hardware'].items():
        if any(CARD['hardware'][key][k] != v for k, v in want.items()):
            raise ValueError(f'{key} mismatch')
    return got


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kit', type=Path, required=True, help='R120 L8 unpowered kit export')
    print(json.dumps(reconcile(load(ap.parse_args().kit.resolve())), indent=1))
