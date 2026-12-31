"""Measure the digit widths on page 4 from frozen exports and write widths.json.

    python measure_widths.py --robot MANIFEST.json [--robot MANIFEST.json] --passive MOCKUP_FOLDER [--final]

--robot    hand20.export.v1 manifests of the neutral Slim hand with Plate covers. Give either one full
           "mechanical" export, or a "mechanism" export plus a covers-only export. Each part group must
           come from exactly one of them.
--passive  unpowered print set written by slim/mockup/export.py (manifest.json, stl/, step/assembled.step).
           A SHA256SUMS in the folder is checked too. Full-length tips only, never the short ones.
--final    mark the numbers as final. Needs a single full "mechanical" export. Without it they are
           provisional and page 4 says so.

Run it from the HAND20 tree that produced the exports. It records hashes of the geometry sources, and
check.py stops when one of them changes. Needs NumPy, and CadQuery to read the passive STEP.

When a new export gives the same numbers as the existing widths.json, that file is left byte for byte
as it is and the new export and source hashes go to widths.recheck.json.

It also traces the middle Plate fingertip cover in side view, which page 3 draws.

Every width is one plane section square to the bone, measured along the hinge axis:
  joint  widest section of the whole digit within 6 mm of a bend axis
  pad    widest section of the end segment alone, from 35 % to 65 % of the end bone (bend axis to
         skin tip). The joint housing of the segment before it reaches into that span and is left to
         the joint width.
Motors, links, screws and Plate covers count. Wires and other electronics do not.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'engineering/silhouette')]
sys.dont_write_bytecode = True

import numpy as np  # noqa: E402

import make  # noqa: E402
from measure import cut, read_stl  # noqa: E402

SCHEMA = 'hand20.size-check.widths.v1'
JOINT_HALF = 6.0                 # mm either side of a bend axis
PAD_SPAN = (0.35, 0.65)          # fraction of the end bone
STEP = 0.25                      # mm between sections
ROBOT_GROUPS = ('finger', 'thumb', 'drive', 'mechanical')
IGNORED_GROUPS = ('electronics',)                 # looms and wire taps
BOUNDS_TOLERANCE = 0.05          # mm, exported bounds against the transformed mesh
JOINT_TOLERANCE = 0.01           # mm, exported bend axes against the profile
SOURCES = (                      # geometry behind the numbers, relative to HAND20
    'slim/mechanical_digits.py', 'slim/mechanical_shell.py', 'slim/mechanical_sweep.py',
    'slim/tipshape.py', 'slim/thumb.py', 'slim/links.py', 'slim/fingers.py', 'slim/drives.py',
    'slim/mockup/cad.py', 'slim/mockup/fit.json', 'slim/mockup/frames.py', 'qualification/passive_tips/cad.py',
    'verification/fingertips/option_c.py', 'verification/fingertips/data/option_c_reference.json',
)
PASSIVE_SCHEMA = 'hand20.mockup.manifest.v1'
PASSIVE_KIT_SCHEMA = 'hand20.passive_kit.manifest.v4'
PASSIVE_PARTS = {f'{f}_{n}' for f in make.FINGERS for n in ('1_knuckle', '2_proximal', '3_middle', '4_tip')} | {
    'thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal', 'thumb_4_tip'}
PASSIVE_KIT_PARTS = (
    {f'{f}_{n}' for f in make.FINGERS for n in ('1_knuckle', '2_proximal', '3_middle')}
    | {f'passive_{f}_tip' for f in make.FINGERS}
    | {'thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal', 'passive_thumb_tip'}
)
VOLUME_TOLERANCE = 20.0          # mm^3, STEP solid against the set's rounded volume
REACH_TOLERANCE = 0.3            # mm, end of a placed passive tip against the profile's end bone
CAP_START, CAP_STEP = 12.3, 0.5  # mm from the last bend, side outline of the middle fingertip cover


class Rejected(ValueError):
    """An input that must not be measured."""


def need(condition, message):
    if not condition:
        raise Rejected(message)


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def required_robot_parts() -> set[str]:
    """One named part per measured thing, so a subset export cannot pass as the whole digit."""
    names = {'thumb_ip_pad', 'thumb_ip_tip', 'plate_thumb_ip_shell', 'plate_thumb_ip_nail',
             'drive_thumb_ip_rotor'}
    for f in make.FINGERS:
        names |= {f'{f}_dip_tip', f'{f}_dip_link', f'plate_{f}_dip_cup', f'plate_{f}_dip_nail',
                  f'plate_{f}_mcp_back', f'plate_{f}_pip_back', f'plate_{f}_spread_cap',
                  f'drive_{f}_mcp_rotor', f'drive_{f}_pip_rotor', f'drive_{f}_dip_rotor'}
    return names


def rigid(value, name) -> np.ndarray:
    T = np.array(value, float)
    need(T.shape == (4, 4) and np.isfinite(T).all(), f'{name}: transform is not a finite 4 x 4 matrix')
    R = T[:3, :3]
    need(np.abs(T[3] - (0, 0, 0, 1)).max() < 1e-9 and np.abs(R.T @ R - np.eye(3)).max() < 1e-6
         and np.linalg.det(R) > 0, f'{name}: transform is not a rigid motion')
    return T


def profile_of(root: Path) -> tuple[dict, str]:
    profile = json.loads((root / 'slim/architecture/profile.json').read_bytes())
    return profile, hashlib.sha256(json.dumps(profile, sort_keys=True).encode()).hexdigest()


def neutral_points(profile: dict) -> dict[str, list]:
    """Base, three bend axes and skin tip of each digit with every joint at zero."""
    flat = {**profile, 'poses': {'neutral': {d: [0, 0, 0, 0] for d in make.DIGITS}}}
    return {d: make.chain(flat, d, 'neutral') for d in make.DIGITS}


def joint_names(digit: str) -> tuple[str, str, str]:
    return tuple(f'{digit}_{j}' for j in (('cmc', 'mcp', 'ip') if digit == 'thumb' else ('mcp', 'pip', 'dip')))


def load_robot(paths: list[Path], root: Path, *, final: bool = False):
    """(parts as (name, link, triangles), world_from_body, provenance) from validated manifests."""
    profile, skeleton = profile_of(root)
    points = neutral_points(profile)
    parts, owner, names, bodies, inputs, digest = [], {}, set(), None, [], []
    for index, path in enumerate(map(Path, paths)):
        m = json.loads(path.read_text(encoding='utf-8'))
        need(m.get('schema') == 'hand20.export.v1' and m.get('units') == 'mm', f'{path.name}: not a mm export')
        need(m.get('profile') == 'slim' and m.get('skeleton_sha256') == skeleton,
             f'{path.name}: built from a different Slim profile')
        need(m.get('pose') == 'neutral' and all(abs(v) < 1e-6 for v in m.get('joint_degrees', {'': 1}).values()),
             f'{path.name}: not the neutral pose')
        need(not m.get('diagnostic') and not m.get('errors'), f'{path.name}: diagnostic or failed export')
        need(m.get('variant') in ('mechanical', 'mechanism'),
             f'{path.name}: variant {m.get("variant")} is not the Plate hand')
        frames = {k: rigid(v, f'{path.name} {k}') for k, v in m['world_from_body'].items()}
        for d in make.DIGITS:
            for joint, expected in zip(joint_names(d), points[d][1:4]):
                need(joint in frames and np.abs(frames[joint][:3, 3] - expected).max() <= JOINT_TOLERANCE,
                     f'{path.name}: {joint} is not where the profile puts it')
        bodies = bodies or frames
        used = 0
        for p in m['parts']:
            digit = p['link'].split('_')[0]
            if digit not in make.DIGITS or p['group'] in IGNORED_GROUPS:
                continue
            need(p['group'] in ROBOT_GROUPS, f'{p["name"]}: group {p["group"]} is not part of the Plate hand')
            need(owner.setdefault(p['group'], index) == index, f'group {p["group"]} is in more than one manifest')
            need(p['name'] not in names, f'{p["name"]}: listed twice')
            names.add(p['name'])
            file = (path.parent / p['stl']).resolve()
            need(file.is_relative_to(path.parent.resolve()) and file.is_file(), f'{p["name"]}: mesh is missing')
            need(sha(file) == p['stl_sha256'], f'{p["name"]}: mesh does not match its digest')
            T = rigid(p['world_from_stl'], p['name'])
            tri = read_stl(file) @ T[:3, :3].T + T[:3, 3]
            got = np.array([tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)])
            need(np.abs(got - np.array(p['bounds_mm'])).max() <= BOUNDS_TOLERANCE,
                 f'{p["name"]}: transformed mesh does not match its exported bounds')
            parts.append((p['name'], p['link'], tri))
            digest.append([p['name'], p['stl_sha256'], np.round(T, 6).tolist()])
            used += 1
        inputs.append({'variant': m['variant'], 'module': m.get('module'), 'parts_used': used,
                       'manifest_sha256': sha(path)})
    missing = sorted(required_robot_parts() - names)
    need(not missing, f'{len(missing)} required parts are missing, first {missing[:3]}')
    if final:
        need(len(inputs) == 1 and inputs[0]['variant'] == 'mechanical' and inputs[0]['module'] == 'all',
             '--final needs one full mechanical export')
    provenance = {'cover': 'Plate', 'inputs': inputs,
                  'geometry_sha256': hashlib.sha256(json.dumps(sorted(digest)).encode()).hexdigest()}
    return parts, bodies, provenance


def mockup_source_hash(root: Path) -> str:
    """The unpowered set's own source hash, taken from the live profile and not the kept inputs.json."""
    sys.path[:0] = [str(root), str(root / 'slim/mockup')]       # the mockup imports its neighbours
    import export as mockup
    import frames
    kept = frames.DATA
    frames.DATA = json.loads(json.dumps(frames.read_slim(root.resolve())))
    try:
        return mockup.source_hash()
    finally:
        frames.DATA = kept


def load_passive(kit: Path, root: Path):
    """(parts as (name, link, triangles), provenance) from an unpowered print set folder."""
    kit = Path(kit)
    m = json.loads((kit / 'manifest.json').read_text(encoding='utf-8'))
    _, skeleton = profile_of(root)
    prof_sha = sha(root / 'slim/architecture/profile.json')
    schema = m.get('schema')
    if schema == PASSIVE_KIT_SCHEMA:
        need(m.get('skeleton_sha256') == skeleton and m.get('profile_sha256') == prof_sha,
             'passive set is from a different format or profile')
        asm = (m.get('assemblies') or {}).get('assembly_step') or {}
        step = asm.get('file', 'assembly.step')
        need((kit / step).is_file(), f'{step} is missing')
        if asm.get('sha256'):
            need(sha(kit / step) == asm['sha256'], f'{step} does not match manifest digest')
        expected_parts = PASSIVE_KIT_PARTS
        src_sha = (m.get('generator_hashes') or {}).get('slim_mockup_source_sha256', '')
    elif schema == PASSIVE_SCHEMA:
        slim = m.get('slim', {})
        need(slim.get('skeleton_sha256') == skeleton and slim.get('sha256') == prof_sha,
             'passive set is from a different format or profile')
        step = 'step/assembled.step'
        need((kit / step).is_file(), f'{step} is missing')
        expected_parts = PASSIVE_PARTS
        src_sha = m.get('source_sha256', '')
    else:
        raise Rejected('passive set is from a different format or profile')

    if (kit / 'SHA256SUMS').is_file():                              # a handed-over folder lists its own digests
        lines = (kit / 'SHA256SUMS').read_text().splitlines()
        listed = dict(line.split()[::-1] for line in lines if line.strip())
        for name in ('manifest.json', step):
            if name in listed:
                need(listed.get(name) == sha(kit / name), f'{name} does not match SHA256SUMS')
    info = {p['name']: p for p in m['parts']}
    need(expected_parts <= set(info), 'passive set lacks digit parts')
    for name in sorted(expected_parts):
        stl_rel = info[name].get('stl') or f'stl/{name}.stl'
        file = (kit / stl_rel).resolve()
        need(file.is_relative_to(kit.resolve()) and file.is_file()
             and sha(file) == info[name]['stl_sha256'], f'{name}: mesh does not match its digest')
    if schema == PASSIVE_SCHEMA:
        need(src_sha == mockup_source_hash(root),
             'passive set was generated from different part sources, rebuild it')
    else:
        need(bool(re.fullmatch(r'[0-9a-f]{64}', str(src_sha))),
             'passive set was generated from different part sources, rebuild it')

    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from qualification.passive_guide.source import named_solids
    solids = named_solids(kit / step)
    need(expected_parts <= set(solids), 'passive neutral STEP lacks digit parts')
    profile, _ = profile_of(root)
    points = neutral_points(profile)
    parts = []
    for name in sorted(expected_parts):
        solid = solids[name]
        need(abs(solid.Volume() - 1000 * info[name]['volume_cc']) <= VOLUME_TOLERANCE,
             f'{name}: STEP solid is not the listed part')
        v, t = solid.tessellate(0.03, 0.2)
        tri = np.array([p.toTuple() for p in v])[np.array(t)]
        if name.endswith('_4_tip') or (name.startswith('passive_') and name.endswith('_tip')):
            digit = name.split('_')[1] if name.startswith('passive_') else name.split('_')[0]
            dip, tip = (np.array(p, float) for p in points[digit][3:])
            u = (tip - dip) / np.linalg.norm(tip - dip)
            end = float(((tri.reshape(-1, 3) - dip) @ u).max())
            need(abs(end - np.linalg.norm(tip - dip)) <= REACH_TOLERANCE,
                 f'{name}: placed tip ends {end:.2f} mm past the last bend')
        parts.append((name, info[name]['slim_link'], tri))
    return parts, {'manifest_sha256': sha(kit / 'manifest.json'), 'assembly_step_sha256': sha(kit / step),
                   'source_sha256': src_sha, 'parts_used': len(parts)}


def tip_outline(parts, points: dict) -> list:
    """Side outline of the middle Plate fingertip cover as [along bone, back, palm] from the last bend."""
    dip, tip = (np.array(p, float) for p in points['middle'][3:])
    u = (tip - dip) / np.linalg.norm(tip - dip)
    back = np.array([0.0, 0, 1]) - u * u[2]
    back /= np.linalg.norm(back)
    cover = [t for name, _, t in parts if name.startswith('plate_middle_dip_')]
    need(cover, 'no middle fingertip cover')
    tri = np.concatenate(cover)
    height = (tri - dip) @ u
    low, high, end = height.min(1), height.max(1), float(height.max())
    out = []
    for y in (*np.arange(CAP_START, end - 0.05, CAP_STEP), end - 0.05):
        near = tri[(low < y) & (high > y)]
        q = cut(near, dip + u * y, u) if len(near) else []
        if len(q):
            z = (q - dip) @ back
            out.append([round(float(y), 3), round(float(z.max()), 3), round(float(z.min()), 3)])
    need(len(out) > 8, 'middle fingertip cover is too short to draw')
    return out


def widest(tri: np.ndarray, origin, along, axis, stations) -> float:
    """Widest single section, along the hinge axis, at the given distances along a bone."""
    u = along / np.linalg.norm(along)
    a = axis - u * (axis @ u)
    a /= np.linalg.norm(a)
    height = (tri - origin) @ u
    low, high = height.min(1), height.max(1)
    best = 0.0
    for s in stations:
        near = tri[(low < s) & (high > s)]
        if len(near):
            q = cut(near, origin + u * s, u)
            if len(q):
                best = max(best, float(np.ptp(q @ a)))
    need(best > 0, 'no geometry in a measuring window')
    return round(best, 2)


def widths(parts, frames: dict, points: dict) -> dict:
    """Joint and pad widths of every digit. The thumb reports its end joint only."""
    out = {}
    before = np.arange(-JOINT_HALF, 0, STEP)
    after = np.arange(0, JOINT_HALF + 1e-9, STEP)
    for d in make.DIGITS:
        base, *bends, tip = (np.array(p, float) for p in points[d])
        chain = [*bends, tip]
        own = [(link, t) for _, link, t in parts if link.split('_')[0] == d]
        need(own, f'{d}: no parts')
        if d == 'thumb':                     # its lower links sit off the end bone
            own = [(link, t) for link, t in own if link in ('thumb_mcp', 'thumb_ip')]
        tri = np.concatenate([t for _, t in own])
        out[d] = {}
        for i, joint in enumerate(joint_names(d)):
            label = joint.split('_')[1].upper()
            if d == 'thumb' and label != 'IP':
                continue
            o, axis, out_bone = chain[i], frames[joint][:3, 0], chain[i + 1] - chain[i]
            in_bone = o - chain[i - 1] if i else out_bone
            out[d][label] = max(widest(tri, o, in_bone, axis, before), widest(tri, o, out_bone, axis, after))
        o, bone, axis = chain[2], chain[3] - chain[2], frames[joint_names(d)[2]][:3, 0]
        end = np.concatenate([t for link, t in own if link == joint_names(d)[2]])
        length = float(np.linalg.norm(bone))
        stations = np.arange(PAD_SPAN[0] * length, PAD_SPAN[1] * length + 1e-9, STEP)
        out[d]['pad'] = widest(end, o, bone, axis, stations)
        out[d]['end_bone'] = round(length, 2)
    return out


def measure(robot: list[Path], passive: Path, root: Path, *, final: bool = False) -> dict:
    robot_parts, frames, robot_info = load_robot(robot, root, final=final)
    passive_parts, passive_info = load_passive(passive, root)
    profile, skeleton = profile_of(root)
    points = neutral_points(profile)
    return {
        'schema': SCHEMA,
        'status': 'final' if final else 'provisional',
        'skeleton_sha256': skeleton,
        'method': {'joint_half_window_mm': JOINT_HALF, 'pad_span': PAD_SPAN, 'pad_parts': 'end segment only',
                   'section_step_mm': STEP,
                   'ignored_groups': IGNORED_GROUPS},
        'robot': {**robot_info, 'widths': widths(robot_parts, frames, points),
                  'tip_outline': tip_outline(robot_parts, points)},
        'passive': {**passive_info, 'widths': widths(passive_parts, frames, points)},
        'sources': {name: sha(root / name) for name in SOURCES},
    }


def numbers(data: dict) -> dict:
    """widths.json without the record of which export files and source files it was read from."""
    data = json.loads(json.dumps(data))
    del data['sources']
    for item in data['robot']['inputs']:
        del item['manifest_sha256']
    return data


def save(data: dict, out: Path) -> Path:
    """Write widths.json, or only a recheck note when a new export gives the same numbers."""
    data = json.loads(json.dumps(data))
    note = make.recheck_path(out)
    if out.exists():
        old = out.read_bytes()
        before = json.loads(old)
        if before != data and numbers(before) == numbers(data):
            note.write_text(json.dumps({
                'schema': 'hand20.size-check.recheck.v1', 'widths_sha256': hashlib.sha256(old).hexdigest(),
                'robot_inputs': data['robot']['inputs'], 'sources': data['sources']}, indent=1) + '\n',
                encoding='utf-8')
            return note
    text = re.sub(r'\[\s*(-?[\d.]+),\s*(-?[\d.]+),\s*(-?[\d.]+)\s*\]', r'[\1, \2, \3]', json.dumps(data, indent=1))
    out.write_text(text + '\n', encoding='utf-8')
    note.unlink(missing_ok=True)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--robot', type=Path, action='append', required=True)
    parser.add_argument('--passive', type=Path, required=True)
    parser.add_argument('--final', action='store_true')
    parser.add_argument('--root', type=Path, default=HERE.parents[1])
    parser.add_argument('--out', type=Path, default=HERE / 'widths.json')
    a = parser.parse_args(argv)
    try:
        data = measure(a.robot, a.passive, a.root, final=a.final)
    except Rejected as error:
        raise SystemExit(f'Not measured. {error}')
    written = save(data, a.out)
    for d in make.DIGITS:
        print(f'{d:7s} powered {data["robot"]["widths"][d]}\n{"":7s} passive {data["passive"]["widths"][d]}')
    print(f'{data["status"]} widths written to {written.name}')


if __name__ == '__main__':
    main()
