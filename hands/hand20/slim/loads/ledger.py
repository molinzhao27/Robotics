"""Turn one strict neutral Slim export into link masses. Refuse anything else."""
from __future__ import annotations

import hashlib
import json
from collections import Counter
from dataclasses import dataclass, field
from math import cos, radians, sin
from pathlib import Path

import numpy as np
from numpy.linalg import norm

from slim import profile as P

MECHANISM = ('fingers', 'thumb', 'palm', 'drives', 'electronics')
MOVING = {'fingers', 'thumb', 'drives'}
GROUPS = dict(zip(MECHANISM, ('finger', 'thumb', 'palm', 'drive', 'electronics')))
# slim/electronics.py sets POSED_WORLD = True because inter-joint looms deform,
# so slim/assembly.py tags every electronics part posed_world even at neutral.
# Only these verified fixed palm solids may be weighed from a posed_world export.
FIXED_ELECTRONICS = frozenset({'wrist_interposer', 'wrist_loom_band'})
REFERENCE_ELECTRONICS_ROLES = frozenset({'wrist', 'digit', 'rear tap', 'loom'})
DRIVE_G = 26.
STATION_MM = .05
# CadQuery shape.Center() uses default coarse OCCT quadrature, which can drift
# ~0.05-0.16 mm from exact VolumeProperties(1e-6) / STL center_mass on lofted
# NURBS tips (e.g. tip44 thumb_ip_tip, middle_dip_tip). Keep STATION_MM = 0.05
# strictly for drive/screw stations and allow 0.25 mm for mesh-vs-manifest COM.
MESH_COM_MM = .25
# Screening densities, g/cm3, solid parts. Most specific name first.
# - 'a-a-52081': CID A-A-52081 (supersedes MIL-T-43435 Type II) flat braided
#   polyester (PET) lacing tape (Finish C = 7-17 wt% synthetic rubber/elastomer;
#   Finish B = microcrystalline wax). 1.38 g/cm3 is a conservative design
#   estimate for solid PET over the modeled CAD volume (not a guaranteed mass
#   maximum for filled, knotted, or untrimmed assemblies; lot-weigh required).
#   Never match generic "waxed" labels.
DENSITY = (('17-4ph', 7.80), ('7075', 2.81), ('6061', 2.70), ('petg', 1.23), ('pet sheet', 1.38),
           ('a-a-52081', 1.38), ('polyurethane', 1.15), ('elastomer', 1.15), ('brass', 8.50),
           ('fr-4', 1.85), ('steel', 7.90))


class Rejected(ValueError):
    """The export cannot support this assessment."""


@dataclass(frozen=True)
class Model:
    links: dict      # link -> (kg, centre in its own frame, m)
    rotors: dict     # joint -> same for the purchased rotor alone
    groups: dict     # group -> grams
    densities: dict  # material -> grams counted by assumed density
    tips: dict       # digit -> hard core end and palmar face in mm
    skipped: list    # reference records without mass
    complete: bool
    massed_parts: int = 0
    omitted_by_role: dict = field(default_factory=dict)
    density_table: dict = field(default_factory=dict)
    advisories: tuple = ()


def missing(model):
    return [k for k, g in GROUPS.items() if g not in model.groups]


def need(ok, why):
    if not ok:
        raise Rejected(why)


def skeleton_hash():
    return hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()


def check_header(m, partial=False):
    need(m.get('schema') == 'hand20.export.v1', 'not a HAND20 export manifest')
    need(m.get('profile') == 'slim', 'not a Slim export, the wide baseline has no Slim profile tag')
    need(m.get('profile_schema') == P.CONFIG['schema'] and m.get('skeleton_sha256') == skeleton_hash(),
         'stale export, its skeleton differs from slim/architecture/profile.json')
    need(m.get('diagnostic') is False and m.get('errors') == [], 'diagnostic or failed export')
    need(m.get('units') == 'mm' and m.get('variant') == 'mechanism', 'export the bare mechanism in mm')
    need(m.get('pose') == 'neutral' and not any(m['joint_degrees'].values()), 'export the neutral pose')
    modules = set(m['modules'])
    need(MOVING <= modules <= set(MECHANISM), 'fingers, thumb and drives are required')
    complete = modules == set(MECHANISM)
    need(complete or partial, f'missing {sorted(set(MECHANISM) - modules)}, use --partial for joint loads only')
    need({p['group'] for p in m['parts']} == {GROUPS[k] for k in modules}, 'part groups do not match the modules')
    frames = P.frames()
    need(m['world_from_body'].keys() == frames.keys() and all(
        np.allclose(m['world_from_body'][k], frames[k], atol=1e-7) for k in frames), 'link frames differ')
    if 'joint_limits_degrees' in m:
        limits = {j.name: list(j.limits) for j in P.joints()}
        need(m['joint_limits_degrees'].keys() == limits.keys() and all(
            np.allclose(m['joint_limits_degrees'][k], limits[k], atol=1e-7) for k in limits),
            'joint limits differ')
    return complete


def _pattern(key):
    r = P.CONFIG['interface'][f'{key}_pcd'] / 2
    return [(r * cos(radians(a)), r * sin(radians(a))) for a in P.CONFIG['interface'][f'{key}_angles']]


def check_stations(parts, modules):
    """Drives and drive screws must sit on the Slim axes and the right links."""
    parent = {j.name: j.parent for j in P.joints()}
    reference = {}
    for j in P.JOINTS:
        inv = np.linalg.inv(P.drive_frame(j))
        want = [(f'drive_{j}_{r}', j if r == 'rotor' else parent[j], None)
                for r in ('stator', 'rotor', 'contacts')]
        want += [(f'{j}_rotor_screw_{i}', j, yz) for i, yz in enumerate(_pattern('output'), 1)]
        if parent[j] != 'palm' or 'palm' in modules:
            want += [(f'{j}_ear_screw_{i}', parent[j], yz) for i, yz in enumerate(_pattern('stator'), 1)]
        for name, link, yz in want:
            need(name in parts, f'missing {name}')
            p = parts[name]
            need(p['link'] == link, f'{name} rides on {p["link"]}, expected {link}')
            c = (inv @ [*p['center_mm'], 1])[:3]
            # All twenty copies share one local centre. It may sit slightly off
            # axis (the rotor misses its sixth hole), but not by more than 0.2.
            same = reference.setdefault(name.split(f'{j}_', 1)[1], c)
            off = max(norm(c - same), norm(c[1:] - (yz or (0, 0))) - .15)
            need(off < STATION_MM, f'{name} is {off:.3f} mm off its Slim station')
        grams = [parts[f'drive_{j}_{r}']['meta']['mass_g'] for r in ('stator', 'rotor', 'contacts')]
        need(np.isclose(sum(grams), DRIVE_G), f'{j} drive weighs {sum(grams)} g, expected {DRIVE_G}')


def material_advisories(p):
    """Return visible material-text advisories (e.g. conflicting finish descriptors)."""
    name = p['material'].lower()
    out = []
    if 'a-a-52081-c' in name and 'wax' in name:
        out.append(
            f'{p["name"]}: conflicting finish text in {p["material"]!r} — '
            'CID A-A-52081 Finish C specifies synthetic rubber/elastomer finish '
            '(Finish B specifies microcrystalline wax); 1.38 g/cm3 is a conservative '
            'solid-PET design estimate over modeled CAD volume, not a guaranteed '
            'maximum for filled/knotted ties (lot-weigh required)'
        )
    return tuple(out)


def grams(p):
    """Return mass and density. A density is None when the CAD states the mass."""
    if 'mass_g' in p['meta']:
        return float(p['meta']['mass_g']) * p.get('quantity', 1), None
    name = p['material'].lower()
    rho = next((d for key, d in DENSITY if key in name), None)
    need(rho is not None, f'no density for {p["material"]!r} ({p["name"]})')
    return p['volume_mm3'] * rho / 1000, rho


def check_files(folder, rows):
    """Hash every mesh, compare its centre and measure the hard fingertips."""
    import trimesh

    frames, tips = P.frames(), {}
    for p in rows:
        path = Path(folder) / p['stl']
        need(path.is_file(), f'missing mesh {p["stl"]}')
        need(hashlib.sha256(path.read_bytes()).hexdigest() == p['stl_sha256'], f'{p["stl"]} was changed')
        mesh = trimesh.load(path, process=True)
        centre = (frames[p['link']] @ [*mesh.center_mass, 1])[:3]
        need(norm(centre - p['center_mm']) < MESH_COM_MM, f'{p["name"]} mesh is elsewhere')
        digit = p['link'].split('_')[0]
        if p['name'] in (f'{digit}_dip_tip', 'thumb_ip_tip'):
            tips[digit] = {'end': float(mesh.bounds[1][1]), 'palmar': float(mesh.bounds[0][2])}
    need(tips.keys() == set(P.DIGITS), 'expected one hard tip per digit')
    return tips


def check_live(m):
    """Rebuild the CAD and compare every record. Catches edits after the export."""
    from slim.assembly import collect

    live = {p.name: p for p in collect('mechanism', m['modules'])}
    need(live.keys() == {p['name'] for p in m['parts']}, 'part list differs from the current builders')
    for p in m['parts']:
        q = live[p['name']]
        same = (q.link == p['link'] and q.material == p['material'] and q.process == p['process']
                and q.meta.get('mass_g') == p['meta'].get('mass_g')
                and np.isclose(q.shape.Volume(1e-6), p['volume_mm3'], rtol=1e-4)
                and np.allclose(q.shape.Center().toTuple(), p['center_mm'], atol=2e-3))
        need(same, f'stale export, {p["name"]} differs from the current builder')


def check_part(p, frames=None):
    """Validate one part's builder, link, transforms, and pose_mode.

    `slim/electronics.py` sets `POSED_WORLD = True` for deformable looms, which
    causes `slim/assembly.py` to tag all electronics parts `posed_world` even at
    neutral. Accept only:
      - non-deformable `rigid` Slim link parts,
      - `posed_world` reference electronics envelopes (never weighed), and
      - the verified fixed palm electronics solids (`FIXED_ELECTRONICS`).
    Reject any deformable weighed part, any moving non-reference `posed_world`
    part, and any unexpected `posed_world` non-reference object.
    """
    need(p['builder'].startswith('slim.'), f'{p["name"]} comes from {p["builder"]}')
    need(p['link'] in P.LINKS, f'{p["name"]} rides on unknown link {p["link"]!r}')
    if 'body' in p:
        need(p['body'] == p['link'], f'{p["name"]} body {p["body"]!r} differs from link {p["link"]!r}')
    if frames is not None and 'body_from_stl' in p and 'world_from_stl' in p:
        lhs = frames[p['link']] @ np.asarray(p['body_from_stl'])
        need(np.allclose(lhs, p['world_from_stl'], atol=1e-5, rtol=0),
             f'{p["name"]} has inconsistent STL transforms')

    mode = p.get('pose_mode')
    meta = p.get('meta') or {}
    deformable = bool(meta.get('deformable'))
    is_ref = p['process'] == 'reference' and p['group'] != 'drive'

    if deformable:
        need(is_ref, f'{p["name"]} is deformable and cannot be weighed as a rigid part')
        need(mode == 'posed_world', f'{p["name"]} is deformable and cannot be marked rigid')
        need(p['group'] == 'electronics' and p['builder'] == 'slim.electronics.build',
             f'{p["name"]} is a deformable part outside slim.electronics')
        return

    if mode == 'rigid':
        if not is_ref:
            need(not meta.get('keepout'), f'{p["name"]} is a keepout and cannot be weighed')
        return

    if mode == 'posed_world':
        need(p['group'] == 'electronics' and p['builder'] == 'slim.electronics.build',
             f'{p["name"]} is not a rigid Slim link part (posed_world outside slim.electronics)')
        if is_ref:
            need(bool(meta.get('keepout')) or meta.get('role') in REFERENCE_ELECTRONICS_ROLES,
                 f'{p["name"]} is an unrecognized posed_world reference body')
            return
        need(p['link'] == 'palm',
             f'{p["name"]} is a dynamic/moving non-reference posed_world part on {p["link"]}')
        need(not meta.get('keepout'), f'{p["name"]} is a keepout and cannot be weighed')
        need(p['name'] in FIXED_ELECTRONICS,
             f'{p["name"]} is an unexpected posed_world non-reference part')
        return

    raise Rejected(f'{p["name"]} is not a rigid Slim link part (pose_mode={mode!r})')


def load(path, *, partial=False, live=True):
    path = Path(path)
    m = json.loads(path.read_text())
    complete = check_header(m, partial)
    rows = m['parts']
    parts = {p['name']: p for p in rows}
    need(len(parts) == len(rows), 'duplicate part names')
    frames = P.frames()
    for p in rows:
        check_part(p, frames)
    check_stations(parts, m['modules'])
    tips = check_files(path.parent, rows)
    if live:
        check_live(m)
    return build(rows, tips, complete)


def build(rows, tips, complete):
    inverse = {k: np.linalg.inv(t) for k, t in P.frames().items()}
    points, rotors = {k: [] for k in P.LINKS}, {}
    groups, assumed, skipped = Counter(), Counter(), []
    omitted_counts, omitted_vol = Counter(), Counter()
    density_table = {}
    advisories = []
    massed_parts = 0
    for p in rows:
        meta = p.get('meta') or {}
        if p['process'] == 'reference' and p['group'] != 'drive':
            skipped.append(p['name'])     # connector keepouts, rear taps, deformable looms
            role = meta.get('role', 'reference')
            omitted_counts[role] += 1
            omitted_vol[role] += float(p.get('volume_mm3', 0.0))
            continue
        need(not meta.get('deformable'), f'{p["name"]} is deformable and cannot be weighed as a rigid part')
        need(not meta.get('keepout'), f'{p["name"]} is a keepout and cannot be weighed')
        g, rho = grams(p)
        advisories.extend(material_advisories(p))
        need(np.isfinite(g) and g > 0, f'{p["name"]} has no positive mass')
        c = (inverse[p['link']] @ [*p['center_mm'], 1])[:3] / 1000
        points[p['link']].append((g / 1000, c))
        groups[p['group']] += g
        massed_parts += 1
        if rho:
            assumed[p['material']] += g
            density_table[p['material']] = rho
        if p['group'] == 'drive' and meta['role'] == 'rotor':
            rotors[p['link']] = g / 1000, c
    links = {}
    for k, v in points.items():
        total = sum(g for g, _ in v)
        links[k] = total, sum(g * c for g, c in v) / total if total else np.zeros(3)
    omitted_by_role = {
        role: {'count': omitted_counts[role], 'volume_mm3': round(omitted_vol[role], 2)}
        for role in sorted(omitted_counts)
    }
    return Model(links, rotors, dict(groups), dict(assumed), tips, sorted(skipped), complete,
                 massed_parts=massed_parts, omitted_by_role=omitted_by_role,
                 density_table=density_table, advisories=tuple(dict.fromkeys(advisories)))
