"""Prove the exported mold from its STEP and STL files, with controls that must fail.

Every check reads the files back. Volumes are mm3 and distances mm. The peel
figures are rigid overlap: how much rubber has to give, not a stress or a force.
"""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import cadquery as cq
import numpy as np
import trimesh
from manifold3d import Manifold, Mesh
from scipy.spatial import cKDTree

from qualification.thumb_pad_tool import tool
from qualification.thumb_pad_tool.build import NAMES, sha
from handcad.core import place
from slim import thumb
from slim.architecture import stack
from slim.profile import drive_frame
from slim.tipshape import thumb_core_station

# core93 release. The mold is only valid for this pad.
PINNED = {
    'SHA256SUMS': None,
    'assembly.step': None,
    'reference/thumb_ip_pad.stl': '8746d269199af1b933cb4b236021836717c1cb31477b19e8872e064a2ba32fb1',
    'reference/thumb_ip_blade.stl': '884f50bb00f2c35face0d9dfdee53b9d64e48a3996f5b80b6a97b6cb533b2372',
    'stl/thumb_ip_tip.stl': '6534a2e81ac8ebe0b0f04df5a68687f147730bc4deb2a5674dcc0bf87efbe914',
}
LEAVES = {"block": (0, 0, -1), "lid": (0, 0, 1), "slide": (0, -1, 0), "shoe": (0, 0, 1)}


def mesh_of(shape: cq.Shape, tol=.01, angle=.1) -> trimesh.Trimesh:
    v, f = shape.copy().tessellate(tol, angle)
    m = trimesh.Trimesh([p.toTuple() for p in v], f, process=False)
    m.merge_vertices(digits_vertex=6)
    f = m.faces
    m.update_faces((f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0]))
    m.remove_unreferenced_vertices()
    return m


def solid_of(m: trimesh.Trimesh) -> Manifold:
    s = Manifold(Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
    if s.is_empty() or abs(s.volume() / m.volume - 1) > 1e-3:
        raise ValueError(f'mesh did not load as a solid: {s.status()}')
    return s


def overlap(a: Manifold, b: Manifold) -> float:
    return max(0., (a ^ b).volume())


def canonical(source_dir: Path, pad: cq.Shape) -> dict:
    """Same pad in the hashed release STEP, the hashed STL and today's source."""
    sums = dict(reversed(l.split(maxsplit=1)) for l in (source_dir / 'SHA256SUMS').read_text().splitlines())
    hashes = {n: hashlib.sha256((source_dir / n).read_bytes()).hexdigest() for n in PINNED}
    ok = all(hashes[n] == sums[n] for n in PINNED if n != 'SHA256SUMS')
    ok &= all(v is None or hashes[n] == v for n, v in PINNED.items())
    world = place(pad, drive_frame('thumb_ip'))
    want = np.array(sorted(v.toTuple() for v in world.Vertices()))
    solids = cq.importers.importStep(str(source_dir / 'assembly.step')).val().Solids()
    tree, hits = cKDTree(want), []
    for i, s in enumerate(solids):                 # Corner match, so no slow volume calls
        if len(s.Faces()) == len(pad.Faces()):
            p = np.array([v.toTuple() for v in s.Vertices()])
            if tree.query(p)[0].max() < 5e-3:
                hits.append((i, s, float(tree.query(p)[0].max())))
    if len(hits) != 1:
        return {'passed': False, 'reason': f'{len(hits)} matching solids in assembly.step'}
    i, twin, corner = hits[0]
    a, b = mesh_of(world, .003, .05), mesh_of(twin, .003, .05)
    local = mesh_of(pad, .003, .05)                # The release STL is in the thumb_ip body frame
    ref = trimesh.load(source_dir / 'reference/thumb_ip_pad.stl', force='mesh')
    gaps = {}
    for name, a, other in (('release_step', a, b), ('release_stl', local, ref)):
        p = trimesh.sample.sample_surface(other, 2000, seed=1)[0]
        q = trimesh.sample.sample_surface(a, 2000, seed=2)[0]
        gaps[name] = round(float(max(near(a, p).max(),
                                     near(other, q).max())), 4)
    return {'passed': bool(ok and max(gaps.values()) < .06 and gaps['release_step'] < .02
                           and abs(a.volume / b.volume - 1) < 5e-4),
            'sha256': hashes, 'assembly_solid_index': i, 'faces': len(twin.Faces()),
            'corner_error_mm': round(corner, 6), 'surface_gap_mm': gaps,
            'volume_mm3': {'source': round(a.volume, 2), 'release_step': round(b.volume, 2),
                           'release_stl': round(ref.volume, 2)}}


def closed_mold(parts, pad_shape, pad, solids, pad_solid) -> dict:
    """No part overlaps another or the pad, and the tool wets the whole pad."""
    pairs = {f'{a}/{b}': round(overlap(solids[a], solids[b]), 4)
             for a, b in itertools.combinations(solids, 2)}
    into = {n: round(overlap(s, pad_solid), 4) for n, s in solids.items()}
    p, f = trimesh.sample.sample_surface_even(pad, 12000, seed=3)
    owner, d = own(parts, p)
    n = pad.face_normals[f]
    draw = {}
    for k, name in enumerate(parts):
        mine = (owner == k) & (d < .02)
        # 0.08 is 4.6 degrees: above mesh facets, below any real hook on this pad.
        bad = mine & (n @ np.array(LEAVES[name], float) < -.08)
        draw[name] = {'pad_area_mm2': round(pad.area * mine.mean(), 1),
                      'undercut_area_mm2': round(pad.area * bad.mean(), 2)}
    gap = pad.area * float((d >= .02).mean())
    # Control: the same slide lifted along +Z catches the buttons, flank and nose lip.
    mine = (owner == list(parts).index('slide')) & (d < .02)
    control = pad.area * float((mine & (n[:, 2] < -.02)).mean())
    return {'passed': max(pairs.values()) < .3 and max(into.values()) < .6                 # Mesh chord error over 900 mm2
           
            and draw['block']['undercut_area_mm2'] == 0 and draw['slide']['undercut_area_mm2'] < .5
            and draw['lid']['undercut_area_mm2'] < 2
            and gap < 40 and control > 20,
            'part_overlap_mm3': pairs, 'overlap_with_pad_mm3': into, 'draw': draw,
            'pad_area_mm2': round(pad.area, 1), 'pad_area_facing_gates_vents_or_fit_gaps_mm2': round(gap, 1),
            'control_slide_pulled_up_undercut_mm2': round(control, 1)}


def near(m: trimesh.Trimesh, points) -> np.ndarray:
    """Exact distance from points to a triangle mesh."""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    data, xyz, cells = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
    xyz.SetData(numpy_to_vtk(np.array(m.vertices, float), deep=True))
    cells.SetData(3, numpy_to_vtkIdTypeArray(m.faces.astype(np.int64).ravel(), deep=True))
    data.SetPoints(xyz)
    data.SetPolys(cells)
    find = vtk.vtkStaticCellLocator()
    find.SetDataSet(data)
    find.BuildLocator()
    hit, cell, i, j, d2, out = [0.] * 3, vtk.vtkGenericCell(), vtk.reference(0), vtk.reference(0), vtk.reference(0.), []
    for p in np.asarray(points, float):
        find.FindClosestPoint(p, hit, cell, i, j, d2)
        out.append(float(d2) ** .5)
    return np.array(out)


def own(parts, points):
    d = np.stack([near(m, points) for m in parts.values()])
    return d.argmin(0), d.min(0)


def ripple() -> float:
    """How far the source core bulges toward the nose, against a rearward pull."""
    y = np.linspace(tool.thumb._CORE_Y0, tool.pad_end() - 3.1, 400)
    st = [thumb_core_station(float(v), tool.pad_end() - 3.) for v in y]
    side = np.array([[q['xc'] + q['wx'], q['wx'] - q['xc'], -q['z_bot'], q['z_top']] for q in st])
    return float((side - np.minimum.accumulate(side)).max())


def release(solids, pad: Manifold) -> dict:
    """Open the mold in order. Then a one-piece core, lifted, as the control."""
    steps = (.1, .25, .5, 1., 2., 4., 8., 16., 32.)

    def pull(name, d, against):
        return round(max(overlap(solids[name].translate(tuple(t * c for c in d)), against) for t in steps), 3)
    shut = {n: s for n, s in solids.items()}
    r = {'1_block_down': {'pad': pull('block', (0, 0, -1), pad),
                          **{n: pull('block', (0, 0, -1), shut[n]) for n in ('lid', 'slide', 'shoe')}},
         '2_lid_up': {'pad': pull('lid', (0, 0, 1), pad), **{n: pull('lid', (0, 0, 1), shut[n]) for n in ('slide', 'shoe')}},
         '3_slide_back': {'pad': pull('slide', (0, -1, 0), pad), 'shoe': pull('slide', (0, -1, 0), shut['shoe'])}}
    # The shoe is what still hooks: the front half of each button rim, 0.4 wide.
    shoe = pull('shoe', (0, 0, 1), pad)
    bump, whole = ripple(), solids['slide'] + solids['shoe']
    lift = round(max(overlap(whole.translate((0, 0, t)), pad) for t in steps), 2)
    back = round(max(overlap(whole.translate((0, -t, 0)), pad) for t in steps), 2)
    return {'passed': max(v for q in r.values() for v in q.values()) < 1.
            and bump < .08 and shoe < 1.2 and min(lift, back) > 6 * shoe,
            'rigid_overlap_mm3': {**r, '4_shoe_up': {'pad': shoe}}, 'slide_ripple_mm': round(bump, 3),
            'button_rim_hook_mm': .4,
            'control_one_piece_core_mm3': {'lifted': lift, 'pulled_back': back}}


def support(solids) -> dict:
    """Before the pour the shoe hangs over an empty cavity. Every way out must be shut."""
    ways = {'down': (0, 0, -1), 'up': (0, 0, 1), 'left': (-1, 0, 0), 'right': (1, 0, 0), 'nose': (0, 1, 0), 'back': (0, -1, 0)}
    held = solids['slide'] + solids['block']

    def play(d, frame):
        for t in np.arange(.05, 1.01, .05):
            if overlap(solids['shoe'].translate(tuple(float(t) * c for c in d)), frame) > .01:
                return round(float(t), 2)
        return None
    tilt = {}
    for name, axis in (('roll', 1), ('pitch', 0), ('yaw', 2)):      # 6 degrees about its middle
        c = np.array([-1., 19., -3.3])
        for sign in (-1, 1):
            m = trimesh.transformations.rotation_matrix(np.radians(6 * sign), np.eye(3)[axis], c)[:3]
            tilt[f'{name}{sign:+d}'] = round(overlap(solids['shoe'].transform(m), held), 3)
    r = {k: play(d, held) for k, d in ways.items()}
    bare = solids['slide'] - Manifold.cube((20., 5., 1.4)).translate((-9.5, 16.91, -3.52))
    control = play(ways['down'], bare)
    return {'passed': all(v is not None and v <= .4 for v in r.values()) and min(tilt.values()) > .01
            and control is None, 'free_play_mm': r, 'overlap_at_6_deg_mm3': tilt,
            'control_no_rails_drop': 'falls free' if control is None else control}


def peaks(m: trimesh.Trimesh, up, floor=.05) -> list[dict]:
    """High points that hold air: surface maxima with liquid underneath.

    Prominence is the height a bubble would have to drop to get out.
    """
    up = np.asarray(up, float) / np.linalg.norm(up)
    h = m.vertices @ up
    order = np.argsort(-h, kind='stable')
    parent, top, out = {}, {}, []

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    near = m.vertex_neighbors
    for i in order:
        parent[i], top[i] = i, i
        for j in near[i]:
            if j in parent:
                a, b = find(i), find(j)
                if a != b:
                    if h[top[a]] > h[top[b]]:
                        a, b = b, a
                    out.append((top[a], h[top[a]] - h[i]))
                    parent[a] = b
    out.append((order[0], np.inf))
    return [{'at': m.vertices[i].round(2).tolist(), 'prominence_mm': round(float(min(p, 99.)), 3)}
            for i, p in out if p > floor and m.vertex_normals[i] @ up > .2]


def air(pad_shape: cq.Shape) -> dict:
    """Air can only leave at the open ends of the riser, runner and two button vents."""
    ch = tool.channels()
    inside = tool.box(*tool.X, 0., 60., *tool.Z)
    back = tool.box(*tool.X, tool.TAB, 60., *tool.Z)
    full = pad_shape.fuse(ch['runner'].intersect(inside), ch['riser'].intersect(inside),
                          *ch['vents'].intersect(back).Solids())
    novent = pad_shape.fuse(ch['runner'].intersect(inside), ch['riser'].intersect(inside))
    # A high point is open on an outer rear face. Air left in the runner never reaches the pad.
    exits = lambda q: q['at'][1] < .01 or q['at'][0] < -8.
    liquid, blind = mesh_of(full), mesh_of(novent)
    made, flat = peaks(liquid, tool.UP), peaks(liquid, (0, 0, 1))
    unvented = [q for q in peaks(blind, tool.UP) if not exits(q)]
    trapped = [q for q in made if not exits(q)]
    return {'passed': not trapped and len(unvented) == 2 and
            any(not exits(q) for q in flat), 'pouring_lean_deg': tool.TILT, 'open_high_points': made,
            'trapped': trapped, 'control_no_button_vents_trapped': unvented,
            'control_poured_lying_flat_trapped': [q for q in flat if not exits(q)],
            'liquid_mm3': {'pad': round(pad_shape.Volume(), 1), 'with_channels': round(full.Volume(), 1)}}


def walls(shapes, pad_shape) -> dict:
    """Closest approach of each hole to the wet cavity and to the outside."""
    ch, ext = tool.channels(), {}
    holes = {f'bolt_{i}': tool.rod((x, y, -20), (0, 0, 1), 40, 1.7) for i, (x, y) in enumerate(tool.BOLTS, 1)}
    pegs = {f'peg_{i}': tool.rod((x, y, tool.PARTING), (0, 0, 1), 2.8, 2.4) for i, (x, y) in enumerate(tool.PEGS, 1)}
    room = tool.slide_raw(tool.SIDE, tool.FACE)
    d = {f'{n}/pad': h.distance(pad_shape) for n, h in {**holes, **pegs}.items()}
    d |= {f'{n}/runner': h.distance(ch['runner']) for n, h in {**holes, **pegs}.items() if h.Center().x < 0}
    d |= {f'{n}/slide': h.distance(room) for n, h in {**holes, **pegs}.items()}
    # Stop at the pad edge. Past it the gate is inside the nose, not in a wall.
    d['runner/slide'] = ch['runner'].intersect(tool.box(-90, -6.4, -90, 90, -90, 90)).distance(room)
    foot = cq.Face.makePlane(200, 200, (0, tool.FOOT, 0), tuple(tool.UP))
    d |= {f'{n}/foot': h.intersect(tool.box(*tool.X, 0, 60, *tool.Z)).distance(foot)
          for n, h in {**holes, 'pad': pad_shape, 'runner': ch['runner']}.items()}
    d['pad/block_back'] = pad_shape.BoundingBox().zmin - tool.Z[0]
    d['pad/lid_back'] = tool.Z[1] - pad_shape.BoundingBox().zmax
    d['bolt/side'] = min(min(x - tool.X[0], tool.X[1] - x) for x, _ in tool.BOLTS) - 1.7
    d = {k: round(float(v), 2) for k, v in d.items()}
    low = min(d, key=d.get)
    return {'passed': d[low] >= 1.2, 'thinnest': [low, d[low]], 'walls_mm': d}


def printing(out: Path) -> dict:
    """Bed contact and downward faces, from the STL files to be sliced."""
    r, ok = {}, True
    for key, name in NAMES.items():
        m = trimesh.load(out / 'stl' / f'{name}.stl', force='mesh')
        z = m.triangles_center[:, 2]
        steep = (m.face_normals[:, 2] < -np.sin(np.radians(45.5))) & (z > .3)
        # Only adjacency between steep faces counts as one shelf.
        adj = m.face_adjacency[steep[m.face_adjacency].all(1)]
        group = trimesh.graph.connected_components(adj, nodes=np.flatnonzero(steep), min_len=1) if steep.any() else []
        worst = max((float(m.area_faces[g].sum()) for g in group), default=0.)
        bed = float(m.area_faces[(z < .01) & (m.face_normals[:, 2] < -.99)].sum())
        r[name] = {'bed_contact_mm2': round(bed, 1), 'past_45_deg_mm2': round(float(m.area_faces[steep].sum()), 2),
                   'largest_shelf_mm2': round(worst, 2),
                   'shelf_height_mm': sorted({round(float(v), 1) for v in z[steep]})[:8]}
        ok &= m.is_watertight and abs(m.bounds[0][2]) < 1e-4 and worst < 5 and bed > 40
    return {'passed': bool(ok), 'parts': r}


def fit(pad_shape, core) -> dict:
    """How the real pad is held on the real core, and what stays reachable."""
    blade, area, control = thumb._blade(), [], []
    for x, y in thumb._BUTTONS:
        ledge = lambda r: tool.rod((x, y, -3.30), (0, 0, 1), .02, r).intersect(core).Volume() / .02
        area.append(ledge(1.5))
        control.append(ledge(1.2))                 # A plain Ø2.4 peg has nothing to hold on to
    screws = [thumb._low_head().translate((x, y, thumb._HEAD_SEAT)) for x, y in thumb._SCREWS]
    key = [tool.rod((x, y, thumb._HEAD_SEAT + .5), (0, 0, 1), 40, 1.5) for x, y in thumb._SCREWS]
    rotor = [tool.rod((stack.FRONT + .5, y, z), (1, 0, 0), 40, 1.25) for y, z in stack.ROTOR_YZ]
    dist = {'core': pad_shape.distance(core), 'blade': pad_shape.distance(blade),
            'tip_screws': min(pad_shape.distance(s) for s in screws),
            'tip_screw_key_d3': min(pad_shape.distance(s) for s in key),
            'rotor_screw_driver_d2.5': min(pad_shape.distance(s) for s in rotor)}
    p = solid_of(mesh_of(pad_shape))
    hit = {'core': overlap(p, solid_of(mesh_of(core))), 'blade': overlap(p, solid_of(mesh_of(blade)))}
    return {'passed': min(area) > 1. and max(control) < .02 and max(hit.values()) < .3
            and dist['tip_screw_key_d3'] > .3,
            'button_ledge_under_head_mm2': [round(a, 2) for a in area],
            'full_ring_would_be_mm2': round(np.pi * (1.5 ** 2 - 1.2 ** 2), 2),
            'control_headless_peg_mm2': [round(a, 3) for a in control],
            'head_squeeze_through_core_hole_percent': round(100 * (1 - 2.4 / 3.), 1),
            'gap_blade_over_button_mm': round(thumb._BLADE_Z[0] - pad_shape.intersect(
                tool.box(-5, 6, 15, 19, -3, 0)).BoundingBox().zmax, 3),
            'nominal_gap_mm': {k: round(float(v), 3) for k, v in dist.items()},
            'overlap_mm3': {k: round(float(v), 5) for k, v in hit.items()}}


def verify(out: Path, source_dir: Path | None) -> dict:
    """Without the release folder the pad match is left out and the report cannot pass."""
    build = json.loads((out / 'build.json').read_text())
    shapes = {k: cq.importers.importStep(str(out / 'step' / f'{n}.step')).val().Solids()[0]
              for k, n in NAMES.items()}
    src = tool.source()
    parts = {k: mesh_of(s) for k, s in shapes.items()}
    pad = mesh_of(src['pad'])
    solids, pad_solid = {k: solid_of(m) for k, m in parts.items()}, solid_of(pad)
    jobs = {
        'canonical_pad': lambda: canonical(source_dir, src['pad']),
        'closed_mold': lambda: closed_mold(parts, src['pad'], pad, solids, pad_solid),
        'release': lambda: release(solids, pad_solid), 'support': lambda: support(solids), 'air': lambda: air(src['pad']),
        'walls': lambda: walls(shapes, src['pad']), 'printing': lambda: printing(out),
        'fit': lambda: fit(src['pad'], src['core'])}
    checks = {}
    if source_dir is None:
        del jobs['canonical_pad']
    for name, job in jobs.items():
        t = time.perf_counter()
        checks[name] = job()
        print(f"{name}: {'pass' if checks[name]['passed'] else 'FAIL'} in {time.perf_counter() - t:.1f} s", flush=True)
    size = pad.extents
    report = {
        'component': 'thumb_ip_pad', 'variant': 'slim bare', 'passed': source_dir is not None and all(c['passed'] for c in checks.values()),
        'checks': checks, 'build': build,
        'shrink_sensitivity_mm': {f'{p}%': (size * p / 100).round(3).tolist() for p in (.2, .5, 1., 1.5)},
        'pad_size_mm': size.round(3).tolist()}
    (out / 'verification.json').write_text(json.dumps(report, indent=1, default=lambda v: v.item()) + '\n')
    return report


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--mechanism', type=Path, required=True, help='Released slim/mechanism folder')
    a = p.parse_args()
    report = verify(a.out, a.mechanism)
    sys.exit(not report['passed'])
