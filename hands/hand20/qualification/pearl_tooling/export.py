"""Build, measure and write everything from one exported skin:

    python -m qualification.pearl_tooling.export --skin organic_skin.step --out OUT [--final]

It stops with an error if a changed skin breaks a split, a removal path, a wall or a file. `--final` only labels the output.

STEP files hold the assembled position in palm world mm, at mould scale. STL files are turned as they should be printed,
lowest point at Z 0. `manifest.json` lists sizes, turns and checksums for a slicer on another machine.
"""
from __future__ import annotations
import argparse, csv, hashlib, json, sys
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh
from . import cavity as V, parts as T, release as R

BED, GAP = 260., 8.
UP = {'core': (1, 0, 0), 'side_thumb': (-1, 0, 0), 'side_little': (1, 0, 0), 'index': (0, 1, 0), 'middle': (0, 1, 0), 'ring': (0, 1, 0), 'little': (0, 1, 0), 'thumb': tuple(T.AXIS),
      'foot': (0, 1, 0), 'gauge': (0, -1, 0), 'key': (1, 0, 0), 'trial_key': (1, 0, 0), 'trial_core': (1, 0, 0), 'trial_side_thumb': (-1, 0, 0), 'trial_side_little': (1, 0, 0)}
COUNT = {'key': 2, 'trial_key': 2}
PLATES = {'1_trial': ('trial_core', 'trial_side_thumb', 'trial_side_little', 'foot', 'trial_key'), '2_gauge': ('gauge',),
          '3_strips': ('core', 'side_thumb', 'side_little', 'key'), '4_blocks': ('index', 'middle', 'ring', 'little', 'thumb')}
NOTES = {'foot': 'Used by the trial and by the full former. Print once.', 'gauge': 'Wide end down. Low infill is enough.', 'key': 'Two needed.', 'trial_key': 'Two needed.'}
STATIONS = (('wrist, above the lip', (0, 1., 0), 4., None), ('trial band, upper cut', (0, 1., 0), T.TRIAL_CUT, None), ('palm at the knuckles', (0, 1., 0), 76., (-47., 60.)),
            ('index, middle bone', (0, 1., 0), 151., (-46., -19.)), ('middle, middle bone', (0, 1., 0), 158., (-18.8, 6.)), ('ring, middle bone', (0, 1., 0), 149., (6., 32.2)),
            ('little, middle bone', (0, 1., 0), 122., (30., 60.)), ('thumb, last bone', tuple(T.AXIS), 126., (-120., -50.)))


def build(skin):
    """Inside of the skin, and all parts."""
    body, wire = V.cavity(skin); parts = T.former(T.lined(body, wire)); parts |= T.trial(T.lined(body, wire, (T.TRIM['top'], T.TRIAL_CUT)))
    return body, parts | {'foot': T.foot(wire), 'key': T.key(), 'trial_key': T.key(T.TRIAL_TOP - 1.), 'gauge': T.gauge()}


def turn(name):
    """Rotation that brings the print direction up."""
    z = np.array(UP[name], float); z /= np.linalg.norm(z); x = np.cross([0, 0, 1.] if abs(z[2]) < .9 else [0, 1., 0], z); x /= np.linalg.norm(x); return np.array([x, np.cross(z, x), z])


def orient(name, m):
    M = np.eye(4); M[:3, :3] = turn(name); q = m.copy(); q.apply_transform(M); lo, hi = q.bounds; M[:3, 3] = (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]); q = m.copy(); q.apply_transform(M); return q, M


def printing(m, wall=None):
    n, a = m.face_normals, m.area_faces; z = m.triangles_center[:, 2]; bed = (n[:, 2] < -.999) & (z < .02); s = lambda deg: round(float(a[(n[:, 2] < -np.sin(np.radians(deg))) & ~bed].sum()), 1)
    if wall is not None:                    # how much of that is on the surface that shapes the skin
        k = np.flatnonzero((n[:, 2] < -np.sin(np.radians(45.5))) & ~bed & (a > 1e-6)); k = k[trimesh.proximity.closest_point(wall, m.triangles_center[k])[1] < .02] if len(k) else k
    return dict(mould_face_beyond_45_mm2=None if wall is None else round(float(a[k].sum()), 1), bed_mm2=round(float(a[bed].sum()), 1), beyond_45_mm2=s(45.5), beyond_60_mm2=s(60.), size_mm=np.ptp(m.bounds, axis=0).round(2).tolist())


def plate(names, S):
    """Rows, tallest footprint first."""
    todo = sorted((n for k in names for n in [k] * COUNT.get(k, 1)), key=lambda n: -np.ptp(S[n].bounds[:, 1])); x = y = row = 0.; out = []
    for n in todo:
        w, h = np.ptp(S[n].bounds[:, :2], axis=0)
        if x and x + w > BED - 20: x, y, row = 0., y + row + GAP, 0.
        q = S[n].copy(); q.apply_translation((x - q.bounds[0][0], y - q.bounds[0][1], 0)); out.append(q); x += w + GAP; row = max(row, h)
    p = trimesh.util.concatenate(out); lo, hi = p.bounds; p.apply_translation((BED / 2 - (lo[0] + hi[0]) / 2, BED / 2 - (lo[1] + hi[1]) / 2, 0))
    if (p.bounds[0][:2] < 5).any() or (p.bounds[1] > BED - 5).any(): raise ValueError(f'{names} do not fit one bed')
    return p


def surface(skin, M):
    """Distance from the inside of the skin, lip included, to the assembled pieces as meshed for printing. Mould scale."""
    k = V.SHRINK; body = trimesh.util.concatenate([M[n] for n in (*T.JOINTS, *T.STRIPS)]); p, i = trimesh.sample.sample_surface(skin, 24000, seed=4)
    y = skin.triangles_center[:, 1]; own = np.flatnonzero((y > (T.LIP[0] - .01) * k) & (y < (T.LIP[1] + .01) * k)); q, j = trimesh.sample.sample_surface(skin, 6000, face_weight=np.where(np.isin(np.arange(len(y)), own), skin.area_faces, 0.), seed=5)
    p, i = np.r_[p, q], np.r_[i, j]; n = skin.face_normals[i]          # the lip is small, so it gets samples of its own
    _, d, f = trimesh.proximity.closest_point(body, p); inside = (n * body.face_normals[f]).sum(1) < -.5       # faces that look at each other
    seam = (abs(abs(p[:, 0]) - T.CORE) < .5) & (p[:, 1] < T.JOINT + .5) | (abs(p[:, 1] - T.JOINT) < .5) | (abs(p @ T.AXIS - T.THUMB_D) < .5) | (abs(p @ (1, *T.WEB[1:]) + T.WEB[0]) < .6)
    for x, a in T.WEBS: seam |= (abs(p[:, 0] - x - a * (p[:, 1] - 102)) < .5) & (p[:, 1] > T.JOINT - .5)
    lip = (p[:, 1] > (T.LIP[0] - .01) * k) & (p[:, 1] < (T.LIP[1] + .01) * k); up = p[:, 1] > (V.HEM + .1) * k; r = lambda q: dict(p99=round(float(np.percentile(d[q], 99)), 4), max=round(float(d[q].max()), 4), samples=int(q.sum()))
    return dict(skin_inside_to_former_mm=r(inside & up & ~lip & ~seam), lip_to_groove_mm=r(inside & lip & ~seam))


def lanes(m):
    """Least plastic between the driver lanes, insert pockets and the outside, and between neighbouring lanes."""
    near = trimesh.proximity.closest_point; L = {}; out = {}
    for n in T.JOINTS:
        p, d, a = T.lane(n); h = p - T.SEAT * d; q = a + (h - a) * np.linspace(0, 1, 60)[:, None]; i = p + d * np.linspace(.5, T.INSERT[1], 12)[:, None]
        q = q[q[:, 0] < -T.CORE - 1.] if n == 'thumb' else q[q[:, 1] > V.END + 8.]     # past the open end
        L[n] = q; out[n] = dict(lane_to_outside_mm=round(float((near(m, q)[1] - T.BORE).min()), 2), insert_to_outside_mm=round(float((near(m, i)[1] - T.INSERT[0]).min()), 2))
    f = lambda a, b: round(float(np.linalg.norm(L[a][:, None] - L[b][None], axis=2).min() - 2 * T.BORE), 2)
    return dict(per_joint=out, between=dict(index_thumb=f('index', 'thumb'), middle_ring=f('middle', 'ring')))


def lip_depth(m):
    """How far the lip stands in from the skin just beside it, nominal size. Zero would be a break in the ring."""
    k = V.SHRINK; cut = lambda y: m.section(plane_origin=(0, y * k, 0), plane_normal=(0, 1, 0)).to_2D(to_2D=np.array([[1., 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]]))[0].polygons_full[0]
    floor = cut(sum(T.LIP) / 2); out = {}
    for name, y in (('arm side', T.LIP[0] - .05), ('finger side', T.LIP[1] + .05)):
        o = cut(y).exterior; p = [floor.exterior.interpolate(t, normalized=True) for t in np.linspace(0, 1, 240, endpoint=False)]; d = np.array([o.distance(q) for q in p]) / k; i = int(d.argmin())
        out[name] = dict(least_mm=round(float(d[i]), 2), at_xz=[round(p[i].x, 1), round(p[i].y, 1)], mean_mm=round(float(d.mean()), 2), most_mm=round(float(d.max()), 2), share_under_0p3=round(float((d < .3).mean()), 2))
    return out | dict(inside_length_mm=round(float(floor.exterior.length) / k, 2), grooved=bool(cut(T.LIP[1] + .05).area - floor.area > 40))


def stations(body, skin):
    """Tape measurements: bare former, and the coated form at the wall the CAD asks for."""
    rows = []
    for name, n, s, x in STATIONS:
        n = np.array(n, float); n /= np.linalg.norm(n); e = np.array([n[1], -n[0], 0]); g = []
        for t in (body.triangles, skin.triangles):
            t = t if x is None else t[((t[:, :, 0] > x[0]) & (t[:, :, 0] < x[1])).all(1)]; p = R.cut(t, n, s * V.SHRINK); g.append(R.hull_girth(np.c_[p @ e, p[:, 2]]))
        rows.append(dict(station=name, along_mm=s, former_mm=round(g[0], 1), coated_mm=round(g[1], 1), difference_mm=round(g[1] - g[0], 1), mean_wall_mm=round((g[1] - g[0]) / 2 / np.pi, 2)))
    return rows


def problems(rep):
    """What must hold for any skin these parts are cut from."""
    out = []; need = lambda ok, text: None if ok else out.append(text)
    need(rep['lip_depth']['grooved'], 'the skin has no wrist lip, use the part exported by slim.assembly')
    need(abs(rep['lip_depth']['inside_length_mm'] - T.GIRTHS[0]) < .5, 'the lip is not the length the gauge was made for')
    for n, r in rep['release'].items(): need(r['lip_stretch_percent'] == 0, f'{n} cannot pass the lip without stretch')
    for n, r in rep['removal_paths'].items(): need(r['overlap_mm'] < .02, f'{n} hits {r.get("against")} on its way out')
    for n, r in rep['surface'].items(): need(r['samples'] > 200 and r['max'] < .15, f'{n} is {r["max"]}')
    for n, r in rep['plastic']['per_joint'].items(): need(min(r.values()) >= 1.2, f'thin plastic at the {n} screw')
    need(min(rep['plastic']['between'].values()) >= 1.2, 'two driver lanes are too close')
    for n, r in rep['parts'].items():
        need(r['step_valid'] and r['step_solids'] == 1 and r['step_volume_error'] < 1e-3, f'{n}.step does not come back as the same solid'); need(r['stl_closed'] and r['stl_bodies'] == 1 and r['stl_volume_error'] < .004, f'{n}.stl is not one closed body')
        need((r['print']['mould_face_beyond_45_mm2'] or 0) < 150, f'{n} needs support on a mould face')
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--skin', required=True); ap.add_argument('--out', required=True); ap.add_argument('--final', action='store_true'); o = ap.parse_args(); out = Path(o.out)
    for d in ('step', 'stl', 'plates'): (out / d).mkdir(parents=True, exist_ok=True)
    skin, info = V.load(o.skin); info['status'] = 'final' if o.final else 'provisional'; solid, P = build(skin); M = {n: V.mesh(s, .012, .1) for n, s in P.items()}; S, rows = {}, {}
    body, skin = V.mesh(solid, .02, .15), V.mesh(skin.scale(V.SHRINK), .015, .12); shaped = {*T.JOINTS, *T.STRIPS, *(n for n in P if n.startswith('trial_') and n != 'trial_key')}
    for n, s in P.items():
        cq.exporters.export(cq.Workplane(obj=s), str(out / 'step' / f'{n}.step')); back = cq.importers.importStep(str(out / 'step' / f'{n}.step')).val()
        q, X = orient(n, M[n]); S[n] = q; q.export(out / 'stl' / f'{n}.stl'); z = trimesh.load(out / 'stl' / f'{n}.stl')
        rows[n] = dict(count=COUNT.get(n, 1), volume_mm3=round(s.Volume(), 1), step_volume_error=round(abs(back.Volume() / s.Volume() - 1), 7), step_solids=len(back.Solids()), step_valid=back.isValid(),
                       stl_volume_error=round(abs(z.volume / s.Volume() - 1), 6), stl_closed=bool(z.is_watertight and z.is_winding_consistent), stl_bodies=int(z.body_count), triangles=len(z.faces),
                       world_to_print=X.round(6).tolist(), print=printing(q, body.copy().apply_transform(X) if n in shaped else None), note=NOTES.get(n, ''))
    for n, names in PLATES.items(): plate(names, S).export(out / 'plates' / f'{n}.stl')
    full = {n: M[n] for n, _ in R.ORDER}; one = R.one_piece(body.triangles); lip = R.lip_length()
    line = [dict(girth_mm=g, height_from_narrow_end_mm=round(T.gauge_height(g), 1), lip_stretch_percent=round(100 * (g / T.GIRTHS[0] - 1), 1)) for g in T.GIRTHS]
    rep = dict(schema='hand20.pearl_tooling.v1', status='CAD only. Nothing printed, cast, stretched or released', pose='neutral', scale=V.SHRINK, skin=info,
               lip_inside_length_mm=dict(finished=T.GIRTHS[0], at_mould_scale=round(lip, 2)), one_piece_former=one | dict(lip_stretch_percent=round(100 * (one['least_peak_girth_mm'] / lip - 1), 1)),
               release=R.girths(full), removal_paths=R.paths(full), surface=surface(skin, M), plastic=lanes(body), lip_depth=lip_depth(body), gauge=line, tape=stations(body, skin), cast_volume_ml=round(skin.volume / 1e3, 1), parts=rows)
    rep['problems'] = problems(rep); (out / 'report.json').write_text(json.dumps(rep, indent=1) + '\n')
    with open(out / 'tape_measurements.csv', 'w', newline='') as f: w = csv.DictWriter(f, list(rep['tape'][0])); w.writeheader(); w.writerows(rep['tape'])
    manifest(out, rows, info); print(json.dumps({k: rep[k] for k in ('skin', 'one_piece_former', 'surface', 'plastic', 'lip_depth', 'cast_volume_ml', 'problems')}, indent=1))
    if rep['problems']: sys.exit('NOT USABLE: ' + '; '.join(rep['problems']))


def manifest(out, rows, info):
    files = {str(p.relative_to(out)): dict(bytes=p.stat().st_size, sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sorted(out.rglob('*')) if p.is_file() and p.name != 'manifest.json'}
    (out / 'manifest.json').write_text(json.dumps(dict(schema='hand20.pearl_tooling_manifest.v1', status='Not sliced, not printed', skin=info, printer='Anycubic Kobra X, 260 x 260 x 260, 0.4 mm nozzle', units='mm',
        settings='PETG, 0.16 mm layers, 4 walls, 15 % gyroid, no support inside. Suggestions, not sliced here', do_not='Rotate, scale or slice on macOS', plates={k: list(v) for k, v in PLATES.items()},
        parts={n: {k: r[k] for k in ('count', 'volume_mm3', 'world_to_print', 'print', 'note')} for n, r in rows.items()}, files=files), indent=1) + '\n')


if __name__ == '__main__': main()
