"""Inspect the five as-exported soft parts at the registered unloaded pinches.

Distances use full STL triangles. Projected area is a measure of local surface
shape at an *excess gap*, without a deformation model. These numbers cannot
predict elastic contact area, pressure under a load, friction or grip.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.reach import load_table
from slim.wiring import shapes, simulate


def require(ok, why):
    if not ok:
        raise ValueError(why)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def angles(n):
    x, y, z = n
    return np.degrees([np.arctan2(x, np.hypot(y, z)), np.arctan2(y, -z)])


def height(tri, dx, count, threshold):
    """Maximum signed height on each projected ray. Clip only by the opposite support bound."""
    tri = tri[tri[:, :, 2].max(axis=1) >= threshold].copy()
    tri[:, :, :2] = tri[:, :, :2] / dx + count
    depth = np.full((2*count+1, 2*count+1), -np.inf)
    for a, b, c in tri:
        u, v = b-a, c-a
        det = u[0]*v[1] - u[1]*v[0]
        if abs(det) < 1.e-13:
            continue
        xmin, ymin = np.maximum(0, np.ceil(np.minimum(np.minimum(a[:2], b[:2]), c[:2]))).astype(int)
        xmax, ymax = np.minimum(2*count, np.floor(np.maximum(np.maximum(a[:2], b[:2]), c[:2]))).astype(int)
        if xmax < xmin or ymax < ymin:
            continue
        x = np.arange(xmin, xmax+1) - a[0]
        y = np.arange(ymin, ymax+1)[:, None] - a[1]
        s, t = (x*v[1] - y*v[0])/det, (y*u[0] - x*u[1])/det
        mask = (s >= -1.e-9) & (t >= -1.e-9) & (s+t <= 1.+1.e-9)
        old = depth[ymin:ymax+1, xmin:xmax+1]
        np.maximum(old, a[2] + s*u[2] + t*v[2], where=mask, out=old)
    return depth


def local_area(cup, pad, points, n, dx):
    """Count parallel rays with separation within 0.10, 0.25, 0.50 or 1.0 mm of closest."""
    mid = np.mean(points, axis=0)
    gap = np.linalg.norm(points[1]-points[0])
    x = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    x /= np.linalg.norm(x)
    y = np.cross(n, x)
    first = (cup-mid) @ np.array([x, y, n]).T
    second = (pad-mid) @ np.array([x, y, -n]).T
    count = int(np.ceil(9./dx))
    lim = -gap - 1.000001
    a = height(first, dx, count, lim - second[:, :, 2].max())
    b = height(second, dx, count, lim - first[:, :, 2].max())
    sep = -a-b
    require(abs(np.min(sep)-gap) < .001, 'raster and nearest witnesses disagree')
    rows = []
    for delta in (.10, .25, .5, 1.):
        mask = sep <= gap + delta
        ix, iy = np.nonzero(mask)
        require(len(ix) and min(ix.min(), iy.min()) > 0 and max(ix.max(), iy.max()) < count*2,
                'projected surface patch cropped')
        rows.append(dict(excess_mm=delta, projected_area_mm2=float(mask.sum()*dx**2),
                         widths_mm=[float((np.ptp(i)+1)*dx) for i in (iy, ix)]))
    return dict(grid_mm=dx, min_gap_mm=float(np.min(sep)), patches=rows)


class Pads:
    def __init__(self, root, parents, working_sha256):
        import fcl
        from tools.working_hand import core
        path = root/'manifest.json'
        require(digest(path) == working_sha256, 'working manifest changed')
        proof = core.verify(root, parents)
        m = json.loads(path.read_text())
        require(m.get('variant') == 'working' and m.get('pose') == 'neutral' and m['units'] == 'mm'
                and m['diagnostic'] is False and not m['errors'] and m['joint_degrees'] == P.pose()
                and m['skeleton_sha256'] == G.profile_sha(), 'wrong neutral working export')
        rows = {p['name']: p for p in m['parts']}
        moving = shapes.world()
        require(len(rows) == len(m['parts']) == 416 and len(moving) == 25 and moving.keys() <= rows.keys()
                and all(len(v) == 4 for v in moving.values()), 'incomplete scene or wire bank')
        self.source = dict(manifest_sha256=digest(path), skeleton_sha256=G.profile_sha(), parents=proof['parents'],
                           wire_stamp=simulate.stamp(), parts=len(rows), pad_sha256={},
                           method_sha256=digest(Path(__file__)))
        require(self.source['wire_stamp'] == proof['parents']['wire_stamp'], 'production wire bank mismatch')
        self.local, self.objects = {}, {}
        for d in P.DIGITS:
            name = 'thumb_ip_pad' if d == 'thumb' else f'plate_{d}_dip_cup'
            p = rows[name]
            link = 'thumb_ip' if d == 'thumb' else d+'_dip'
            require(p['link'] == link and p['process'] == 'cast' and p['pose_mode'] == 'rigid',
                    'wrong cast pad ' + name)
            transform = np.array(p['body_from_stl'])
            require(np.allclose(P.frames()[link] @ transform, p['world_from_stl'], atol=1.e-7, rtol=0),
                    'wrong local transform ' + name)
            mesh = G._stl(root/p['stl'], p['stl_sha256'])
            self.local[d] = mesh @ transform[:3, :3].T + transform[:3, 3]
            self.source['pad_sha256'][name] = p['stl_sha256']
            verts = self.local[d].reshape(-1, 3)
            faces = np.arange(len(verts), dtype=np.int32).reshape(-1, 3)
            bvh = fcl.BVHModel()
            bvh.beginModel(len(verts), len(faces))
            bvh.addSubModel(verts, faces)
            bvh.endModel()
            self.objects[d] = fcl.CollisionObject(bvh)

    def measure(self, d, q, details=False):
        import fcl
        frames = P.frames(q)
        A, B = frames[d+'_dip'], frames['thumb_ip']
        a, b = self.objects[d], self.objects['thumb']
        for obj, transform in [(a, A), (b, B)]:
            obj.setTransform(fcl.Transform(transform[:3, :3], transform[:3, 3]))
        r = fcl.DistanceResult()
        gap = float(fcl.distance(a, b, fcl.DistanceRequest(enable_nearest_points=details), r))
        require(np.isfinite(gap) and gap > 0., 'penetrating or invalid pads ' + d)
        if not details:
            return gap
        pts = np.asarray(r.nearest_points)
        dv = pts[1] - pts[0]
        require(abs(np.linalg.norm(dv) - gap) < 1.e-6, 'nearest point mismatch')
        n = dv / np.linalg.norm(dv)
        out = dict(gap_mm=gap, world_witness_mm=pts, normal_finger_to_thumb=n)
        for key, T, point, unit in [('finger', A, pts[0], n), ('thumb', B, pts[1], -n)]:
            normal = T[:3, :3].T @ unit
            lat, pitch = angles(normal)
            out[key] = dict(lateral_deg=lat, pitch_deg=pitch, normal=normal,
                            point_mm=T[:3, :3].T @ (point-T[:3, 3]))
        return out

    def inspect(self, d, pre, near, end):
        row = self.measure(d, end, True)
        f, t = row['finger'], row['thumb']
        mouth = float(self.local[d][:, :, 1].min())
        inset = float(f['point_mm'][1] - mouth)
        require(all(abs(z['lateral_deg']) <= 45. and -30. <= z['pitch_deg'] <= 80. for z in (f,t))
                and row['gap_mm'] <= .25 and f['point_mm'][1] >= 10.5 and inset >= 1.5
                and f['point_mm'][2] < 0. and t['point_mm'][2] < 1.5
                and (d != 'little' or f['point_mm'][0] < -5.), 'wrong pad landing ' + d)
        ids = [k for k in P.JOINTS if not k.startswith(d+'_')]
        require(all(near[k] == end[k] for k in ids), 'non-stationary opposing digit')
        trace = []
        for a,b in [(pre,near), (near,end)]:
            values = [self.measure(d, {j:a[j]+s*(b[j]-a[j]) for j in P.JOINTS}) for s in np.linspace(0,1,41)]
            require(np.max(np.diff(values)) < 0., 'non-monotone closure ' + d)
            trace.append(values)
        require(abs(trace[0][0]-row['gap_mm']-8.) <= .06 and trace[1][0] > .4, 'lost backoff')
        F = P.frames(end)
        cup, pad = [self.local[key] @ F[link][:3,:3].T + F[link][:3,3]
                    for key,link in [(d, d+'_dip'), ('thumb','thumb_ip')]]
        pts, n = row['world_witness_mm'], row['normal_finger_to_thumb']
        grids = [local_area(cup, pad, pts, n, dx) for dx in (.025,.05)]
        closing, arms = np.zeros(3), {}
        for j in P.joints():
            if j.digit in (d,'thumb'):
                k = int(j.digit == 'thumb')
                tf = F[j.name]
                r = np.cross(tf[:3,:3] @ j.axis, pts[k] - tf[:3,3])
                sign = 1 if k else -1
                closing += sign*r*np.radians(end[j.name] - near[j.name])
                arms[j.name] = float(sign*(r @ n))
        approach = np.degrees(np.arccos(np.clip(-closing @ n / np.linalg.norm(closing), -1., 1.)))
        require(approach <= 45., 'oblique approach ' + d)
        # Every arm is the signed derivative of the separation in mm/radian.
        # Re-query *all* triangles on both sides of a tiny perturbation. If the
        # active witness changes the difference from the tangent stays visible.
        h = 1.e-4
        numerical = {j: (self.measure(d,end | {j:end[j]+h}) - self.measure(d,end | {j:end[j]-h}))/(2.*h)
                     for j in arms}
        tangent = {j: float(np.radians(arm)) for j,arm in arms.items()}
        sensitivity = dict(step_deg=h, tangent_mm_per_deg=tangent, numerical_mm_per_deg=numerical,
                           max_abs_difference_mm_per_deg=max(abs(numerical[j]-tangent[j]) for j in arms),
                           sum_abs_mm_per_deg=sum(map(abs,tangent.values())))
        return row | dict(cup_y_min_mm=mouth, pulp_inset_mm=inset, trace_mm=trace, approach_deg=approach,
                          normal_moment_arm_mm=arms, separation_sensitivity=sensitivity, projection=grids)


def run(working, parents, working_sha256, table_path, output, verify=None):
    pads = Pads(working, parents, working_sha256)
    table = load_table(table_path)
    require(len(table['paths']) == len({p['id'] for p in table['paths']}) == 44, 'missing or duplicate paths')
    knots = {}
    for path in table['paths']:
        for w in path['waypoints']:
            q = dict(zip(P.JOINTS, w['q_deg'], strict=True))
            require(q == knots.setdefault(w['name'],q), 'inconsistent waypoint ' + w['name'])
    poses = {}
    if verify is not None:
        from slim.reach.refit import replay
        checks = {r['id']: r for r in json.loads(verify.read_text())}
        require(set(checks) == {p['id'] for p in table['paths']}, 'wrong route set for local fit regression')
        pads.source.update(verify_sha256=digest(verify), refit_sha256=digest(Path(__file__).with_name('refit.py')))
    for d in P.FINGERS:
        keys = [f'pregrasp_{d}', f'pregrasp_{d}_near', f'contact_{d}']
        for k in keys:
            require(all(knots[k][j] == knots[k+'+fan'][j] for j in P.JOINTS if j.startswith((d+'_','thumb_'))),
                    'idle fan changed active chain')
        require(knots[keys[-1]] == P.pose('pinch_'+d), 'unregistered pose ' + d)
        poses[d] = pads.inspect(d, *(knots[k] for k in keys))
        if verify is not None:
            hit = checks['rest>contact_'+d]['touchdown']
            require(hit['pair'] == ['plate_'+d+'_dip_cup', 'thumb_ip_pad']
                    and abs(hit['exact_gap_mm']-poses[d]['gap_mm']) <= .05, 'CAD and working pad disagreement')
            fit = replay(pads, d, [knots[k] for k in keys], hit)
            require(fit['fixed_idle_axes'] == 12 and abs(fit['projected_gap_mm']-.17) < .00002,
                    'failed separated-seed regression')
            poses[d]['local_fit'] = fit
        print(d, 'gap', poses[d]['gap_mm'], 'approach', poses[d]['approach_deg'], flush=True)
    data = dict(schema='slim.reach.landing/1', source=pads.source, geometry_key=table['geometry_key'],
                waypoints_sha256=digest(table_path), poses=poses,
                method='Both fans share identical active digits. Each trace has 41 samples from pregrasp to near and 41 from near to target. Projection counts parallel rays within the stated excess gap in an 18 mm square centred on the nearest pair. Signed lever arms use equal and opposite hypothetical unit normals.',
                limits='Unloaded digital geometry with positive separation. No material model, pressure under load, grip or motion approval. See the separate full-scene motion and wire audits.')
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(data, indent=1, allow_nan=False, default=lambda x:x.tolist())+'\n')


if __name__ == '__main__':
    from tools.working_hand import core
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('bare', 'plate', 'working'):
        parser.add_argument('--'+name, type=Path, required=True)
        parser.add_argument('--'+name+'-sha256', required=True)
    parser.add_argument('--table', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--verify', type=Path, help='also exercise the local fitting method with native CAD witnesses')
    a = parser.parse_args()
    parents = core.load_parents(a.bare, a.bare_sha256, a.plate, a.plate_sha256)
    run(a.working, parents, a.working_sha256, a.table, a.out, a.verify)
