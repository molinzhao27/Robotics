"""Check the R120 L8 little-finger endpoint and an independent offline press. Moves no hardware.

    python -m slim.simulation.little_seat.check path --working <export> --plate <export> --out path.json
    python -m slim.simulation.little_seat.check tap  --working <export> --plate <export> --out <folder>
    python -m slim.simulation.little_seat.check pad  --working <export> --method <folder> --tap <folder>/tap.json --out pad.json

`path`  rest through the open and both approach poses to the little seat, and the exact reverse.
`tap`   tools.working_grip.pinch_tap unchanged, given this pose in memory only. Reads where the pads really press,
        repeats at harder squeezes and 1 degree joint errors, and measures every recorded frame on both hands.
`pad`   how far the soft pad moves toward its motor under those loads. Elements come from the pad study in `--method`.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import types
from unittest import mock

import numpy as np

from slim import profile as P

HERE = Path(__file__).resolve().parent
CUP, PAD, MOTOR, LINK = 'plate_little_dip_cup', 'thumb_ip_pad', 'drive_little_dip_stator', 'little_pip_link'
METHOD_SHA = {'pad_elastomer_fea.py': 'd3b23a4e9464fb35914c30782f839f661eb0dd060f95d92effef6cb3f3d2e9e5', 'pad_clearance_map.json': '26dc85e092a32ce39b76962200f5284653b415cfe4c82381463cc3a650ad8362'}
SQUEEZES_MM = (1.5, 2.2, 3.0)
ERRORS = [(j, s) for j in ('little_spread', 'little_mcp', 'thumb_opposition', 'thumb_cmc') for s in (-1, 1)]


def candidate() -> dict:
    return json.loads((HERE / 'candidate.json').read_text())


def poses(c=None) -> dict:
    c, neutral_fingers = c or candidate(), P.pose('pinch_little')
    return dict(rest=P.pose('rest'), transit=c['transit_deg'], pregrasp=neutral_fingers | c['pregrasp_deg'],
                near=neutral_fingers | c['near_deg'], seat=neutral_fingers | c['seat_deg'])


def hands(working, plate):
    from slim.architecture import motion_guard
    from tools.working_hand import motion
    yield 'working', motion.Hand(working)
    yield 'plate', motion_guard.Guard(plate)


def path(a) -> dict:
    c, out = candidate(), {}
    q = poses(c)
    for name, g in hands(a.working, a.plate):
        for way, kw in (('approach', dict(goal_meets='little')), ('retreat', dict(start_meets='little'))):
            legs = [q[key] for key in c[way]]
            r = g.check(legs, **kw)
            out[f'{name} {way}'] = dict(accepted=r.accepted, verdict=r.verdict, reasons=r.reasons, scene_sha256=r.scene_sha256,
                                        tight=[leg['tight'] for leg in r.legs])
    return out


# ---- the tap ---------------------------------------------------------------
class Watch:
    """Stands in for the mujoco module inside pinch_tap. Calls pass through unchanged, each step is then read."""

    def __init__(self, geoms):
        import mujoco
        self.mj, self.geoms, self.rows = mujoco, geoms, []

    def __getattr__(self, k):
        return getattr(self.mj, k)

    def mj_step(self, m, d):
        self.mj.mj_step(m, d)
        f, hits = np.zeros(6), []
        for k, c in enumerate(d.contact):
            a, b = (self.geoms[m.geom(int(g)).name] for g in (c.geom1, c.geom2))
            if {a, b} != {CUP, PAD}:
                continue
            self.mj.mj_contactForce(m, d, k, f)
            if f[0] <= 1e-6:
                continue
            w = c.frame.reshape(3, 3).T @ f[:3] * (1 if b == CUP else -1)           # on the little pad, world axes
            F = [d.body(x) for x in ('little_dip', 'thumb_ip')]
            hits.append((f[0], *((b.xmat.reshape(3, 3).T @ (c.pos - b.xpos) * 1e3) for b in F), F[0].xmat.reshape(3, 3).T @ w))
        self.rows.append((d.time, hits))


def loaded(rows, span=(1.1, 1.5)) -> dict | None:
    """Force-weighted contact point in both pad frames over the hold, or None if the pads do not press all along."""
    held = [h for t, h in rows if span[0] <= t < span[1]]
    if not held or not all(held):
        return None
    N = np.array([sum(x[0] for x in h) for h in held])
    at = [np.array([sum(x[0] * x[i] for x in h) / n for h, n in zip(held, N)]) for i in (1, 2)]
    F = np.array([sum(x[3] for x in h) for h in held])
    return dict(normal_N=round(float(N.mean()), 3), little_mm=at[0].mean(0).round(2).tolist(), thumb_mm=at[1].mean(0).round(2).tolist(),
                force_on_little_N=F.mean(0).round(3).tolist(), drift_mm=round(float(np.ptp(at[0], axis=0).max()), 3))


class Bench:
    def __init__(self, manifest: Path):
        import mujoco
        import trimesh
        from slim.simulation import inertia, rig
        from tools.working_grip import pinch_tap as T
        from tools.working_grip.manifest import load_verified_working_416
        c = candidate()['sources']
        self.T, self.rig = T, rig.load('slim')
        data, pieces, _, _ = load_verified_working_416(self.rig, manifest, expected_manifest_sha256=c['working_manifest_sha256'],
                                                       expected_wire_stamp=c['wire_stamp'])
        self.bvh = {}
        for p in data['parts']:
            if p['name'] in (CUP, PAD):
                m = trimesh.load_mesh(p['stl'], force='mesh')
                m.apply_transform(np.asarray(p['body_from_stl']))
                self.bvh[p['name']] = T._make_bvh(m)
                if p['name'] == CUP:
                    self.edge = float(m.vertices[:, 1].min())
        xml, self.geoms = T._build_full_cad_self_contact_xml(self.rig, inertia.resolve(self.rig, data), pieces)
        self.model = mujoco.MjModel.from_xml_string(xml)

    def tap(self, pose, squeeze=1.5) -> dict:
        T, w = self.T, Watch(self.geoms)
        with mock.patch.dict(P.POSES, pinch_little=pose), mock.patch.object(T, 'OVER_TRAVEL_MM', squeeze), mock.patch.object(T, 'mj', w):
            plan = T._compute_closure_plan(self.rig, 'pinch_little', 'little_dip', self.bvh[CUP], self.bvh[PAD])
            r, _ = T._simulate_tap_case(self.rig, self.model, self.geoms, 'pinch_little', plan['q_tap_deg'], q_release_deg_dict=plan['q_open_deg'])
        at = loaded(w.rows)
        return dict(squeeze_mm=squeeze, loaded=at, from_skirt_edge_mm=at and round(at['little_mm'][1] - self.edge, 2),
                    **{k: r[k] for k in ('steady_hold_fn_N', 'steady_hold_ft_N', 'peak_intended_fn_N', 'peak_torque_Nm', 'torque_sat_s',
                                         'forbidden_contact_count', 'clean_release_ok', 'max_profile_limit_violation_deg')})


def held(r) -> bool:
    return bool(r['loaded'] and r['clean_release_ok'] and not r['forbidden_contact_count'] and r['peak_torque_Nm'] <= .21)


def frames(g, rows) -> dict:
    """Every recorded frame and the straight line to the next one. Only the two pads that press are left out."""
    from slim.architecture import motion_guard as G
    pairs = [(a, b) for a, b in g.pairs if {a.key[2], b.key[2]} != {'little_dip', 'thumb_ip'} or not a.key[1] == b.key[1] == 'pad']
    kinds = [g._kind(a, b, set()) for a, b in pairs]
    need, bad, tight, curl = np.array([G.NEED[k] for k in kinds]), [], {}, 9e9
    for i, (a, b) in enumerate(zip(rows, rows[1:])):
        why = G._screen_leg(a, b)
        leg = g._leg(a, b, pairs, need, kinds)
        if why or leg['state'] != 'clear':
            bad.append(dict(leg=i, screen=why, state=leg['state'], cause=leg['cause'], below=leg['below_target'][:2]))
        for k, v in leg['tight'].items():
            tight[k] = min(tight.get(k, v), v, key=lambda x: x['gap_mm'])
        curl = min(curl, *P.curl_gaps(dict(zip(P.JOINTS, map(float, a)))).values())
    return dict(frames=len(rows), pairs=len(pairs), left_out=len(g.pairs) - len(pairs), wrong=bad, tight=tight, curl_mm=round(float(curl), 2))


def tap(a) -> dict:
    from slim.simulation.little_seat import recipe as R
    a.out.mkdir(parents=True, exist_ok=True)
    c, q, manifest = candidate(), poses(), a.working / 'manifest.json'
    b, out = Bench(manifest), dict(cases={}, recipe_sha256=R.FILE_SHA)
    cases = [dict(case=f'squeeze {s}', **b.tap(q['seat'], s)) for s in SQUEEZES_MM]
    cases += [dict(case=f'{j} {s:+d} deg', **b.tap(q['seat'] | {j: q['seat'][j] + s})) for j, s in ERRORS]
    out['cases']['seat'] = cases
    out['seat_held'] = f"{sum(map(held, cases))} of {len(cases)}"
    with mock.patch.dict(P.POSES, pinch_little=q['seat']), mock.patch.object(b.T, 'PINCH_POSES', ('pinch_little',)):
        audit = b.T.run_pinch_tap_audit(manifest, expected_manifest_sha256=c['sources']['working_manifest_sha256'],
                                        expected_wire_stamp=c['sources']['wire_stamp'], trajectories_dir=a.out)
    t = a.out / 'tap_little.trajectory.json'                                       # its own words would call this the active pose
    d = json.loads(t.read_text()) | dict(pose='little_seat candidate', authoritative=False, candidate_deg=q['seat'])
    (a.out / 'little_seat.trajectory.json').write_text(json.dumps(d) + '\n')
    t.unlink()
    audit['pinch_poses_status'] = 'candidate given in memory, the active profile is unchanged'
    out['audit'] = audit
    rows = np.array([[f['q_deg'][d['joint_names'].index(j)] for j in P.JOINTS] for f in d['frames']])
    out['frames'] = {name: frames(g, rows) for name, g in hands(a.working, a.plate)}
    (a.out / 'tap.json').write_text(json.dumps(out, indent=1, default=str) + '\n')
    return {k: v for k, v in out.items() if k not in ('audit', 'cases')}


# ---- the soft pad ----------------------------------------------------------
KUHN = np.array([[0, 1, 2, 6], [0, 2, 3, 6], [0, 1, 6, 5], [0, 5, 6, 4], [0, 3, 7, 6], [0, 4, 6, 7]])
CORNERS = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])


def _vol6(n, t):
    a, b, c, d = (n[t[:, i]] for i in range(4))
    return np.einsum('ij,ij->i', np.cross(b - a, c - a), d - a)


def tets(m, h):
    """Cubes of side h inside m, each cut in six, with the outer nodes pulled onto the real surface."""
    import trimesh
    lo = m.bounds[0] - .37 * h
    k = np.ceil((m.bounds[1] - lo) / h).astype(int) + 1
    cell = np.stack(np.meshgrid(*map(np.arange, k), indexing='ij'), -1).reshape(-1, 3)
    cell = cell[m.contains(lo + (cell + .5) * h)]
    ids, inv = np.unique((cell[:, None] + CORNERS).reshape(-1, 3), axis=0, return_inverse=True)
    base, t = lo + ids * h, inv.reshape(-1, 8)[:, KUHN].reshape(-1, 4)
    flip = _vol6(base, t) < 0
    t[flip, 1], t[flip, 2] = t[flip, 2].copy(), t[flip, 1].copy()
    f, n = np.unique(np.sort(t[:, [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]]].reshape(-1, 3), 1), axis=0, return_counts=True)
    skin = np.unique(f[n == 1])
    to, far, _ = trimesh.proximity.closest_point(m, base[skin])
    s = (far <= h).astype(float)
    for _ in range(40):                                                            # less pull where an element would go flat
        x = base.copy()
        x[skin] += s[:, None] * (to - base[skin])
        bad = _vol6(x, t) < .12 * h ** 3
        if not bad.any():
            return x, t.astype(np.int32), skin
        s[np.isin(skin, t[bad])] *= .7
    raise ValueError('mesh has flat elements')


def method(folder: Path):
    """The pad study, loaded without its mesher and solver, which this file replaces."""
    for f, want in METHOD_SHA.items():
        if hashlib.sha256((folder / f).read_bytes()).hexdigest() != want:
            raise ValueError(f'{f} is not the pad study this was written for')
    from scipy.sparse.linalg import spsolve
    stub = types.ModuleType('pypardiso')
    stub.spsolve = lambda K, f: spsolve(K.tocsc(), f)
    with mock.patch.dict(sys.modules, gmsh=types.ModuleType('gmsh'), pypardiso=stub):
        s = importlib.util.spec_from_file_location('pad_study', folder / 'pad_elastomer_fea.py')
        s.loader.exec_module(mod := importlib.util.module_from_spec(s))
    return mod, json.loads((folder / 'pad_clearance_map.json').read_text())['per_pad'][CUP]


class Soft:
    """The cast pad at 1 MPa, Poisson 0.495, held on its core. Displacement at E MPa is the answer over E."""

    def __init__(self, study, working: Path, h, loose_mm=0., nu=.495):
        import trimesh
        from scipy import sparse
        from scipy.sparse.linalg import splu
        part = {p['name']: p for p in json.loads((working / 'manifest.json').read_text())['parts']}
        mesh = lambda p: trimesh.load_mesh(working / p['stl']).apply_transform(np.array(p['body_from_stl']))
        self.pad, self.near = mesh(part[CUP]), {k: mesh(part[k]) for k in (MOTOR, LINK)}
        self.x, t, self.skin = tets(self.pad, h)
        core = [p for p in part.values() if p['body'] == 'little_dip' and p['name'] != CUP and p['process'] != 'reference']
        d = np.min([trimesh.proximity.closest_point(mesh(p), self.x[self.skin])[1] for p in core], 0)
        bond, self.outer = self.skin[d <= .30], self.skin[d > .50]
        bond = bond[self.x[bond, 1] >= self.x[bond, 1].min() + loose_mm]
        K, G, V = study._assemble_anp_operators(self.x, t)
        fix = np.zeros((len(self.x), 3), bool)
        fix[bond] = True
        self.free = np.flatnonzero(~fix.ravel())
        K = (K / 2 / (1 + nu) + G.T @ sparse.diags(1 / 3 / (1 - 2 * nu) / np.where(V > 0, V, 1)) @ G).tocsc()
        self.lu = splu(K[self.free][:, self.free], permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0., options=dict(SymmetricMode=True))

    def push(self, at, force, radius=3.):
        r = np.linalg.norm(self.x[self.outer] - at, axis=1)
        w = np.where(r <= radius, np.exp(-.5 * (r / (.6 * radius)) ** 2), 0)
        f = np.zeros_like(self.x)
        f[self.outer] = (w / w.sum())[:, None] * np.asarray(force, float)
        u = np.zeros(f.size)
        u[self.free] = self.lu.solve(f.ravel()[self.free])
        return u.reshape(-1, 3)

    def toward(self, u, row, reach=3.5) -> float:
        """Largest movement along the closing line `row` within reach of its nearest pad point."""
        s = self.skin[np.linalg.norm(self.x[self.skin] - row['pad_pt_local_mm'], axis=1) <= reach]
        return float((u[s] @ np.array(row['dir_pad_to_neighbor_local'])).max())


def loads(pad, at, force) -> dict:
    """2 N as the tap pressed, and 2 N straight in with 0.55 of friction toward the knuckle, the study's worst case."""
    import trimesh
    n = -pad.face_normals[trimesh.proximity.closest_point(pad, [at])[2][0]]
    s = np.array([0, -1., 0]) + n[1] * n
    f = np.asarray(force, float)
    return dict(as_pressed=2 * f / np.linalg.norm(f), worst=2 * (n + .55 * s / np.linalg.norm(s)))


def pad(a) -> dict:
    from slim.simulation.little_seat import recipe as R
    record = json.loads(a.tap.read_text())
    if (record.get('recipe_sha256') != R.FILE_SHA or
            hashlib.sha256((a.working / 'manifest.json').read_bytes()).hexdigest() != R.load()['identity']['working_manifest_sha256']):
        raise R.Refused('tap or working hand does not match this recipe')
    study, row = method(a.method)
    cases = record['cases']
    out = dict(block_test=study._verify_anp_benchmark(), cell_mm=a.cell, rest_gap_mm=row['min_motor_across_sweep']['gap_mm'],
               link_rest_gap_mm=row['min_upstream_link_across_sweep']['gap_mm'], rows=[])
    for loose in (0., 2.5):
        s = Soft(study, a.working, a.cell, loose)
        at = cases['seat'][0]['loaded']
        for load, F in loads(s.pad, at['little_mm'], at['force_on_little_N']).items():
            u = s.push(np.array(at['little_mm']), F)
            m, k = s.toward(u, row['min_motor_across_sweep']), s.toward(u, row['min_upstream_link_across_sweep'])
            out['rows'].append(dict(seat='seat', bond_lost_mm=loose, load=load, force_N=F.round(3).tolist(), motor_move_mm_at_1MPa=round(m, 4), link_move_mm_at_1MPa=round(k, 4),
                                    motor_gap_mm={E: round(out['rest_gap_mm'] - m / E, 3) for E in (1., 1.8, 3.)}, link_gap_mm={E: round(out['link_rest_gap_mm'] - k / E, 3) for E in (1., 1.8, 3.)}))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=('path', 'tap', 'pad'))
    for k in ('working', 'plate', 'method', 'tap', 'out'):
        ap.add_argument(f'--{k}', type=Path)
    ap.add_argument('--cell', type=float, default=.65)
    a = ap.parse_args(argv)
    if a.what in ('path', 'tap'):
        from slim.simulation.little_seat import recipe as R
        R.identify(R.load(), a.working, a.plate)
    r = globals()[a.what](a)
    if a.what != 'tap':
        a.out.write_text(json.dumps(r, indent=1, default=str) + '\n')
    print(json.dumps(r, indent=1, default=str))


if __name__ == '__main__':
    main()
