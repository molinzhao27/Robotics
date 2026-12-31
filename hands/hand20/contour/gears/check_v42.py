"""Integrated v4.2 Contour gear audit: emitted GLB/STEP phase & interference check + live CAD check
against actual Metal v4.2, Cable c0.3 (0.45 mm SS), and Layout v42 across all 8 gear drives.

Portable: auto-discovers sibling ../layout, ../metal, ../cable with zero hardcoded personal paths.
Usage:
  check_v42.py glb <glb_dir>       # audit emitted contour_v42_{neutral,graceful,fist,pinch_index}.glb
  check_v42.py phase               # verify pinion_angle() on all 8 joints (native + mirrored) via Manifold3D
  check_v42.py mount               # audit all 8 gear drives vs actual Metal v4.2 + Cable c0.3 ss045 in CAD
"""
from __future__ import annotations
import onecpu
onecpu.limit_one_thread()

import json
import os
import struct
import sys
import time
from pathlib import Path
import numpy as np
import fcl
import manifold3d as mf

HERE = Path(__file__).resolve().parent
CONTOUR = HERE.parent
RES = HERE / 'results'
RES.mkdir(exist_ok=True)

FINGERS = ('index', 'middle', 'ring', 'little')
JOINTS_8 = tuple(f'{d}_{j}' for d in FINGERS for j in ('mcp', 'pip'))


# ------------------------------------------------------------------ GLB reader
def load_glb_meshes(path: Path) -> dict[str, tuple[np.ndarray, np.ndarray, str]]:
    """Read a Contour v4.2 GLB back into mm coordinates (undoing the root -90deg X, 0.001 scale node)."""
    data = path.read_bytes()
    magic, ver, length = struct.unpack_from('<III', data, 0)
    assert magic == 0x46546C67 and ver == 2, f'Not glTF 2.0: {path}'
    jlen, jtype = struct.unpack_from('<II', data, 12)
    assert jtype == 0x4E4F534A
    js = json.loads(data[20:20 + jlen].decode('utf-8'))
    boff = 20 + jlen
    blen, btype = struct.unpack_from('<II', data, boff)
    assert btype == 0x004E4942
    blob = data[boff + 8:boff + 8 + blen]

    def read_acc(idx):
        acc = js['accessors'][idx]
        bv = js['bufferViews'][acc['bufferView']]
        off = bv.get('byteOffset', 0) + acc.get('byteOffset', 0)
        dt = {5126: np.float32, 5125: np.uint32, 5123: np.uint16}[acc['componentType']]
        cnt = acc['count']
        cols = {'SCALAR': 1, 'VEC3': 3}[acc['type']]
        arr = np.frombuffer(blob, dtype=dt, count=cnt * cols, offset=off)
        return arr.reshape(cnt, cols) if cols > 1 else arr

    # Vertices inside primitives are in Contour world mm (root node applies scale 0.001 + X rot at render time)
    out = {}
    for node in js['nodes']:
        if 'mesh' not in node:
            continue
        mesh = js['meshes'][node['mesh']]
        prim = mesh['primitives'][0]
        v = read_acc(prim['attributes']['POSITION']).astype(np.float64)
        f = read_acc(prim['indices']).astype(np.int64).reshape(-1, 3)
        link = node.get('extras', {}).get('link', '')
        out[node['name']] = (v, f, link)
    return out


def make_fcl(v: np.ndarray, f: np.ndarray):
    m = fcl.BVHModel()
    m.beginModel(len(v), len(f))
    m.addSubModel(v, f)
    m.endModel()
    return fcl.CollisionObject(m, fcl.Transform())


def fcl_dist(a, b) -> float:
    req = fcl.DistanceRequest(enable_nearest_points=False)
    res = fcl.DistanceResult()
    return float(fcl.distance(a, b, req, res))


def fcl_collide_depth(a, b) -> tuple[bool, float]:
    req = fcl.CollisionRequest(num_max_contacts=8, enable_contact=True)
    res = fcl.CollisionResult()
    n = fcl.collide(a, b, req, res)
    if n == 0:
        return False, 0.0
    depth = max((abs(c.penetration_depth) for c in res.contacts), default=0.0)
    return True, float(depth)


def to_manifold(v: np.ndarray, f: np.ndarray) -> mf.Manifold | None:
    _, idx, inv = np.unique(np.round(v, 5), axis=0, return_index=True, return_inverse=True)
    vv = v[idx]
    ff = inv.reshape(-1)[f]
    ff = ff[(ff[:, 0] != ff[:, 1]) & (ff[:, 1] != ff[:, 2]) & (ff[:, 0] != ff[:, 2])]
    m = mf.Manifold(mf.Mesh64(vert_properties=vv, tri_verts=ff.astype(np.uint64)))
    return m if m.status() == mf.Error.NoError else None


def classify_pair(gname: str, other: str) -> str:
    """Classify a gear-part vs non-gear-part contact as an intentional mating seat, duplicate part, or unintended interference."""
    # gname format: gear_<digit>_<joint>_<part>
    toks = gname.split('_')
    d, j = toks[1], toks[2]
    gpart = '_'.join(toks[3:])
    same_digit = f'_{d}_' in other or other.startswith(f'metal_{d}_') or other.startswith(f'c03_{d}_')
    if not same_digit:
        return 'UNINTENDED_CROSS_DIGIT_OR_PALM'
    # Duplicate hardware emitted by both gears and metal v4.2 in assemble.py
    if gpart == 'dowel' and f'{j}_dowel' in other:
        return 'DUPLICATE_HARDWARE_DOWEL'
    if gpart in ('pin_gear', 'pin_wire') and f'{j}_pin' in other:
        return 'DUPLICATE_HARDWARE_PIN'
    # Intentional mating seats / journals / fasteners / thread engagements:
    if gpart == 'bearing' and any(k in other for k in (f'{j}_cap',)):
        return 'seat_bearing_in_cap'
    if gpart == 'gear_shim' and any(k in other for k in (f'{j}_cap', f'{j}_bush')):
        return 'seat_shim_at_cheek'
    if gpart in ('pin_gear', 'pin_wire') and any(k in other for k in (f'{j}_bush', f'{j}_cap')):
        return 'seat_pin_in_bush'
    if gpart == 'dowel' and any(k in other for k in ('proximal_body', 'middle_body', f'{j}_grub')):
        return 'seat_dowel_in_child_hub'
    if gpart == 'joint_gear' and any(k in other for k in ('proximal_body', 'middle_body', f'{j}_wheel', f'{j}_dowel', f'{j}_cap', f'{j}_bush', f'{j}_grub')):
        return 'seat_shaft_in_hub_or_wheel'
    if gpart in ('hub', 'pinion_shim', 'rotor_screws') and any(k in other for k in (f'{j}_motor', f'{j}_rotor')):
        return 'seat_hub_on_motor_rotor'
    if gpart == 'centre_screw' and any(k in other for k in (f'{j}_motor', f'{j}_rotor')):
        return 'seat_centre_screw_in_rotor'
    return 'UNINTENDED_SAME_DIGIT'


def audit_glb(glb_dir: Path, poses=('neutral', 'rest', 'graceful', 'fist', 'pinch_index'), out_json: Path | None = None):
    """Audit all 8 gear meshes and mounts in emitted Contour v4.2 GLBs."""
    t0 = time.time()
    report = {'glb_dir': str(glb_dir.name), 'poses': {}}

    # Also load poses.json from sibling ../layout/config/poses.json to show exact joint angles
    poses_cfg = json.loads((CONTOUR / 'layout' / 'config' / 'poses.json').read_text())['poses']

    for pose in poses:
        path = glb_dir / f'contour_v42_{pose}.glb'
        meshes = load_glb_meshes(path)
        objs = {n: make_fcl(v, f) for n, (v, f, _) in meshes.items()}
        bboxes = {n: (v.min(0), v.max(0)) for n, (v, _, _) in meshes.items()}

        # 1. Virtual gearing phase alignment (pinion vs joint_gear for all 8 joints)
        mesh_phase = {}
        for jid in JOINTS_8:
            d, j = jid.split('_')
            pn = f'gear_{d}_{j}_pinion'
            gn = f'gear_{d}_{j}_joint_gear'
            pv, pf, _ = meshes[pn]
            gv, gf, _ = meshes[gn]
            dist = fcl_dist(objs[pn], objs[gn])
            hit, depth = fcl_collide_depth(objs[pn], objs[gn])
            pm, gm = to_manifold(pv, pf), to_manifold(gv, gf)
            ov_mm3 = float((pm ^ gm).volume()) if (pm is not None and gm is not None) else None
            q_deg = 0.0
            if pose in poses_cfg and d in poses_cfg[pose]:
                q_deg = float(poses_cfg[pose][d][1 if j == 'mcp' else 2])
            mesh_phase[jid] = {
                'q_deg': q_deg,
                'fcl_dist_mm': round(dist, 4),
                'fcl_collide': hit,
                'fcl_penetration_mm': round(depth, 4),
                'manifold_overlap_mm3': round(ov_mm3, 4) if ov_mm3 is not None else None,
                'phase_aligned': (not hit) and (ov_mm3 is not None and ov_mm3 < 1e-4),
            }

        # 2. All gear parts vs all non-gear parts (metal v4.2, cable c0.3, palm, thumb, linkage)
        gear_names = [n for n in meshes if n.startswith('gear_')]
        other_names = [n for n in meshes if not n.startswith('gear_')]
        unintended = []
        seats = []
        min_by_cat = {'wire_strands': [99.0, '', ''], 'bridges': [99.0, '', ''], 'carrier_body': [99.0, '', ''],
                      'lips_keepers_eyelets': [99.0, '', ''], 'blades_caps': [99.0, '', ''], 'palm_linkage': [99.0, '', '']}

        def cat_of(name: str) -> str | None:
            if 'strand_' in name:
                return 'wire_strands'
            if 'bridge_' in name:
                return 'bridges'
            if 'carrier_body' in name:
                return 'carrier_body'
            if any(k in name for k in ('lip_', 'keeper_', 'eyelet_')):
                return 'lips_keepers_eyelets'
            if any(k in name for k in ('_cap', 'blade', 'rear')):
                return 'blades_caps'
            if any(k in name for k in ('palm_', 'rod_', 'crank_', 'wire_harness_')):
                return 'palm_linkage'
            return None

        for gn in gear_names:
            ga, gb = bboxes[gn]
            for on in other_names:
                oa, ob = bboxes[on]
                # Fast AABB cull at 2.0 mm
                if np.any(ga - ob > 2.0) or np.any(oa - gb > 2.0):
                    continue
                dv = fcl_dist(objs[gn], objs[on])
                cls = classify_pair(gn, on)
                cat = cat_of(on)
                if cat is not None and not cls.startswith('seat_') and dv < min_by_cat[cat][0]:
                    min_by_cat[cat] = [round(dv, 3), gn, on]
                if dv <= 0.005:
                    hit, depth = fcl_collide_depth(objs[gn], objs[on])
                    rec = {'gear': gn, 'other': on, 'dist_mm': round(dv, 4), 'collide': hit, 'penetration_mm': round(depth, 4), 'class': cls}
                    if cls.startswith('UNINTENDED') or cls.startswith('DUPLICATE'):
                        # Compute exact manifold overlap volume if possible
                        gm_ = to_manifold(*meshes[gn][:2])
                        om_ = to_manifold(*meshes[on][:2])
                        if gm_ is not None and om_ is not None:
                            rec['overlap_mm3'] = round(float((gm_ ^ om_).volume()), 4)
                        unintended.append(rec)
                    else:
                        seats.append(rec)

        unintended.sort(key=lambda r: (-r.get('overlap_mm3', 0.0), -r['penetration_mm']))
        report['poses'][pose] = {
            'total_glb_parts': len(meshes),
            'gear_parts': len(gear_names),
            'mesh_phase_alignment': mesh_phase,
            'phase_misaligned_joints': [k for k, v in mesh_phase.items() if not v['phase_aligned']],
            'min_clearance_non_seat_mm': min_by_cat,
            'unintended_contacts_count': len(unintended),
            'unintended_contacts': unintended[:30],
            'intentional_seat_contacts_count': len(seats),
        }
        print(
            f'GLB [{pose}] parts={len(meshes)} misaligned={report["poses"][pose]["phase_misaligned_joints"]} '
            f'unintended={len(unintended)} min_wire={min_by_cat["wire_strands"][0]}mm '
            f'min_bridge={min_by_cat["bridges"][0]}mm min_carrier={min_by_cat["carrier_body"][0]}mm'
        )
        for u in unintended[:8]:
            print('   UNINTENDED:', u)

    report['seconds'] = round(time.time() - t0, 1)
    dst = out_json or (RES / 'v42_glb_audit.json')
    dst.write_text(json.dumps(report, indent=2))
    print('Wrote', dst)


# ------------------------------------------------------------------ Phase verification (all 8 joints, native + mirrored)
def audit_phase():
    """Verify pinion_angle() meshes cleanly (0 overlap, ~0.010 mm gap) vs assemble.py's inverted sign on all 8 joints."""
    import miter as G
    t0 = time.time()
    out = {'joints': {}, 'all_8_fixed_pass': True, 'all_8_inverted_clash': True}

    def tess_mf(shape, tol=0.002, ang=0.25):
        v, f = shape.tessellate(tol, ang)
        v = np.array([p.toTuple() for p in v])
        f = np.array(f)
        m = to_manifold(v, f)
        assert m is not None
        return m

    for jid in JOINTS_8:
        d, j = jid.split('_')
        mirror = G.JOINTS[jid]['side'] < 0
        parts = {p.name: p.shape for p in G.drive(jid, mirror=mirror)}
        pm = tess_mf(parts['pinion'])
        gm = tess_mf(parts['joint_gear'])
        # Trim away non-toothed hub/shaft for fast boolean
        pm = pm.trim_by_plane((0., 1., 0.), -5.6)
        gm = gm.trim_by_plane((-1., 0., 0.), 3.2) if mirror else gm.trim_by_plane((1., 0., 0.), 3.2)

        qs = (0.0, 22.5, 45.0, 67.5, 87.0 if jid == 'little_mcp' else (95.0 if j == 'mcp' else 110.0))
        fixed_res, inverted_res = {}, {}
        for q in qs:
            # Child flexion +q is rotation by -q about +X in both native and YZ-mirrored frames
            g_q = gm.rotate((-q, 0.0, 0.0))
            ang_fix = G.pinion_angle(jid, q, mirror=mirror)
            ang_inv = -ang_fix  # what layout/assemble.py currently emits!
            p_fix = pm.rotate((0.0, ang_fix, 0.0))
            p_inv = pm.rotate((0.0, ang_inv, 0.0))
            ov_fix = float((p_fix ^ g_q).volume())
            gap_fix = float(p_fix.min_gap(g_q, 0.05))
            ov_inv = float((p_inv ^ g_q).volume())
            fixed_res[f'{q:g}'] = {'pinion_deg': ang_fix, 'overlap_mm3': round(ov_fix, 5), 'min_gap_mm': round(gap_fix, 4)}
            inverted_res[f'{q:g}'] = {'pinion_deg': ang_inv, 'overlap_mm3': round(ov_inv, 4)}
            if ov_fix > 1e-4 or not (0.008 <= gap_fix <= 0.013):
                out['all_8_fixed_pass'] = False
            if q > 0 and ov_inv < 0.01:
                out['all_8_inverted_clash'] = False

        out['joints'][jid] = {'mirror': mirror, 'fixed_pinion_angle': fixed_res, 'assemble_py_inverted': inverted_res}
        print(
            f'PHASE {jid} (mirror={mirror}): fixed max_ov={max(x["overlap_mm3"] for x in fixed_res.values())} '
            f'gap={[x["min_gap_mm"] for x in fixed_res.values()]} | '
            f'inverted max_ov={max(x["overlap_mm3"] for x in inverted_res.values())} mm3'
        )
    out['seconds'] = round(time.time() - t0, 1)
    (RES / 'v42_phase_audit.json').write_text(json.dumps(out, indent=2))
    print('Wrote', RES / 'v42_phase_audit.json')


# ------------------------------------------------------------------ Live CAD mount audit vs Metal v4.2 + Cable c0.3
def audit_mount_v42():
    """Audit all 8 gear drives in live CAD against actual Metal v4.2 + Cable c0.3 (ss045 0.45mm SS) across poses."""
    import types
    import miter as G
    t0 = time.time()

    # Wire up sibling packages cleanly without external env vars
    hand20_parent = CONTOUR.parents[1]  # hands/
    if str(hand20_parent) not in sys.path:
        sys.path.insert(0, str(hand20_parent))
    cable_src = CONTOUR / 'cable' / 'src'
    if str(cable_src) not in sys.path:
        sys.path.insert(0, str(cable_src))
    os.environ.setdefault('CONTOUR_ROOT', str(CONTOUR / 'layout'))
    cache_dir = Path(os.environ.get('METAL_CACHE', '/tmp/contour_gears_metal_cache'))
    cache_dir.mkdir(parents=True, exist_ok=True)
    os.environ['METAL_CACHE'] = str(cache_dir)

    import api as C_API
    if hasattr(C_API, 'set_variant'):
        C_API.set_variant('ss045')

    from hand20.contour.layout import frames as F, scene as S
    cc_mod = types.ModuleType('contourcad')
    cc_mod.frames = F
    cc_mod.scene = S
    sys.modules['contourcad'] = cc_mod
    sys.modules['contourcad.frames'] = F

    if not (CONTOUR / 'layout' / 'digit' / 'src').is_dir():
        import a1_digit as _a1d
        sys.modules['digit'] = _a1d

    from hand20.contour.metal import adapter as M_ADP

    # Load metal v4.2 link-local meshes for all 4 digits (metal + purchased, excluding spaces)
    metal_local = {d: list(M_ADP.digit_meshes(d, include_owners=('metal', 'purchased'), exclude_spaces=True)) for d in FINGERS}
    # Build all 8 gear drives with proper mirroring
    gear_local = {}
    for d in FINGERS:
        mirror = F.CONFIG['digits'][d]['side'] < 0
        for j in ('mcp', 'pip'):
            gear_local[(d, j)] = [
                (gp.name, gp.link, *S.tess(gp.shape, tol=0.06, ang=0.25))
                for gp in G.drive(f'{d}_{j}', mirror=mirror)
            ]

    SP = F.CONFIG['spread_pivot_local']
    poses = ('neutral', 'graceful', 'fist', 'pinch_index')
    out = {'cable_variant': 'ss045', 'poses': {}}

    for pose in poses:
        q = F.pose(pose)
        M = F.frames(q)

        # Place metal v4.2 in world
        metal_w = {}
        for d in FINGERS:
            for n, l, _, v0, f0 in metal_local[d]:
                T = M[l]
                v = v0 @ T[:3, :3].T + T[:3, 3]
                metal_w[f'metal_{n}'] = (v, f0, make_fcl(v, f0), (v.min(0), v.max(0)))

        # Place cable c0.3 ss045 in world (exclude distal shell)
        cable_w = {}
        for d in FINGERS:
            for cp in C_API.posed_parts(d, q=q, frame='world', include_strands=True):
                if cp.name == 'distal':
                    continue
                v, f0 = S.tess(cp.shape, tol=0.06, ang=0.25)
                cable_w[f'c03_{d}_{cp.name}'] = (v, f0, make_fcl(v, f0), (v.min(0), v.max(0)))

        # Place all 8 gear drives with CORRECT pinion_angle()
        gear_w = {}
        for d in FINGERS:
            side = F.CONFIG['digits'][d]['side']
            mirror = side < 0
            L0 = F.CONFIG['digits'][d]['lengths'][0]
            for j in ('mcp', 'pip'):
                sh = np.eye(4)
                sh[:3, 3] = [-side * SP['x'], -SP['y'], 0.0] if j == 'mcp' else [0.0, L0, 0.0]
                Tp = (M[f'{d}_spread'] if j == 'mcp' else M[f'{d}_mcp']) @ sh
                Tc = M[f'{d}_{j}']
                ang = q[f'{d}_{j}']
                Tr = Tp @ F.T(axis=(0, 1, 0), angle=G.pinion_angle(f'{d}_{j}', ang, mirror=mirror))
                for gn, gl, v0, f0 in gear_local[(d, j)]:
                    T = Tc if gl == 'child' else (Tr if gl == 'rotor' else Tp)
                    v = v0 @ T[:3, :3].T + T[:3, 3]
                    gear_w[f'gear_{d}_{j}_{gn}'] = (v, f0, make_fcl(v, f0), (v.min(0), v.max(0)))

        # Check all 8 gear pairs (with fixed pinion_angle) + gear vs metal v4.2 + gear vs cable c0.3
        mesh_ok = {}
        for jid in JOINTS_8:
            d, j = jid.split('_')
            pn, gn = f'gear_{d}_{j}_pinion', f'gear_{d}_{j}_joint_gear'
            dv = fcl_dist(gear_w[pn][2], gear_w[gn][2])
            hit, dep = fcl_collide_depth(gear_w[pn][2], gear_w[gn][2])
            mesh_ok[jid] = {'dist_mm': round(dv, 4), 'collide': hit, 'pen_mm': round(dep, 4)}

        unintended = []
        min_gaps = {'metal_non_seat': [99.0, '', ''], 'cable_strands': [99.0, '', ''], 'cable_hardware': [99.0, '', '']}
        others = {**metal_w, **cable_w}
        for gn, (gv, gf, gobj, (ga, gb)) in gear_w.items():
            for on, (ov, of, oobj, (oa, ob)) in others.items():
                if np.any(ga - ob > 2.0) or np.any(oa - gb > 2.0):
                    continue
                dv = fcl_dist(gobj, oobj)
                cls = classify_pair(gn, on)
                if not cls.startswith('seat_'):
                    if on.startswith('metal_') and dv < min_gaps['metal_non_seat'][0]:
                        min_gaps['metal_non_seat'] = [round(dv, 3), gn, on]
                    elif 'strand_' in on and dv < min_gaps['cable_strands'][0]:
                        min_gaps['cable_strands'] = [round(dv, 3), gn, on]
                    elif on.startswith('c03_') and 'strand_' not in on and dv < min_gaps['cable_hardware'][0]:
                        min_gaps['cable_hardware'] = [round(dv, 3), gn, on]
                if dv <= 0.005 and (cls.startswith('UNINTENDED') or cls.startswith('DUPLICATE')):
                    hit, dep = fcl_collide_depth(gobj, oobj)
                    gm_ = to_manifold(gv, gf)
                    om_ = to_manifold(ov, of)
                    ov_mm3 = round(float((gm_ ^ om_).volume()), 4) if (gm_ is not None and om_ is not None) else None
                    unintended.append({'gear': gn, 'other': on, 'dist_mm': round(dv, 4), 'pen_mm': round(dep, 4), 'overlap_mm3': ov_mm3, 'class': cls})

        unintended.sort(key=lambda r: (-(r.get('overlap_mm3') or 0.0), -r['pen_mm']))
        out['poses'][pose] = {
            'fixed_mesh_check': mesh_ok,
            'min_gaps_mm': min_gaps,
            'unintended_count': len(unintended),
            'unintended': unintended[:30],
        }
        print(
            f'CAD [{pose}] mesh_clashes={[k for k, v in mesh_ok.items() if v["collide"]]} '
            f'unintended={len(unintended)} min_metal={min_gaps["metal_non_seat"]} '
            f'min_strand={min_gaps["cable_strands"]} min_cable_hw={min_gaps["cable_hardware"]}'
        )
        for u in unintended[:8]:
            print('   UNINTENDED:', u)

    out['seconds'] = round(time.time() - t0, 1)
    (RES / 'v42_mount_audit.json').write_text(json.dumps(out, indent=2))
    print('Wrote', RES / 'v42_mount_audit.json')


if __name__ == '__main__':
    cmd = sys.argv[1]
    if cmd == 'glb':
        glb_dir = Path(sys.argv[2])
        poses = tuple(sys.argv[3].split(',')) if len(sys.argv) > 3 and sys.argv[3] else ('neutral', 'rest', 'graceful', 'fist', 'pinch_index')
        out_json = Path(sys.argv[4]) if len(sys.argv) > 4 else None
        audit_glb(glb_dir, poses=poses, out_json=out_json)
    elif cmd == 'phase':
        audit_phase()
    elif cmd == 'mount':
        audit_mount_v42()
    else:
        raise SystemExit(f'Unknown command: {cmd}')
