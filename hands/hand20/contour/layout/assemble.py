"""Cold-build 20-axis real-CAD Contour assembly, multi-pose + bridge + path + thumb + feather audit,
and STEP/GLB/PNG exporter.

Drop-in module at `hand20/contour/layout/assemble.py`.
Zero private paths, zero stale metal caches, zero logs written inside source tree; all artifacts go to `--out`.

Usage:
  python -m hand20.contour.layout.assemble --out /path/to/out
  (or: python assemble.py --out /path/to/out)
"""
from __future__ import annotations
import argparse, importlib.util, itertools, json, os, sys
from pathlib import Path
import numpy as np


def _resolve(env_key: str, rels: list[str], pkg_dir: Path) -> Path:
    if os.environ.get(env_key):
        p = Path(os.environ[env_key])
        if p.exists():
            return p
        raise FileNotFoundError(f'{env_key}={p} does not exist')
    roots = []
    if os.environ.get('CONTOUR_ROOT'):
        roots.append(Path(os.environ['CONTOUR_ROOT']))
    # Relative to hand20/contour/layout -> hand20/contour -> hand20 -> repo parent
    roots += [pkg_dir.parent, pkg_dir.parents[1], pkg_dir.parents[2], pkg_dir.parents[3]]
    for r in roots:
        for rel in rels:
            cand = r / rel
            if cand.exists():
                return cand
    raise FileNotFoundError(f'Could not resolve {env_key} from candidates {rels}')


def _wall_feathers(wp, n_samples=20000):
    """VTK raycast wall-thickness audit on a printed solid; returns share <0.8/<1.1mm, median, and top thin cells."""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    v_raw, f_raw = wp.val().tessellate(0.05, 0.25)
    v = np.array([p.toTuple() for p in v_raw], dtype=float)
    f = np.array(f_raw, dtype=np.int64)
    pd = vtk.vtkPolyData(); pts = vtk.vtkPoints(); pts.SetData(numpy_to_vtk(v, deep=1)); pd.SetPoints(pts)
    ca = vtk.vtkCellArray(); ca.ImportLegacyFormat(numpy_to_vtkIdTypeArray(np.c_[np.full(len(f), 3), f].ravel(), deep=1)); pd.SetPolys(ca)
    loc = vtk.vtkStaticCellLocator(); loc.SetDataSet(pd); loc.BuildLocator()
    tri = v[f]; N = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); A = np.linalg.norm(N, axis=1)
    N = N / np.maximum(A, 1e-12)[:, None]; A = A / 2.0
    rng = np.random.default_rng(0)
    k = rng.choice(len(f), n_samples, p=A / A.sum())
    u = rng.random((n_samples, 2)); s = np.sqrt(u[:, :1])
    P = (1 - s) * tri[k, 0] + s * (1 - u[:, 1:]) * tri[k, 1] + s * u[:, 1:] * tri[k, 2]
    T = np.full(len(k), 99.0)
    tt, x, pc, si, ci = vtk.reference(0.), [0]*3, [0]*3, vtk.reference(0), vtk.reference(0)
    for i, (c, d) in enumerate(zip(P, -N[k])):
        if loc.IntersectWithLine(c + d * 1e-3, c + d * 30.0, 1e-6, tt, x, pc, si, ci):
            T[i] = float(np.linalg.norm(np.array(x) - c))
    cells = {}
    for b, h in zip(P[T < 0.8], T[T < 0.8]):
        cells.setdefault(tuple(int(q) for q in (b // 6 * 6)), []).append(float(h))
    top = [{'cell_mm': list(c), 'hits': len(h), 'min_mm': round(min(h), 2), 'median_mm': round(float(np.median(h)), 2)}
           for c, h in sorted(cells.items(), key=lambda z: -len(z[1]))[:8]]
    return {
        'area_share_under_0p8mm': round(float((T < 0.8).mean()), 4),
        'area_share_under_1p1mm': round(float((T < 1.1).mean()), 4),
        'median_mm': round(float(np.median(T)), 2),
        'top_thin_cells': top,
    }


def main():
    ap = argparse.ArgumentParser(description='Cold-build Contour v4.2 complete 20-axis assembly and audit.')
    ap.add_argument('--out', required=True, type=Path, help='Output directory for ALL generated artifacts & logs')
    ap.add_argument('--variant', default=os.environ.get('CABLE_VARIANT', 'ss045'), choices=('ss045', 'w035'))
    ap.add_argument('--poses', default=os.environ.get('AUDIT_POSES', 'neutral,rest,graceful,fist,pinch_index'), help='Comma-separated named poses to audit')
    ap.add_argument('--steps', default=os.environ.get('EXPORT_STEPS', 'neutral,graceful'), help='Comma-separated poses for STEP export')
    ap.add_argument('--skip-paths', action='store_true', help='Skip interior path samples (for fast single-pose verification)')
    args = ap.parse_args()

    out_dir = args.out.resolve()
    for sub in ('step', 'glb', 'renders', 'results', '.cold_metal_cache'):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)
    named_poses = tuple(s.strip() for s in args.poses.split(',') if s.strip())
    export_steps = [s.strip() for s in args.steps.split(',') if s.strip()]

    pkg_dir = Path(__file__).resolve().parent
    # Ensure hand20 package parent is importable
    hand20_parent = pkg_dir.parents[2]  # .../contour-v42-ready
    if str(hand20_parent) not in sys.path:
        sys.path.insert(0, str(hand20_parent))

    cable_dir = _resolve('CONTOUR_CABLE_DIR', ['cable', 'snapshots/cable26/hand20/contour/cable'], pkg_dir)
    metal_dir = _resolve('CONTOUR_METAL_DIR', ['metal', 'contour-metal/delivery_v42'], pkg_dir)
    gears_dir = _resolve('CONTOUR_GEARS_DIR', ['gears', 'snapshots/precision25/hand20/contour/gears'], pkg_dir)
    core34_dir = _resolve('CONTOUR_CORE34_DIR', ['snapshots/core34/hand20'], pkg_dir)

    # Point Metal's CONTOUR_ROOT & cold METAL_CACHE so Metal builds strictly cold without stale caches
    os.environ['METAL_CACHE'] = str(out_dir / '.cold_metal_cache')
    if not os.environ.get('CONTOUR_ROOT'):
        os.environ['CONTOUR_ROOT'] = str(pkg_dir)

    # 1. Cable c0.3 (import first so its own src/build.py wins sys.path[0])
    sys.path.insert(0, str(cable_dir / 'src'))
    import api as C_API
    if hasattr(C_API, 'set_variant'):
        C_API.set_variant(args.variant)

    # 2. Layout (this package)
    from hand20.contour.layout import frames as F, palm_cad as P, scene as S

    # Register alias 'contourcad' -> hand20.contour.layout so Metal's adapter.py imports our frames seamlessly
    import types
    cc_mod = types.ModuleType('contourcad')
    cc_mod.frames = F; cc_mod.palm_cad = P; cc_mod.scene = S
    sys.modules['contourcad'] = cc_mod
    sys.modules['contourcad.frames'] = F

    # 3. Metal v4.2 (needs `digit` module from cable/src/a1_digit or CONTOUR_ROOT/digit/src)
    # Expose cable's a1_digit as `digit` if CONTOUR_ROOT has no separate digit/src (zero duplicate copy needed!)
    if not (Path(os.environ['CONTOUR_ROOT']) / 'digit' / 'src').is_dir():
        import a1_digit as _a1d
        sys.modules['digit'] = _a1d
    metal_pkg_parent = metal_dir.parent.parent.parent if (metal_dir / 'metal.py').is_file() else metal_dir
    if str(metal_pkg_parent) not in sys.path:
        sys.path.insert(0, str(metal_pkg_parent))
    from hand20.contour.metal import adapter as M_ADP, cache as M_CACHE

    # 4. Gears miter.py via importlib (never shadows cable/src/build.py)
    spec = importlib.util.spec_from_file_location('contour_gears_miter', str(gears_dir / 'miter.py'))
    G_MITER = importlib.util.module_from_spec(spec)
    sys.modules['contour_gears_miter'] = G_MITER
    spec.loader.exec_module(G_MITER)

    # 5. Real reshaped s0.2 thumb directly from core34/hand20/slim/{thumb,drives,profile}.py
    if str(core34_dir) not in sys.path:
        sys.path.append(str(core34_dir))
    import slim.thumb as C34_THUMB, slim.drives as C34_DRIVES, slim.profile as C34_PROF

    import cadquery as cq

    # Verify thumb frame registration against Contour frames.py (200 random poses)
    rng = np.random.default_rng(1)
    thumb_reg_err = 0.0
    for _ in range(200):
        qt = {f'thumb_{s}': float(rng.uniform(*F.CONFIG['limits']['thumb'][s])) for s in F.SUFFIX['thumb']}
        A_tf, B_tf = F.frames(qt), C34_PROF.frames(qt)
        for s in F.SUFFIX['thumb']:
            thumb_reg_err = max(thumb_reg_err, float(np.abs(A_tf[f'thumb_{s}'] - B_tf[f'thumb_{s}']).max()))
    assert thumb_reg_err < 1e-9, f'core34 thumb registration mismatch: {thumb_reg_err}'
    print(f'core34 reshaped s0.2 thumb frame error vs Contour: {thumb_reg_err:.2e} mm')

    # Build reshaped core34 thumb solids in link-local frames
    S0_thumb = C34_PROF.frames()
    thumb_parts_cad = [q0 for q0 in C34_THUMB.build() if 'screw' not in q0.name] + [q0 for q0 in C34_DRIVES.build() if 'thumb' in q0.name]
    thumb_local_meshes = []
    for tp in thumb_parts_cad:
        # Transform from neutral world into link-local frame
        Tinv = np.linalg.inv(S0_thumb[tp.link])
        sh_loc = tp.shape.moved(cq.Location(cq.Plane(origin=tuple(Tinv[:3, 3]), xDir=tuple(Tinv[:3, 0]), normal=tuple(Tinv[:3, 2]))))
        v, f = S.tess(sh_loc, tol=0.06, ang=0.25)
        thumb_local_meshes.append((tp.name, tp.link, tp.color, v, f))

    # Build Palm v0.4 cold (D1 fixed at Z=5.2 across Y=15.4) + B-Rep overlap + VTK wall feather audit
    J = json.loads((pkg_dir / 'config' / 'layout.json').read_text())
    pal_solids = P.build(include_harnesses=True)
    pal_colors = {'print': ('#F2F1EC', (.95, .95, .92)), 'metal': ('#9A9DA0', (.6, .62, .64)), 'harness': ('#2D6A9F', (.18, .42, .62))}
    palm_asm = cq.Assembly(name='contour_palm_v04')
    palm_static_items = []
    for n, (wp, k) in pal_solids.items():
        hx, rgb = pal_colors[k]
        palm_asm.add(wp, name=n, color=cq.Color(*rgb))
        v, f = S.tess(cq.Compound.makeCompound(wp.solids().vals()))
        palm_static_items.append((n, 'palm', hx, v, f))
    for n, (wp, _) in P.spread_linkage({}, J).items():
        palm_asm.add(wp, name=n, color=cq.Color(.78, .60, .29))
    palm_asm.export(str(out_dir / 'step' / 'contour_palm_v04.step'))

    # Exact B-Rep overlap on Palm v0.4
    Q_ov = {n: wp for n, (wp, _) in pal_solids.items()}
    Q_ov.update({n: wp for n, (wp, _) in P.spread_linkage({}, J).items()})
    m_sol, t_sol = S.motor_solid()
    loc_fn = lambda T: cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))
    H_ov = {}
    for j, e in J['motors'].items():
        H_ov[f'motor_{j}'] = cq.Workplane(obj=m_sol.union(t_sol).val().moved(loc_fn(np.array(e['T_palm_motor']))))
    H_ov['motor_thumb'] = cq.Workplane(obj=m_sol.union(t_sol).val().moved(P.LOC))
    H_ov['pcb'] = cq.Workplane('XY', origin=[*J['pcb']['centre_xy'], J['pcb']['underside_z']]).rect(*J['pcb']['size'][:2]).extrude(1.2)
    palm_overlaps = []
    for a, b in [*itertools.combinations(Q_ov, 2), *itertools.product(Q_ov, H_ov)]:
        if a.startswith('wire_harness_') and b == 'motor_' + a.replace('wire_harness_', ''):
            continue
        x, y = Q_ov[a], Q_ov.get(b) or H_ov[b]
        A_bb, B_bb = x.val().BoundingBox(), y.val().BoundingBox()
        if any(getattr(A_bb, c + 'min') > getattr(B_bb, c + 'max') or getattr(B_bb, c + 'min') > getattr(A_bb, c + 'max') for c in 'xyz'):
            continue
        w = x.intersect(y)
        vol = w.val().Volume() if w.solids().size() else 0.0
        if vol > 0.001:
            palm_overlaps.append((round(vol, 4), a, b))
    print(f'Palm v0.4 B-Rep overlaps: {len(palm_overlaps)}')

    # VTK wall feather audit on rigid palm_frame & palm_lid
    feathers = {
        'palm_frame': _wall_feathers(pal_solids['palm_frame'][0]),
        'palm_lid': _wall_feathers(pal_solids['palm_lid'][0]),
    }
    print('Palm v0.4 wall feathers:', {k: (v['area_share_under_0p8mm'], v['area_share_under_1p1mm'], v['median_mm']) for k, v in feathers.items()})

    # Load palm hardware envelopes, Metal v4.2 (cold build into out/.cold_metal_cache!), and 8 final Miter Gears
    col_hw = dict(motor='#C9CBCA', lead='#3A3F43', pcb='#1D5F63', plug='#F2F1EC', loom='#3A3F43')
    palm_hw_items = [(n, l, col_hw[n.split('_')[0]], v, f) for n, l, v, f in S.palm_motors() if n.split('_')[0] in col_hw]

    metal_local = {d: list(M_ADP.digit_meshes(d, include_owners=('metal', 'purchased'), exclude_spaces=True)) for d in F.FINGERS}
    metal_shapes = {d: M_CACHE.load_digit(d) for d in F.FINGERS}

    gear_local, gear_shapes = {}, {}
    for d in F.FINGERS:
        mirror = F.CONFIG['digits'][d]['side'] < 0
        for jname in ('mcp', 'pip'):
            # Metal v4.2 owns the 8 torque dowels (Ø1.990 mm clearance fit + M2.5 grub); exclude gears' duplicate dowel.
            gparts = list(G_MITER.drive(f'{d}_{jname}', mirror=mirror, exclude=('dowel',)))
            gear_shapes[(d, jname)] = gparts
            gear_local[(d, jname)] = [(gp.name, gp.link, gp.color, *S.tess(gp.shape, tol=0.06, ang=0.25)) for gp in gparts]

    c_spec = json.loads((cable_dir / 'cable_spec.json').read_text())
    SP = F.CONFIG['spread_pivot_local']
    I = np.eye(4)
    rgb_fn = lambda c: cq.Color(*[int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)])

    def write_glb(path: Path, items):
        import struct
        js = dict(asset={'version': '2.0', 'generator': 'contour-layout-v42'}, scene=0, scenes=[{'nodes': [0]}],
                  nodes=[dict(name='contour_v42', children=[], rotation=[-.70710678, 0, 0, .70710678], scale=[.001]*3)],
                  meshes=[], materials=[], accessors=[], bufferViews=[])
        mats, blob = {}, b''
        def view(a, target):
            nonlocal blob
            js['bufferViews'].append(dict(buffer=0, byteOffset=len(blob), byteLength=a.nbytes, target=target))
            blob += a.tobytes(); blob += b'\0' * (-len(blob) % 4)
            return len(js['bufferViews']) - 1
        for n, l, c, v, f in items:
            if c not in mats:
                mats[c] = len(mats)
                rgb = [(int(c[i:i+2], 16)/255)**2.2 for i in (1, 3, 5)]
                js['materials'].append(dict(name=c, doubleSided=True, pbrMetallicRoughness=dict(baseColorFactor=[*rgb, 1.], metallicFactor=.1, roughnessFactor=.6)))
            u, ix = np.unique(np.round(v, 4), axis=0, return_inverse=True)
            V, I_idx = u.astype(np.float32), ix.reshape(-1)[f].astype(np.uint32).ravel()
            i = len(js['accessors'])
            js['accessors'] += [
                dict(bufferView=view(V, 34962), componentType=5126, count=len(V), type='VEC3', min=V.min(0).tolist(), max=V.max(0).tolist()),
                dict(bufferView=view(I_idx, 34963), componentType=5125, count=len(I_idx), type='SCALAR'),
            ]
            js['meshes'].append(dict(name=n, primitives=[dict(attributes=dict(POSITION=i), indices=i+1, material=mats[c])]))
            js['nodes'][0]['children'].append(len(js['nodes']))
            js['nodes'].append(dict(name=n, mesh=len(js['meshes'])-1, extras=dict(link=l)))
        js['buffers'] = [dict(byteLength=len(blob))]
        jb = json.dumps(js).encode(); jb += b' ' * (-len(jb) % 4)
        path.write_bytes(struct.pack('<III', 0x46546C67, 2, 28 + len(jb) + len(blob)) +
                         struct.pack('<II', len(jb), 0x4E4F534A) + jb +
                         struct.pack('<II', len(blob), 0x004E4942) + blob)

    def min_pair(A, B, skip_fn=None, cap=2.5):
        best = (99.0, '', ''); contacts = []
        for a in A:
            for b in B:
                if skip_fn and skip_fn(a, b):
                    continue
                if S.bound(a, I, b, I) < min(best[0], cap):
                    dv = S.dist(a, I, b, I)
                    if dv < best[0]:
                        best = (round(dv, 3), a.name, b.name)
                    if dv <= 0.001:
                        contacts.append((a.name, b.name))
        return best, contacts

    # Named poses validation + exports
    glb_poses = {'neutral', 'graceful', 'fist', 'pinch_index'}
    audit = {
        'schema': 'contour.v42_ready_audit.v0.4',
        'metal_delivery': metal_dir.name,
        'cable_variant': args.variant,
        'thumb_source': 'core34/hand20/slim/thumb.py (live cold build)',
        'thumb_registration_error_mm': thumb_reg_err,
        'thumb_rule_contour_distinct': 'CMC >= -5 deg when opposition >= 40 deg; opposition <= 83.5 deg',
        'palm_v04_brep_overlaps': palm_overlaps,
        'palm_v04_wall_feathers': feathers,
        'zero_a1_finger_proxies': True,
        'poses': {},
        'path_samples': [],
    }

    for pose in named_poses:
        q = F.pose(pose); M = F.frames(q); rb = F.rule_breaks(q)
        lc = C_API.check_little_coupling(q['little_mcp'], q['little_pip'], q['little_dip'])

        world_items = list(palm_static_items) + list(palm_hw_items)
        linkage_solids = P.spread_linkage(q, J)
        linkage_items = [(n, 'palm', '#C79A4B', *S.tess(wp, tol=0.06, ang=0.25)) for n, (wp, _) in linkage_solids.items()]
        world_items.extend(linkage_items)

        thumb_world = [(n, l, c, v0 @ M[l][:3, :3].T + M[l][:3, 3], f0) for n, l, c, v0, f0 in thumb_local_meshes]
        world_items.extend(thumb_world)

        metal_world = [(f'metal_{n}', l, c, v0 @ M[l][:3, :3].T + M[l][:3, 3], f0)
                       for d in F.FINGERS for n, l, c, v0, f0 in metal_local[d]]
        world_items.extend(metal_world)

        gear_world = []
        for d in F.FINGERS:
            side = F.CONFIG['digits'][d]['side']; mirror = side < 0; L0 = F.CONFIG['digits'][d]['lengths'][0]
            for jname in ('mcp', 'pip'):
                sh = np.eye(4); sh[:3, 3] = [-side * SP['x'], -SP['y'], 0.0] if jname == 'mcp' else [0.0, L0, 0.0]
                Tp = (M[f'{d}_spread'] if jname == 'mcp' else M[f'{d}_mcp']) @ sh
                Tc = M[f'{d}_{jname}']
                ang = q[f'{d}_{jname}']
                Tr = Tp @ F.T(axis=(0, 1, 0), angle=G_MITER.pinion_angle(f'{d}_{jname}', ang, mirror=mirror))
                for gn, gl, gc, v0, f0 in gear_local[(d, jname)]:
                    T = Tc if gl == 'child' else (Tr if gl == 'rotor' else Tp)
                    gear_world.append((f'gear_{d}_{jname}_{gn}', f'{d}_{jname}', gc, v0 @ T[:3, :3].T + T[:3, 3], f0))
        world_items.extend(gear_world)

        cable_world, cable_solids_pose = [], []
        for d in F.FINGERS:
            for cp in C_API.posed_parts(d, q=q, frame='world', include_strands=True):
                if cp.name == 'distal':
                    continue
                cable_solids_pose.append((d, cp))
                cable_world.append((f'c03_{d}_{cp.name}', cp.contour_link, cp.color, *S.tess(cp.shape, tol=0.06, ang=0.25)))
        world_items.extend(cable_world)

        glb_kb, step_kb = None, None
        if pose in glb_poses:
            gpath = out_dir / 'glb' / f'contour_v42_{pose}.glb'
            write_glb(gpath, world_items)
            glb_kb = gpath.stat().st_size // 1024

            import vtk
            from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
            rw = vtk.vtkRenderWindow(); rw.SetOffScreenRendering(1); rw.SetSize(1800, 900); rw.SetMultiSamples(4)
            for i, (vd, up) in enumerate([((0, 0, 1), (0, 1, 0)), ((0, 0, -1), (0, 1, 0)), ((-1, 0, 0), (0, 1, 0)), ((-.6, -.5, .6), (0, 1, 0))]):
                ren = vtk.vtkRenderer(); ren.SetViewport(i / 4, 0, (i + 1) / 4, 1); ren.SetBackground(.12, .13, .15); rw.AddRenderer(ren)
                for n, l, c, v, f in world_items:
                    if i == 0 and n == 'palm_lid':
                        continue
                    pd = vtk.vtkPolyData(); pts = vtk.vtkPoints(); pts.SetData(numpy_to_vtk(v, deep=1)); pd.SetPoints(pts)
                    ca = vtk.vtkCellArray(); ca.ImportLegacyFormat(numpy_to_vtkIdTypeArray(np.c_[np.full(len(f), 3), f].astype(np.int64).ravel(), deep=1)); pd.SetPolys(ca)
                    mpr = vtk.vtkPolyDataMapper(); mpr.SetInputData(pd); act = vtk.vtkActor(); act.SetMapper(mpr)
                    act.GetProperty().SetColor(*[int(c[k:k+2], 16)/255 for k in (1, 3, 5)]); act.GetProperty().SetInterpolationToFlat(); ren.AddActor(act)
                cam = ren.GetActiveCamera(); cam.SetPosition(*[x*500 for x in vd]); cam.SetFocalPoint(0, 0, 0); cam.SetViewUp(*up)
                cam.ParallelProjectionOn(); ren.ResetCamera(); cam.Zoom(1.25)
            rw.Render(); w2i = vtk.vtkWindowToImageFilter(); w2i.SetInput(rw); w2i.ReadFrontBufferOff()
            wr = vtk.vtkPNGWriter(); wr.SetFileName(str(out_dir / 'renders' / f'v42_{pose}.png')); wr.SetInputConnection(w2i.GetOutputPort()); wr.Write()

        if pose in export_steps:
            asm = cq.Assembly(name=f'contour_v42_{pose}')
            for n, (wp, k) in pal_solids.items():
                asm.add(wp, name=n, color=cq.Color(*pal_colors[k][1]))
            for n, (wp, _) in linkage_solids.items():
                asm.add(wp, name=n, color=rgb_fn('#C79A4B'))
            for j, e in J['motors'].items():
                Tm = loc_fn(np.array(e['T_palm_motor']))
                asm.add(m_sol, name=f'motor_{j}', loc=Tm, color=rgb_fn('#C9CBCA'))
                asm.add(t_sol, name=f'lead_{j}', loc=Tm, color=rgb_fn('#3A3F43'))
            for tp in thumb_parts_cad:
                asm.add(tp.shape, name=tp.name, loc=loc_fn(M[tp.link] @ np.linalg.inv(S0_thumb[tp.link])), color=rgb_fn(tp.color))
            lmap = lambda d: dict(carrier=f'{d}_spread', proximal=f'{d}_mcp', middle=f'{d}_pip', distal=f'{d}_dip')
            for d in F.FINGERS:
                side = F.CONFIG['digits'][d]['side']
                for mp in metal_shapes[d]:
                    if mp.owner not in ('metal', 'purchased') or mp.material == 'space':
                        continue
                    sh = mp.shape.mirror('YZ') if side < 0 else mp.shape
                    lnk = lmap(d)[mp.link]
                    if lnk.endswith('_spread'):
                        sh = sh.moved(cq.Location(cq.Vector(-side * SP['x'], -SP['y'], 0.0)))
                    asm.add(sh, name=f'metal_{d}_{mp.name}', loc=loc_fn(M[lnk]), color=rgb_fn(M_ADP.part_color(mp)))
            for d in F.FINGERS:
                side = F.CONFIG['digits'][d]['side']; mirror = side < 0; L0 = F.CONFIG['digits'][d]['lengths'][0]
                for jname in ('mcp', 'pip'):
                    sh = np.eye(4); sh[:3, 3] = [-side * SP['x'], -SP['y'], 0.0] if jname == 'mcp' else [0.0, L0, 0.0]
                    Tp = (M[f'{d}_spread'] if jname == 'mcp' else M[f'{d}_mcp']) @ sh; Tc = M[f'{d}_{jname}']
                    ang = q[f'{d}_{jname}']; Tr = Tp @ F.T(axis=(0, 1, 0), angle=G_MITER.pinion_angle(f'{d}_{jname}', ang, mirror=mirror))
                    for gp in gear_shapes[(d, jname)]:
                        T = Tc if gp.link == 'child' else (Tr if gp.link == 'rotor' else Tp)
                        asm.add(gp.shape, name=f'gear_{d}_{jname}_{gp.name}', loc=loc_fn(T), color=rgb_fn(gp.color))
            for d, cp in cable_solids_pose:
                asm.add(cp.shape, name=f'c03_{d}_{cp.name}', color=rgb_fn(cp.color))
            spath = out_dir / 'step' / f'contour_v42_{pose}.step'
            asm.export(str(spath))
            step_kb = spath.stat().st_size // 1024
            print(f'STEP v42 [{pose}]: {spath.name} ({step_kb} KB)')

        # Explicit FCL audit: ALL 4 fingers, carrier_body + BOTH bridges (bridge_dorsal & bridge_palmar) vs c0.3 strands!
        palm_b = [S.Body(n, l, v, f) for n, l, _, v, f in (palm_static_items + linkage_items)]
        metal_b = [S.Body(n, l, v, f) for n, l, _, v, f in metal_world]
        cable_b = [S.Body(n, l, v, f) for n, l, _, v, f in cable_world]
        thumb_b = [S.Body(n, l, v, f) for n, l, _, v, f in thumb_world]

        inter_m, inter_m_c = min_pair(metal_b, metal_b, skip_fn=lambda a, b: a.name.split('_')[1] >= b.name.split('_')[1])
        m_vs_p, m_vs_p_c = min_pair(metal_b, palm_b, skip_fn=lambda a, b: f"_{a.name.split('_')[1]}" in b.name and any(k in a.name for k in ('bridge_', 'carrier_body')))
        c_vs_p, c_vs_p_c = min_pair(cable_b, palm_b)
        c_vs_t, c_vs_t_c = min_pair(cable_b, thumb_b)
        t_vs_p, t_vs_p_c = min_pair([b for b in thumb_b if b.link != 'palm'], [b for b in palm_b if 'thumb' not in b.name])

        # Per-finger explicit D2 + BOTH bridge surfaces check (strands vs carrier_body, bridge_dorsal, bridge_palmar)
        per_finger_cable_vs_carrier_bridges = {}
        for d in F.FINGERS:
            d_str = [b for b in cable_b if b.name.startswith(f'c03_{d}_strand_')]
            d_cb = [b for b in metal_b if b.name in (f'metal_{d}_carrier_body', f'metal_{d}_bridge_dorsal', f'metal_{d}_bridge_palmar')]
            best_d, cont_d = min_pair(d_str, d_cb, cap=1.5)
            per_finger_cable_vs_carrier_bridges[d] = {'min_mm': best_d, 'contacts': cont_d}

        # Explicit gear mesh phase + dowel deduplication guard (all 8 joints)
        gear_by_name = {n: S.Body(n, l, v, f) for n, l, _, v, f in gear_world}
        assert not any(n.endswith('_dowel') for n in gear_by_name), 'Duplicate gear_*_dowel found; metal v4.2 owns dowels'
        gear_mesh_phase = {}
        for d in F.FINGERS:
            for jname in ('mcp', 'pip'):
                pn, gn_ = f'gear_{d}_{jname}_pinion', f'gear_{d}_{jname}_joint_gear'
                dv = round(S.dist(gear_by_name[pn], I, gear_by_name[gn_], I), 4)
                gear_mesh_phase[f'{d}_{jname}'] = {'dist_mm': dv, 'aligned': dv > 0.001}

        h_idx = [b for b in palm_b if b.name == 'wire_harness_index_dip'][0]
        m_str_d = [b for b in cable_b if b.name == 'c03_middle_strand_D'][0]
        d1_gap = round(S.dist(h_idx, I, m_str_d, I), 3)

        audit['poses'][pose] = {
            'rule_breaks': rb,
            'little_coupling': lc,
            'total_parts': len(world_items),
            'gear_parts': len(gear_world),
            'gear_mesh_phase': gear_mesh_phase,
            'gear_phase_misaligned': [k for k, v in gear_mesh_phase.items() if not v['aligned']],
            'glb_kb': glb_kb,
            'step_kb': step_kb,
            'd1_index_harness_vs_middle_strand_D_mm': d1_gap,
            'per_finger_c03_strands_vs_carrier_and_bridges': per_finger_cable_vs_carrier_bridges,
            'clearances_mm': {
                'inter_digit_metal_v42': inter_m,
                'metal_v42_vs_palm_v04': m_vs_p,
                'cable_c03_vs_palm_v04': c_vs_p,
                'cable_c03_vs_core34_thumb': c_vs_t,
                'core34_thumb_vs_palm_v04': t_vs_p,
            },
            'contacts': {
                'inter_digit_metal_v42': inter_m_c[:8],
                'metal_v42_vs_palm_v04': m_vs_p_c[:8],
                'cable_c03_vs_palm_v04': c_vs_p_c[:8],
                'cable_c03_vs_core34_thumb': c_vs_t_c[:8],
                'core34_thumb_vs_palm_v04': t_vs_p_c[:8],
            },
        }
        d2_all = {d: v['min_mm'][0] for d, v in per_finger_cable_vs_carrier_bridges.items()}
        print(f'V42 [{pose}]: parts={len(world_items)} D1={d1_gap}mm D2_all={d2_all} '
              f'c_palm={c_vs_p[0]}({len(c_vs_p_c)}) m_palm={m_vs_p[0]}({len(m_vs_p_c)}) '
              f'inter_m={inter_m[0]} thumb_palm={t_vs_p[0]} thumb_c03={c_vs_t[0]}')

    # Interior path samples (3 interior samples per segment: t = 0.25, 0.50, 0.75 across 4 key transitions = 12 interior samples!)
    palm_static_b = [S.Body(n, l, v, f) for n, l, _, v, f in palm_static_items]
    for p0, p1 in (() if args.skip_paths else (('neutral', 'rest'), ('rest', 'graceful'), ('graceful', 'fist'), ('rest', 'pinch_index'))):
        q0, q1 = F.pose(p0), F.pose(p1)
        for t in (0.25, 0.50, 0.75):
            q = {k: (1.0 - t) * q0[k] + t * q1[k] for k in q0}
            M = F.frames(q); rb = F.rule_breaks(q)
            lc = C_API.check_little_coupling(q['little_mcp'], q['little_pip'], q['little_dip'])
            l_b = [S.Body(n, 'palm', *S.tess(wp, tol=0.1, ang=0.35)) for n, (wp, _) in P.spread_linkage(q, J).items()]
            p_b = palm_static_b + l_b
            t_b = [S.Body(n, l, v0 @ M[l][:3, :3].T + M[l][:3, 3], f0) for n, l, _, v0, f0 in thumb_local_meshes if l != 'palm']
            m_cb_b = [S.Body(f'metal_{n}', l, v0 @ M[l][:3, :3].T + M[l][:3, 3], f0)
                      for d in F.FINGERS for n, l, _, v0, f0 in metal_local[d]
                      if any(k in n for k in ('carrier_body', 'bridge_dorsal', 'bridge_palmar'))]
            c_str_b = []
            for d in F.FINGERS:
                for cp in C_API.posed_parts(d, q=q, frame='world', include_strands=True):
                    if cp.name.startswith('strand_'):
                        c_str_b.append(S.Body(f'c03_{d}_{cp.name}', 'world', *S.tess(cp.shape, tol=0.08, ang=0.3)))
            c_p, c_p_c = min_pair(c_str_b, p_b, cap=1.5)
            c_cb, c_cb_c = min_pair(c_str_b, m_cb_b, skip_fn=lambda a, b: a.name.split('_')[1] != b.name.split('_')[1], cap=1.5)
            t_p, t_p_c = min_pair(t_b, [b for b in p_b if 'thumb' not in b.name], cap=2.0)
            t_c, t_c_c = min_pair(t_b, c_str_b, cap=2.0)
            audit['path_samples'].append({
                'segment': f'{p0}->{p1}', 't': t, 'rule_breaks': rb, 'little_allowed': lc['allowed'],
                'c03_strands_vs_palm_mm': c_p, 'c03_strands_vs_carrier_bridges_mm': c_cb,
                'thumb_vs_palm_mm': t_p, 'thumb_vs_c03_strands_mm': t_c,
                'contacts': {'c_palm': c_p_c, 'c_bridges': c_cb_c, 'thumb_palm': t_p_c, 'thumb_c03': t_c_c},
            })
        print(f'PATH {p0}->{p1} (t=0.25,0.50,0.75): '
              f'min_c_palm={min(s["c03_strands_vs_palm_mm"][0] for s in audit["path_samples"][-3:])}mm '
              f'min_c_bridges={min(s["c03_strands_vs_carrier_bridges_mm"][0] for s in audit["path_samples"][-3:])}mm '
              f'min_thumb_palm={min(s["thumb_vs_palm_mm"][0] for s in audit["path_samples"][-3:])}mm')

    (out_dir / 'results' / 'v42_audit.json').write_text(json.dumps(audit, indent=2))
    print('v42_ready assembly & full audit complete.')


if __name__ == '__main__':
    main()
