"""Fit of the drive inside the unchanged Contour digit solids: overlaps, running gaps, blank envelope, tool and assembly access.

Reads digit/src/digit.py from the shared Contour v0.1 folder (CONTOUR_DIR) without changing it.
Usage: check_mount.py static <joint> | sweep <joint> | assembly <joint> | variants
"""
import onecpu
onecpu.limit_one_thread()
import itertools, json, os, sys, time
from pathlib import Path


def _resolve_contour_dir() -> Path:
    for key in ('CONTOUR_DIR', 'CONTOUR_ROOT'):
        if os.environ.get(key):
            p = Path(os.environ[key])
            if (p / 'digit' / 'src' / 'digit.py').is_file():
                return p
    here = Path(__file__).resolve().parent
    for cand in (here.parent / 'layout', here.parent):
        if (cand / 'digit' / 'src' / 'digit.py').is_file():
            return cand
    raise RuntimeError(
        'Could not locate digit/src/digit.py in sibling ../layout or CONTOUR_DIR/CONTOUR_ROOT'
    )


_CONTOUR_DIR = _resolve_contour_dir()
sys.path.insert(0, str(_CONTOUR_DIR / 'digit' / 'src'))
import digit as D
import cadquery as cq
import manifold3d as mf
import numpy as np
import miter as G
RES = Path(__file__).parent/'results'; RES.mkdir(exist_ok=True)
OLD = ('_pinion', '_gear')                                    # A1 placeholders replaced here


def tess(s, tol=.02, ang=.2):
    out = []                                                  # one manifold per solid, unioned
    for b in (s.Solids() if s.Solids() else [s]):
        v, f = b.tessellate(tol, ang); v = np.array([p.toTuple() for p in v]); f = np.array(f)
        _, i, k = np.unique(np.round(v, 6), axis=0, return_index=True, return_inverse=True); v = v[i]; f = k.reshape(-1)[f]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
        out.append(mf.Manifold(mf.Mesh64(vert_properties=v, tri_verts=f.astype(np.uint64)))); assert out[-1].status() == mf.Error.NoError
    return mf.Manifold.batch_boolean(out, mf.OpType.Add) if len(out) > 1 else out[0]


def scene(joint):
    """A1 bodies next to one joint, in that joint's frame. Returns [(name, link, shape)], link parent or child."""
    dg, k = joint.split('_'); L1 = D.DIGITS[dg]['L'][0]; mv = cq.Vector(0, -L1, 0) if k == 'pip' else cq.Vector()
    parent, child = ('carrier', 'proximal') if k == 'mcp' else ('proximal', 'middle'); out = []
    for p in D.build(dg):
        if p.link not in (parent, child) or p.name in (f'{k}_pinion', f'{k}_gear'): continue
        if k == 'mcp' and p.name in ('pip_pinion',): continue          # belongs to the PIP drive, far away
        role = 'parent' if p.link == parent else 'child'
        # In digit.py, proximal parts are in the MCP frame (PIP sits at y=L1), while middle parts are already in the PIP frame.
        shape = p.shape.translate(mv) if (k == 'pip' and role == 'parent') else p.shape
        out.append((p.name, role, shape))
    return out


def shaft_shape(joint):
    """A1 joint gear + shaft placeholder in the same frame, for the blank envelope test."""
    k = joint.split('_')[1]
    return D.sector(D.bevel('X', 1.4), 95 if k == 'mcp' else 110).union(D.shaft()).val()


def static(joint):
    """Exact B-rep common volumes at q = 0, every new part against every A1 body and each other."""
    new = G.drive(joint); old = scene(joint); d = G.JOINTS[joint]['d']; st, ro = G.motor(d); t = time.time()
    k = joint.split('_')[1]; old = [o for o in old if o[0] not in (f'{k}_motor', f'{k}_rotor')]      # same body as the drawing-based motor
    bodies = [(p.name, p.shape) for p in new] + [('vendor_stator', st), ('vendor_rotor', ro)]; hits = {}
    for (a, A), (b, B) in itertools.chain(itertools.combinations(bodies, 2), itertools.product(bodies, [(n, s) for n, _, s in old])):
        x, y = A.BoundingBox(), B.BoundingBox()
        if any(getattr(x, k + 'min') > getattr(y, k + 'max') or getattr(y, k + 'min') > getattr(x, k + 'max') for k in 'xyz'): continue
        v = A.intersect(B).Volume()
        if v > 1e-4: hits[f'{a}|{b}'] = round(v, 4)
    # least distance of the real pinion to the child body at q = 0 is in the sweep; here: teeth and blanks against the A1 cone envelope
    env = D.bevel('Y', .6).union(D.cyl('Y', 3., -30, -3)).union(D.cyl('Y', 6.6, -d, -5.6)).val()
    P = {p.name: p.shape for p in new}
    out = dict(overlaps_mm3=hits, pinion_outside_A1_envelope_mm3=round(P['pinion'].cut(env).Volume(), 4),
               joint_gear_outside_A1_envelope_mm3=round(P['joint_gear'].cut(shaft_shape(joint)).Volume(), 4), seconds=round(time.time() - t, 1))
    (RES/f'static_{joint}.json').write_text(json.dumps(out, indent=1)); print(joint, json.dumps(out))


def sweep(joint, n=26):
    """Least gap over the joint range between new parts and A1 bodies that move relative to them."""
    lo, hi = G.JOINTS[joint]['lim']; new = G.drive(joint); t = time.time(); best = {}
    k = joint.split('_')[1]; old = [o for o in scene(joint) if o[0] not in (f'{k}_motor', f'{k}_rotor')]
    rotor = [(p.name, tess(p.shape)) for p in new if p.link == 'rotor']; child = [(p.name, tess(p.shape)) for p in new if p.link == 'child']
    par = [(n_, tess(s)) for n_, l, s in old if l == 'parent']; chi = [(n_, tess(s)) for n_, l, s in old if l == 'child']

    def note(a, b, A, B, q):
        v = (A ^ B).volume(); g = 0. if v > 1e-4 else A.min_gap(B, 1.5)
        e = best.setdefault(f'{a}|{b}', dict(gap=9., q=None, overlap=0.))
        if g < e['gap']: e.update(gap=round(g, 3), q=round(float(q), 1))
        e['overlap'] = max(e['overlap'], round(v, 4))
    for q in np.linspace(lo, hi, n):
        R = [(a, A.rotate((0, -q, 0))) for a, A in rotor]; C = [(a, A.rotate((-q, 0, 0))) for a, A in child]; CH = [(a, A.rotate((-q, 0, 0))) for a, A in chi]
        for (a, A), (b, B) in itertools.product(R, par + CH + [c for c in C if c[0] != 'joint_gear']): note(a, b, A, B, q)
        for (a, A), (b, B) in itertools.product(C, par): note(a, b, A, B, q)
    near = {k: v for k, v in sorted(best.items(), key=lambda kv: kv[1]['gap']) if v['gap'] < 1.5}
    (RES/f'sweep_{joint}.json').write_text(json.dumps(near, indent=1)); print(joint, round(time.time() - t, 1), 's')
    for k, v in list(near.items())[:22]: print('  ', k, v)


def assembly(joint):
    """Straight-line insertion and driver paths, checked as swept solids at the assembly step where they are used."""
    j = G.JOINTS[joint]; d = j['d']; new = {p.name: p.shape for p in G.drive(joint)}; old = {n: (l, s) for n, l, s in scene(joint)}; out = {}
    par = [s for n, (l, s) in old.items() if n in ('carrier', 'proximal_body') and l == 'parent'][0]
    y = lambda r, a, b, x=0., z=0.: cq.Solid.makeCylinder(r, b - a, cq.Vector(x, a, z), cq.Vector(0, 1, 0))
    V = lambda a, b: round(a.intersect(b).Volume(), 4)
    pts = [(G.ROTOR_PCR*np.cos(np.radians(a)), G.ROTOR_PCR*np.sin(np.radians(a))) for a in G.ROTOR_DEG]
    f = -(d - G.SHIM_P - G.HUB_GRIP) + .5                       # rotor screw head front
    lanes = [y(1.5, f, 30, float(x), float(z)) for x, z in pts]
    out['rotor_driver_d3_vs_hub'] = [V(l, new['hub']) for l in lanes]
    out['rotor_driver_d3_vs_pinion_if_fitted_first'] = [V(l, new['pinion']) for l in lanes]
    out['rotor_driver_d3_vs_housing'] = [V(l, par) for l in lanes]
    # pinion with its bearing slides in from the front along -Y, before the child is there
    out['pinion_bearing_insertion_vs_housing'] = V(y(5.36, -5.55, 25).fuse(y(5., -G.BRG_S0 - j['brg'], 25)), par)
    out['centre_driver_d3_vs_housing'] = V(y(1.5, -(j['face'] - 4.55) + .6, 40), par)
    x = lambda r, a, b: G.xcyl(r, a, b)
    out['gear_pin_path_vs_housing'] = V(x(1.499, 8.8, 30), par); out['wire_pin_path_vs_housing'] = V(x(1.499, -30, -9.5), par)
    lo = [s for n, (l, s) in old.items() if l == 'child' and n.endswith('_body')][0]
    hole = cq.Solid.makeCylinder(.999, 12, cq.Vector(-1.6, 0, 4.), cq.Vector(0, 0, 1))
    b = lo.intersect(cq.Solid.makeCylinder(1., 14, cq.Vector(-1.6, 0, -1.), cq.Vector(0, 0, 1))).BoundingBox()
    out['dowel_hole_child_metal_z'] = [round(b.zmin, 2), round(b.zmax, 2)]
    # drop-in: child, gear and shaft move together along +Y out of the cheeks, journal pins not fitted
    ch = [tess(new['joint_gear'])] + [tess(s) for n, (l, s) in old.items() if (l == 'child' and n.endswith('_body')) or n == joint.split('_')[1] + '_idler']
    fix = [tess(par), tess(new['pinion']), tess(new['hub'])]; best = None
    for q in ((0, 20, 45, 70, j['lim'][1]) if joint.endswith('mcp') else (0, 30, 60, 90)):
        worst = 0.
        for t in (.5, 1, 1.5, 2, 3, 4, 6, 8, 11, 14, 18):
            mv = [c.rotate((-q, 0, 0)).translate((0, t, 0)) for c in ch]
            worst = max(worst, max((a ^ b).volume() for a in mv for b in fix))
        best = min(best or (9e9, 0), (worst, q))
    out['drop_in_along_Y'] = dict(best_flexion_deg=best[1], worst_overlap_mm3=round(best[0], 4))
    (RES/f'assembly_{joint}.json').write_text(json.dumps(out, indent=1)); print(joint, json.dumps(out))


def variants():
    """Other joints: hub, shim, screws, bearing against each other and the vendor motor, exact solids. Teeth are the same part."""
    out = {}
    for n in ('little_mcp', 'little_pip', 'middle_mcp', 'middle_pip'):
        j = G.JOINTS[n]; rs, cs = G.screws_local(j); st, ro = G.motor(j['d']); P = G.to_pinion
        core = G.revolve([(G.TOE, 0), (G.TOE, 3.778), *G.HEEL, (5.55, 3.5), (G.BRG_S0, 3.5), (G.BRG_S0, 3.), (j['face'] + G.HIRTH['crest'], 3.), (j['face'] + G.HIRTH['crest'], 0)])
        core = core.cut(G.zcyl(1.6, 0, j['face'] - 4.55), G.zcyl(1.1, 0, 20), G.zcyl(1.5, j['face'] - .38, 20), *G.coupling_cut(j['face'], 1))
        b = {k: P(s) for k, s in dict(pinion_blank=core, hub=G.hub_local(j), shim=G.shim_local(j), screws=rs, centre=cs, bearing=G.bearing_local(j)).items()} | dict(stator=st, rotor=ro)
        hits = {f'{x}|{y}': round(v, 4) for x, y in itertools.combinations(b, 2) if (v := b[x].intersect(b[y]).Volume()) > 1e-4}
        rear = j['d'] - G.SHIM_P
        out[n] = dict(overlaps=hits, valid=all(s.isValid() for s in b.values()), hub_front_to_bearing=round(rear - G.HUB_GRIP - .5 - G.BRG_S0 - j['brg'], 2),
                      centre_thread_engaged=round(min(j['face'] - 4.55 + 6, rear) - j['face'] - .38, 2), gear_teeth=len(G.tooth_numbers(j['lim'])))
        print(n, out[n])
    (RES/'variants.json').write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    c, a = sys.argv[1], sys.argv[2:]; dict(static=static, sweep=sweep, assembly=assembly, variants=variants)[c](*a)
