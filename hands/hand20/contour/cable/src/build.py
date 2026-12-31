"""Build every cable part and the index and little check assemblies. usage: build.py [index little]"""
import json, sys
from pathlib import Path
import numpy as np, cadquery as cq
import a1_digit as A1, params as C, route as R, parts as P
ROOT = Path(__file__).resolve().parents[1]
S = lambda w: w.val() if isinstance(w, cq.Workplane) else w
COL = dict(wheel='#B5483A', tip='#F2F1EC', drum='#C79A4B', small='#6E8FA8', D='#1F77B4', P='#D9541E', ref='#8A8F93')


def loc(T): return cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))


def fan(d):
    """Relief behind the spread pivot so the carrier does not rake the palm wires when it turns."""
    out = None; lo, hi = C.limits(d)['spread']
    for s in 'DP':
        x = C.X_D if s == 'D' else C.X_P1; m = 1 if s == 'D' else -1; n = R.centreline(d, (0, 0, 0, 0), s)[0][1]; a, b = np.array(n[-2]), np.array(n[-1]); u = (a-b)/np.linalg.norm(a-b)
        z = lambda y: m*b[2] + (m*u[2]/u[1])*(y+24) - C.WIRE/2 - .35
        ys = (-24. - C.EYE_HALF + .3, -36.); t = [np.tan(np.radians(v)) for v in (lo-1.5, hi+1.5)]
        xs = lambda y, k: x + (y+24)*(-t[k])*-1                                   # carrier frame: palm wire swings by -spread
        pl = lambda y: [(min(xs(y, 0), xs(y, 1)) - .7), (max(xs(y, 0), xs(y, 1)) + .7)]
        (a0, a1), (b0, b1) = pl(ys[0]), pl(ys[1])
        w = cq.Workplane('XY', origin=(0, 0, min(z(ys[0]), z(ys[1])))).polyline([(a0, ys[0]), (a1, ys[0]), (b1, ys[1]), (b0, ys[1])]).close().extrude(6)
        w = w.cut(P.box(-20, 20, A1.SPREAD_Y-4, A1.SPREAD_Y+4, 9.4, 20)); w = w if m > 0 else w.mirror('XY'); out = w if out is None else out.union(w)
    return out


def parts(d):
    """[(name, link, solid, colour, moving)] link frames at zero; wheels and drum also turn with the wire."""
    out = []; add = lambda n, l, s, c: out.append((n, l, S(s), COL[c]))
    c0, _ = C.drum(d); w, E = P.drum(d); add('drum', 'drum', w, 'drum')
    for s in 'DP': p, v = E[s]; add(f'stop_drum_{s}', 'drum', P.stop(p + .9*v, v), s)
    add('mcp_wheel', 'mcp_wheel', P.wheel(d, 0), 'wheel'); add('pip_wheel', 'pip_wheel', P.wheel(d, 1), 'wheel')
    add('mcp_lip', 'carrier', P.lip(d)[0], 'small'); add('pip_keeper_pin', 'proximal', P.keeper_pin(d).translate((0, A1.DIGITS[d]['L'][0], 0)), 'small')
    for s in 'DP':
        for k, e in zip(('inner', 'outer'), P.eyelet(s)): add(f'eyelet_{s}_{k}', 'carrier', e, 'small')
    add('distal', 'distal', P.distal(d), 'tip'); h = C.TENSION_STROKE/2
    sl = P.slider().translate((h, 0, 0)); add('tension_slider', 'distal', P.to_bay(sl), 'drum'); add('tension_screw', 'distal', P.to_bay(P.tension_screw()), 'small'); add('side_plate', 'distal', P.to_bay(P.side_plate()), 'ref')
    a, s0, s1 = map(np.array, R.tip_stop()); add('stop_tip_P', 'distal', P.stop(s0, (s1-s0)/np.linalg.norm(s1-s0)), 'P')
    q = R.bay_path(); add('stop_tip_D', 'distal', P.stop(q[-1], np.subtract(q[-1], q[-2])/np.linalg.norm(np.subtract(q[-1], q[-2]))), 'D')
    return out


def frame(d, q):
    F = A1.frames(d, q); w = R.wheel_turn(d, q); L1 = A1.DIGITS[d]['L'][0]
    F['mcp_wheel'] = F['carrier']@A1.rot('-X', w[0]); F['pip_wheel'] = F['proximal']@A1.tr(0, L1, 0)@A1.rot('-X', w[1])
    F['drum'] = A1.tr(*C.drum(d)[0])@A1.rot('-X', R.drum_turn(d, q)); return F


def housings(d):
    """A1 parts that stay, with wire-run changes and dorsal-only Ø2 dowels (no palmar dowel). Reference only."""
    keep = [p for p in A1.build(d) if p.name not in ('mcp_idler', 'pip_idler', 'distal') and not p.name.startswith('wire_')]
    e = P.EYE_BOX; h = C.EYE_HALF; g = .03
    for p in keep:
        if p.name == 'carrier':
            w = cq.Workplane(obj=p.shape)
            for m in (1, -1): z = sorted((m*(e[2]-g), m*(e[3]+g))); w = w.cut(P.box(-9.6, e[1]+g, A1.SPREAD_Y-h-g, A1.SPREAD_Y+h+g, *z))
            w = w.cut(fan(d)); _, hole, (y0, y1, z0, z1) = P.lip(d)
            ear = P.box(*C.CHEEK_X, y0, y1, 2., z1).union(P.box(*C.CHEEK_X, y0, y1, -1, 3)).cut(P.cyl('X', .85, -10, 0, hole)).cut(P.cyl('X', 1.55, -10, 0))
            p.shape = S(w.union(ear).cut(P.cyl('X', .5, -10, -8, (0, -4.05, 0))))
        if p.name == 'proximal_body':
            L1 = A1.DIGITS[d]['L'][0]; r = C.radii(d)[1]; ear = P.box(*C.CHEEK_X, L1-2., L1, 2., r+C.KEEPER_R+.9)
            ear = ear.cut(P.cyl('X', 1.55, -10, 0, (0, L1, 0))).cut(P.cyl('X', .5, -10, 0, (0, L1-1, r+C.KEEPER_R)))
            p.shape = S(cq.Workplane(obj=p.shape).union(ear).cut(P.cyl('X', .5, -10, -8, (0, L1-4.05, 0))))
    out = [(p.name, p.link, p.shape, p.color) for p in keep]
    # Dorsal-only Ø2 torque dowels (X=-1.60, Y=0; length 6 MCP in proximal, length 5 PIP in middle; palmar dowel deleted)
    out.append(('mcp_dorsal_dowel', 'proximal', S(P.dorsal_dowel('mcp')), COL['small']))
    out.append(('pip_dorsal_dowel', 'middle', S(P.dorsal_dowel('pip')), COL['small']))
    return out


def strand(d, q, s): return cq.Compound.makeCompound(P.tube(R.world(d, q, s), C.WIRE/2))


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser(description='Build Contour cable CAD STEP parts and assemblies.')
    ap.add_argument('digits', nargs='*', default=list(C.FINGERS))
    ap.add_argument('--variant', choices=(*C.VARIANTS.keys(), 'both'), default=C.DEFAULT_VARIANT)
    args = ap.parse_args()
    variants = list(C.VARIANTS.keys()) if args.variant == 'both' else [args.variant]
    names = args.digits or list(C.FINGERS)
    poses_cfg = C.POSES['poses']
    for vname in variants:
        C.set_variant(vname)
        rep = {'variant': vname, 'wire_mm': C.WIRE, 'groove_r_mm': C.GROOVE_R, 'parts': {}}
        out_root = ROOT / 'cad' / vname
        for d in names:
            mine = parts(d); hs = housings(d); (out_root / d).mkdir(parents=True, exist_ok=True)
            for n, l, s, c in mine:
                rep['parts'][f'{d}/{n}'] = dict(
                    link=l, valid=s.isValid(), solids=len(s.Solids()),
                    volume_mm3=round(s.Volume(), 2), steel_g=round(s.Volume()*7.8e-3, 2),
                    box=[round(v, 2) for v in (s.BoundingBox().xlen, s.BoundingBox().ylen, s.BoundingBox().zlen)],
                )
                cq.exporters.export(cq.Workplane(obj=s), str(out_root / d / f'{n}.step'))
            for tag in ('neutral', 'graceful', 'fist'):
                if tag == 'neutral':
                    q = (0, 0, 0, 0)
                else:
                    pw = poses_cfg[tag][d]
                    q = (C.side(d)*pw[0], pw[1], pw[2], pw[3])
                F = frame(d, q); a = cq.Assembly(name=f'{d}_{vname}_{tag}')
                for n, l, s, c in mine + [(f'ref_{n}', l, s, c) for n, l, s, c in hs]:
                    a.add(s, name=n, loc=loc(F[l]), color=cq.Color(c))
                for s in 'DP':
                    w = strand(d, q, s)
                    rep['parts'][f'{d}/strand_{s}_{tag}'] = dict(
                        valid=w.isValid(), length_mm=round(w.Volume()/(np.pi*C.WIRE**2/4), 2)
                    )
                    a.add(w, name=f'strand_{s}', color=cq.Color(COL[s]))
                a.export(str(out_root / f'{d}_cable_{tag}.step'))
        if set(names) == set(C.FINGERS):
            import api as API
            API.export_step(out_root / 'contour_cable_4digits_world_neutral.step', digit=None, q=None, frame='world', include_strands=True, variant=vname)
        print(f'[{vname}] built {len(rep["parts"])} entries, all_valid={all(v["valid"] for v in rep["parts"].values())}')
        (ROOT / 'results' / f'build_{vname}_{"_".join(names)}.json').write_text(json.dumps(rep, indent=1))
