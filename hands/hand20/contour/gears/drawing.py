"""One A3 inspection sheet, sections cut from the real solids. Output exports/CT-GR01.pdf"""
import onecpu
onecpu.limit_one_thread()
from math import cos, degrees, pi, radians, sin, tan
from pathlib import Path
import cadquery as cq
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import miter as G
MM = 1/25.4; W, H = 420, 297
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 6.6, 'pdf.fonttype': 42, 'hatch.linewidth': .25})
fig = plt.figure(figsize=(W*MM, H*MM)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis('off')
INK, DIM, RED = '#111111', '#1F4E79', '#A33225'


class View:
    def __init__(s, ox, oy, k, title): s.o = np.array([ox, oy]); s.k = k; s.title = title
    def p(s, a, b): return s.o + s.k*np.array([a, b])

    def section(s, shape, uv, hatch='////', fc='#F4F1E8'):
        """Cut at the plane z = 0 and draw filled faces. uv maps a 3D point to view axes."""
        cut = shape.intersect(cq.Face.makePlane(60, 60, cq.Vector(0, 0, 0), cq.Vector(0, 0, 1)))
        for f in cut.Faces():
            path = []
            for w in [f.outerWire(), *f.innerWires()]: path.append(s.wire(w, uv))
            verts = np.vstack(path); codes = np.concatenate([[1] + [2]*(len(q) - 2) + [79] for q in path])
            ax.add_patch(matplotlib.patches.PathPatch(matplotlib.path.Path(verts, codes), fc=fc, ec=INK, lw=.55, hatch=hatch))

    def wire(s, w, uv):
        pts = []
        for e in ordered(w):
            pts += e
        q = np.array([s.p(*uv(p)) for p in pts]); return np.vstack([q, q[:1]])

    def line(s, a, b, **k): (x, y), (u, v) = s.p(*a), s.p(*b); ax.plot([x, u], [y, v], **({'color': INK, 'lw': .5} | k))
    def center(s, a, b): s.line(a, b, color='#666666', lw=.35, dashes=(10, 2, 2, 2))

    def dim(s, a, b, off, text, horiz=True, side=1):
        """Linear dimension between view points a and b, dimension line at view coordinate off."""
        a, b = np.array(a, float), np.array(b, float); i = 0 if horiz else 1
        pa, pb = a.copy(), b.copy(); pa[1 - i] = off; pb[1 - i] = off
        for u, v in ((a, pa), (b, pb)): s.line(u, v, color=DIM, lw=.25)
        (x, y), (u, v) = s.p(*pa), s.p(*pb)
        ax.annotate('', (x, y), (u, v), arrowprops=dict(arrowstyle='<|-|>,head_width=.09,head_length=.22', lw=.35, color=DIM, shrinkA=0, shrinkB=0))
        m = ((x + u)/2, (y + v)/2)
        if horiz: ax.text(m[0], m[1] + .7, text, ha='center', va='bottom', color=DIM)
        else: ax.text(m[0] - .7, m[1], text, ha='right', va='center', color=DIM, rotation=90)

    def note(s, a, xy, text, ha='left'):
        ax.annotate(text, s.p(*a), xy, color=DIM, ha=ha, va='center', arrowprops=dict(arrowstyle='-|>,head_width=.08,head_length=.2', lw=.35, color=DIM, shrinkA=0, shrinkB=0))


def ordered(w):
    """Edges of a wire as point lists joined end to end."""
    es = [[p.toTuple() for p in e.positions(np.linspace(0, 1, 2 if e.geomType() == 'LINE' else 14))] for e in w.Edges()]
    out = [es.pop(0)]
    while es:
        t = np.array(out[-1][-1]); d = [(min(np.linalg.norm(np.array(e[0]) - t), np.linalg.norm(np.array(e[-1]) - t)), i) for i, e in enumerate(es)]
        i = min(d)[1]; e = es.pop(i); out.append(e if np.linalg.norm(np.array(e[0]) - t) <= np.linalg.norm(np.array(e[-1]) - t) else e[::-1])
    return out


def text(x, y, lines, size=6.6, lh=3.7, **k):
    for i, l in enumerate(lines): ax.text(x, y - i*lh, l, va='top', fontsize=size, **k)


ax.add_patch(plt.Rectangle((8, 8), W - 16, H - 16, fill=False, lw=.8))
P = {p.name: p.shape for p in G.drive('index_mcp')}; j = G.JOINTS['index_mcp']
top = lambda q: (q[0], q[1])

# A assembly
A = View(80, 256, 5, 'A'); st, ro = G.motor(j['d'])
crop = G.box(-12, 12, -14.2, 6, -12, 12)
A.section(st.intersect(crop), top, '', '#E3E5E6'); A.section(ro.intersect(crop), top, '', '#D3D7DA')
for n, h, c in (('hub', '////', '#E9EDF0'), ('pinion_shim', '', RED), ('pinion', '\\\\\\\\', '#F1E2C2'), ('bearing', 'xx', '#FFFFFF'), ('centre_screw', '', '#B8BCC0'),
                ('joint_gear', '////', '#F1E2C2'), ('gear_shim', '', RED), ('pin_gear', '', '#D8DADB'), ('pin_wire', '', '#D8DADB')): A.section(P[n], top, h, c)
A.center((0, 4), (0, -15)); A.center((-11, 0), (10.5, 0))
A.dim((0, 0), (0, -5), -12.1, 'pitch apex to heel 5.00', False)
A.dim((6.7, 0), (6.7, -11.4), 10.4, 'MCP 11.40  PIP 11.00 (ref)', False)
A.dim((0, 0), (6.4, 0), 3.6, '6.40')
A.note((5.9, -11.3), (140, 192), 'pinion shim 0.20 nominal'); A.note((6.5, -2.2), (140, 262), 'gear shim 0.20 nominal, Ø3/Ø6')
A.note((4.8, -7.3), (140, 218), 'MR106 bearing, light press on\npinion, outer ring slides'); A.note((0, -9.25), (22, 208), 'face\ncoupling'); A.note((-1.2, -4.4), (22, 240), 'M2x6')
ax.text(18, 285, 'A  Drive section, index MCP, 5:1', weight='bold', fontsize=8); ax.text(18, 281.3, 'Local digit view. Index, middle and ring are mirror-built, see note 7.', fontsize=6)

# B pinion, axis vertical, apex at top
B = View(212, 274, 7, 'B'); B.section(P['pinion'], top); B.center((0, .6), (0, -10.4)); B.center((-6.4, 0), (6.4, 0))
ax.text(172, 285, 'B  Pinion, 7:1 (same part for seven of eight joints)', weight='bold', fontsize=8)
B.dim((-3.78, 0), (-3.78, -3.28), -4.6, '3.28', False); B.dim((-3.5, 0), (-3.5, -5.85), -6.2, '5.85 -0.02', False); B.dim((-2.95, 0), (-2.95, -9.53), -7.4, '9.53 ref', False)
B.dim((-3, -9.4), (3, -9.4), -10.6, 'Ø6 k5'); B.dim((-1.1, -9.0), (1.1, -9.0), -11.8, 'Ø2.20'); B.note((3.4, -5.7), (250, 226), 'Ø7.0 max shoulder,\nsquare within 0.005')
B.note((5.35, -4.65), (253, 240), 'Ø10.71 -0.03'); B.note((1.6, -4.0), (250, 252), 'Ø3.20, seat 4.70 from apex'); B.note((2.6, -9.25), (245, 210), '12-tooth 60° face coupling\npitch plane 9.25 ±0.01,\nOD 5.90 ID 3.00')

# C joint gear section
C = View(338, 256, 6, 'C'); C.section(P['joint_gear'], top); C.center((-9.5, 0), (8, 0)); C.center((0, 3.5), (0, -6.6))
ax.text(290, 285, 'C  Joint gear with shaft, index MCP, 6:1', weight='bold', fontsize=8)
C.dim((0, -5.4), (6.4, -5.4), -6.8, '6.40 -0.02'); C.dim((-8.2, -2.8), (0, -2.8), -6.8, '8.20'); C.dim((-9.6, -2.8), (-9.6, 2.8), -10.2, 'Ø5.60 g6', False)
C.dim((2.45, 2.3), (3.28, 2.3), 3.5, ''); C.note((2.8, 2.3), (362, 279), 'neck Ø4.60, 2.45 to 3.28'); C.note((5.7, 1.5), (392, 270), 'Ø3 H7 x 1.40,\nM2 to x 1.60', 'center'); C.note((-7.6, 1.5), (296, 276), 'Ø3 H7 x 1.20, M2 to x -4.00'); C.note((-1.6, 0), (300, 236), 'Ø2 H7 through,\nx -1.60, along Z')

# D joint gear end view: outline at the heel plane s = 5
Dv = View(330, 164, 6, 'D'); o = G.outline(); ks = list(G.tooth_numbers(j['lim'])); pts = []
for k in ks:
    c = (k + .5)*G.PITCH; f = o['flank']
    pts += [(5*o['rf'], c - G.PITCH/2)] + [(5*o['rf'], c - o['hr'])] + [(5*r, c - h) for r, h in f] + [(5*r, c + h) for r, h in f[::-1]] + [(5*o['rf'], c + o['hr'])]
pts += [(5*o['rf'], (ks[-1] + 1)*G.PITCH), (2.8, (ks[-1] + 1)*G.PITCH)] + [(2.8, a) for a in np.linspace((ks[-1] + 1)*G.PITCH, ks[0]*G.PITCH + 2*pi, 60)]
xy = np.array([Dv.p(r*sin(a), -r*cos(a)) for r, a in pts]); ax.add_patch(plt.Polygon(xy, fc='#F1E2C2', ec=INK, lw=.55))
ax.add_patch(plt.Circle(Dv.p(0, 0), 30, fill=False, lw=.3, ls=(0, (10, 3, 2, 3)), color='#666666')); Dv.center((-3.6, 0), (6.6, 0)); Dv.center((0, 3.6), (0, -6.6))
ax.text(290, 205, 'D  Joint gear teeth at heel plane, 6:1', weight='bold', fontsize=8)
a0, a1 = ks[0]*18, (ks[-1] + 1)*18
for a in (a0, a1): Dv.line((2.8*sin(radians(a)), -2.8*cos(radians(a))), (6.5*sin(radians(a)), -6.5*cos(radians(a))), color=DIM, lw=.3)
ax.text(*Dv.p(6.2, -4.6), f'MCP {len(ks)} teeth, {a0}° to {a1}°\nPIP 8 teeth, -18° to 126°\ncut only in tooth spaces\nspace centre on -Y at 0°', color=DIM, va='top')
ax.text(*Dv.p(-.4, -6.9), '-Y (pinion)', fontsize=6, ha='right'); ax.text(*Dv.p(6.7, .2), '-Z', fontsize=6)

# E hub
E = View(212, 222, 6, 'E')
E.section(P['hub'], top); E.center((0, -8.4), (0, -11.9))
ax.text(172, 176, 'E  Rotor hub, MCP, 6:1 (PIP is 0.40 shorter)', weight='bold', fontsize=8)
E.dim((-6.4, -11.2), (6.4, -11.2), -12.8, 'Ø12.80 -0.05'); E.dim((6.4, -10), (6.4, -11.2), 8.2, '1.20 ±0.02', False)
E.dim((-2.95, -9.25), (-6.4, -11.2), -7.6, '1.95 ±0.01', False); E.note((5.0, -10.6), (240, 143), '5 x Ø1.90 on Ø10.20, at 30, 150,\n210, 270, 330° from the motor drawing'); E.note((-.9, -10.6), (182, 143), 'M2, 1.5 full thread')

# tables
text(18, 172, ['Tooth data (each gear)'], 8, weight='bold')
rows = [('Type', 'straight bevel, spherical involute, standard taper'), ('Module at heel / teeth', '0.500 / 20 : 20'), ('Shaft angle / pressure angle', '90° / 20°'),
        ('Pitch cone / tip cone / root cone', f'45.000° / {degrees(G.DA):.3f}° / {degrees(G.DF):.3f}°'), ('Base cone', f'{degrees(G.DB):.3f}°'), ('Outer cone distance / face', f'7.071 / {G.RE - G.TOE*2**.5:.2f}'),
        ('Addendum / dedendum at heel', '0.500 / 0.625'), ('Root fillet at heel', 'R0.10'), ('Contact ratio (geometry)', '1.64'), ('Normal backlash at heel, assembled', '0.030, accept 0.020 to 0.040'),
        ('Chordal pitch thickness at heel', f'{10*sin(G.half_angle(G.DP)):.3f} -0.010'), ('Tip land at heel', f'{10*o["ra"]*o["flank"][-1][1]:.2f}')]
for i, (a, b) in enumerate(rows):
    y = 166.5 - i*4.4; ax.text(18, y, a, va='top'); ax.text(68, y, b, va='top'); ax.plot([18, 160], [y - 3.7]*2, color='#BBBBBB', lw=.25)
text(18, 108, ['Requested accuracy (numbers rule, no ISO grade is claimed)'], 8, weight='bold')
acc = ['Single pitch 0.006, total pitch 0.018 over the used teeth, runout to Ø6 or Ø5.6 datum 0.012.', 'Flank Ra 0.4 or better. Length crown 0.003 to 0.006 at each end, not in the CAD.',
       'Double-check on the matched pair: rolled free play change below 0.010 over the used arc.', 'Bearing pattern on both flanks: centre 40 to 70 % of the face, clear of toe, heel and tip edges.',
       'ISO 17485 covers normal module 1.0 and up. Small modules are only in its informative Annex C.']
text(18, 102.5, acc)
text(18, 78, ['Notes'], 8, weight='bold')
notes = ['1  mm. Tolerances ±0.03 unless stated. Break edges 0.05, never on active flanks. Heel tip chamfer 0.05.',
         '2  Material request: custom hardened steel >=58 HRC (case 0.08-0.12 if carburised). Stock KG M50S20 (0.14-0.15 N·m) is NOT substitutable.',
         '    Finish the Ø2 and Ø3 holes, the coupling and the journal after hardening.',
         '3  Shim BOTH gears by equal steps with precision shims (±0.005 mm; do NOT use standard DIN 988 -0.04/0). 0.010 each -> 0.0097 backlash.',
         '4  Pinion shim range 0.05 to 0.35. Rotor screws NBK SNZCXS-M1.6-3 engage 1.45 to 1.75 (never past 2.20).',
         '5  Order: hub+shim on motor, front cap, pinion+MR106 bearing (check axial thrust retention!), M2x6, child+gear, gear shim, Ø3/M2 pins.',
         '6  M2 screw NBK SNZCXS-M2-6 (0.22 N·m supplier limit). Cheek bush Ø4.5 H7 / Ø3 (1.2 & 2.2 mm custom length; stocked starts at 3.0 mm).',
         '7  Index, middle, ring: mirror the joint gear in X. Pinion, hub, shims and bearing do not change (little PIP uses 2.5 mm open MR106).',
         '8  Custom precision-made pair required; no fatigue proof claimed (bench cap 0.35 N·m). Printed teeth at m0.5 are not functional.']
text(18, 72.5, notes)
ax.add_patch(plt.Rectangle((262, 8), 150, 30, fill=False, lw=.6))
ax.text(266, 33, 'HAND20 CONTOUR   CT-GR01   Rev P1', fontsize=11, weight='bold', va='center')
ax.text(266, 25.5, 'Miter drive m0.5 z20/20 90°, inspection sheet', fontsize=8, va='center')
ax.text(266, 19.5, 'PROTOTYPE QUOTE AND INSPECTION ONLY. Nothing made, loaded or measured.', fontsize=6.6, va='center', color=RED)
ax.text(266, 14, 'A3, scales as marked at full size. Source miter.py. 2026-12-30', fontsize=6.6, va='center')
out = Path(__file__).parent/'exports'; fig.savefig(out/'CT-GR01.pdf', metadata={'CreationDate': None}); print('ok', (out/'CT-GR01.pdf').stat().st_size)
