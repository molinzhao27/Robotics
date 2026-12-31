"""Slim s0.2 one-motor coupon. From hands/hand20: python qualification/slim/coupon.py

Four small prints and one machining master, all drive-local mm (+X output).
  tail_gauge  sits on the four ears like the metal seat, rails end at X -11.25
  step_key    1.20 / 1.70 / 3.15 practice heights for the tail gauge
  root_trial  s0.2 rotor root, for clocking and collar room only
  cup         replaces G2, which cannot fit the s0.2 collar or the Slim links
Contract numbers are read from slim.architecture.stack and never changed here.
"""
import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))
import cadquery as cq  # noqa: E402
from slim.architecture import stack  # noqa: E402
from slim.profile import CONFIG  # noqa: E402
from qualification import gauges  # noqa: E402
from qualification.gauges import rod, taper  # noqa: E402

SEAT_X, RAIL_X, DECK_X = stack.SEAT_FRONT, stack.TAIL_BACK, stack.REAR
HEIGHT = SEAT_X - RAIL_X                    # 12.00, ear rear face to rail plane
GAP = CONFIG['interface']['tail']['running_gap']
BUDGET = DECK_X - RAIL_X                    # 1.70
STEPS = (1.20, BUDGET, 3.15)                # clear pass, no gap left, baseline
LANE, GATE_Y = 6.0, 12.0                    # wire lane from slim-wiring.md
BLOCK_Y, BLOCK_Z = (-13., 17.), 13.
NECK = 14.                                  # contract width
# Cup diameters and slot. Real Slim necks reach 14.04 where they leave the rim.
MASTER = {'barrel_bore': 16.05, 'collar_bore': 14.65, 'slot': 14.3}
TRIAL = {'barrel_bore': 16.20, 'collar_bore': 14.80, 'slot': 14.6}
RIM, SHOULDER, NECK_END, END = 2.75, gauges.SHOULDER, 11.50, 13.00
RELIEF_Z = 6.0                              # parent link beside the barrel
YOKE_Y, FLAT_Y = 6.4, -8.45                 # thumb yokes, front and parent side


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def one(shape):
    solids = shape.clean().Solids()
    gauges.require(len(solids) == 1, f'Expected one solid, got {len(solids)}')
    return solids[0]


def tail_gauge(bore=16.4):
    """Both datum faces are flat and parallel, so calipers can measure HEIGHT."""
    y0, y1 = BLOCK_Y
    body = box(RAIL_X, SEAT_X, y0, y1, -BLOCK_Z, BLOCK_Z)
    cuts = [rod(RAIL_X - 1, SEAT_X + 1, bore),
            taper(SEAT_X - .4, SEAT_X, bore, bore + .8),
            box(RAIL_X - 1, DECK_X, y0 - 1, GATE_Y, -8.7, 8.7),
            box(RAIL_X - 1, DECK_X, GATE_Y - 1, y1 + 1, -LANE, LANE)]
    # Sight notches at the four flats between the ears. Two mark the +Z side.
    for y, z in ((0, BLOCK_Z), (3, BLOCK_Z), (0, -BLOCK_Z), (y0, 0), (y1, 0)):
        cuts.append(box(RAIL_X - 1, SEAT_X + 1, -.6, .6, -.6, .6)
                    .rotate((0, 0, 0), (1, 0, 0), 45).translate((0, y, z)))
    return one(body.cut(*cuts))


def step_key():
    """Modelled lying on the deck. Three 9 mm long steps rise toward +Y."""
    x, w = DECK_X, 3.
    parts = [box(x - h, x, -13.5 + 9 * i, -4.5 + 9 * i, -w, w) for i, h in enumerate(STEPS)]
    return one(parts[0].fuse(*parts[1:]))


def root_trial(hole=2.0):
    """Exact s0.2 outline. Only the screw holes differ, larger and with a cone
    under each recess so nothing overhangs. Never judge screw depth with it."""
    r, d = stack.CBORE_R, stack.CBORE_DEPTH
    cuts = []
    for y, z in stack.ROTOR_YZ:
        cuts += [rod(stack.ROOT_BACK - 1, stack.FRONT + 1, hole, y, z),
                 cq.Solid.makeCone(hole / 2, r, r - hole / 2,
                                   (stack.FRONT - d - r + hole / 2, y, z), (1, 0, 0))]
    return one(stack.root(16., NECK).cut(*cuts))


def cup(c=MASTER):
    """Slides on from +X over a fitted root, stops on the fixed rim at X 9.45."""
    half = c['slot'] / 2
    cuts = [rod(RIM - 1, SHOULDER, c['barrel_bore']),
            taper(RIM, RIM + .4, c['barrel_bore'] + .8, c['barrel_bore']),
            rod(SHOULDER - 1, END + 1, c['collar_bore']),
            taper(SHOULDER, SHOULDER + .15, c['collar_bore'] + .3, c['collar_bore']),
            box(RIM - 1, NECK_END, 0, 20, -half, half),
            box(RIM - 1, SHOULDER, -20, 0, -RELIEF_Z, RELIEF_Z),
            box(RIM - 1, SHOULDER + .45, -20, FLAT_Y, -20, 20),
            box(NECK_END - 1, END + 1, YOKE_Y, 20, -20, 20)]
    return one(rod(RIM, END, 20).cut(*cuts))


def play(c=MASTER, barrel=15.99, collar=14.58):
    """Worst shift of the root axis from the barrel toward +Y, -Y and either Z."""
    def reach(bore, od, opening=0.):   # a wall gap lets the disc creep into it
        return (bore - od) / 2 / math.sqrt(1 - (opening / bore) ** 2)
    a, b, slot, relief = c['barrel_bore'], c['collar_bore'], c['slot'], 2 * RELIEF_Z
    return {'+Y': reach(a, barrel, relief) + reach(b, collar, slot),
            '-Y': reach(a, barrel, slot) + reach(b, collar),
            'Z': reach(a, barrel) + reach(b, collar)}


def shapes(bore=16.4, trial=TRIAL):
    return {'tail_gauge': gauges.lay(tail_gauge(bore), False),
            'step_key': gauges.lay(step_key(), False),
            'root_trial': gauges.lay(root_trial(), False),
            'cup_trial': gauges.lay(cup(trial), False),
            'cup_master': (cup(), None)}


def plate(out, rows, gap=8.):
    """The four prints side by side in one STL, still separate bodies."""
    x, meshes = 0., []
    for row in rows:
        m = gauges.trimesh.load_mesh(out / row['stl'])
        m.apply_translation((x - m.bounds[0, 0], -m.bounds[:, 1].mean(), 0))
        x = m.bounds[1, 0] + gap
        meshes.append(m)
    both = gauges.trimesh.util.concatenate(meshes)
    both.merge_vertices()
    gauges.require(both.body_count == len(rows) and both.is_watertight, 'Plate defect')
    both.export(out / 'plate.stl')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--out', type=Path, default=HERE / 'exports')
    p.add_argument('--bore', type=float, default=16.4, help='tail gauge bore')
    p.add_argument('--barrel-bore', type=float, default=TRIAL['barrel_bore'])
    p.add_argument('--collar-bore', type=float, default=TRIAL['collar_bore'])
    a = p.parse_args()
    gauges.require(16.1 <= a.bore <= 16.8 and 15.8 <= a.barrel_bore <= 16.6
                   and 14.4 <= a.collar_bore <= 15.2, 'Bore outside the sensible range')
    trial = TRIAL | {'barrel_bore': a.barrel_bore, 'collar_bore': a.collar_bore}
    a.out.mkdir(parents=True, exist_ok=True)
    rows = [gauges.export(n, s, a.out, m) for n, (s, m) in shapes(a.bore, trial).items()]
    # The master is made by a machinist from STEP. A mesh would invite printing it.
    (a.out / 'cup_master.stl').unlink()
    for row in rows:
        if not row['printable']:
            row.pop('stl'), row.pop('stl_sha256')
    plate(a.out, [r for r in rows if r['printable']])
    layers = {f'{t:.2f}': {f'{h:.2f}': gauges.printed(h, t) for h in (HEIGHT, SEAT_X - DECK_X, *STEPS)}
              for t in (.10, .20)}
    (a.out / 'manifest.json').write_text(json.dumps({
        'module': 'qualification.slim', 'contract': CONFIG['schema'], 'units': 'mm',
        'tail_mm': {'seat_to_rail': HEIGHT, 'budget': BUDGET, 'running_gap': GAP, 'steps': STEPS},
        'cup_mm': {'master': MASTER, 'trial': trial}, 'height_on_layers_mm': layers,
        'physical_test': False, 'hardware_fit': 'unverified', 'parts': rows}, indent=2) + '\n')
    print(f'{len(rows)} solids in {a.out}. CAD only, no motor measured')


if __name__ == '__main__':
    main()
