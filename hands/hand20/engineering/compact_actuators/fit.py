"""Does a published compact actuator fit the HAND20 bones, and what can it hold?

Nominal arithmetic on manufacturer dimensions. Standard library only, runs in
under a second:  python fit.py            prints the tables
                 python fit.py --write    also refreshes results.json
A positive margin is a reason to buy a sample, not a release.
"""
import json
import sys
from math import cos, hypot, radians, sin
from pathlib import Path

HERE = Path(__file__).resolve().parent
ACT = json.loads((HERE / 'actuators.json').read_text())['actuators']
HAND = json.loads((HERE / 'hand.json').read_text())
FINGERS = ('index', 'middle', 'ring', 'little')
ASSUME = HAND['assumed']
G = 9.80665


# ---- length along the finger -------------------------------------------------
def margin(name, digit, place):
    """Spare length in mm. Negative means it does not fit.

    proximal: turns the second bend, body lies in the first bone.
    middle:   turns the third bend, body lies in the second bone behind a
              compact second-bend drive of the same family.
    tip:      turns the third bend, body lies in the fingertip, reversed.
    """
    a, b, c = HAND['lengths'][digit]
    m = ACT[name]
    if place == 'proximal':
        return a - m['behind'] - HAND['child_clear_radius']
    if place == 'middle':
        if 'series_pitch' in m:
            return b - m['series_pitch']
        return b - m['behind'] - m['head'] - ASSUME['body_gap']
    if place == 'tip':
        return c - HAND['tip_allowance'] - m['behind']
    raise ValueError(place)


# ---- width along the joint axis ----------------------------------------------
def widths(name):
    """(hard, covered) at the joint including the parts that must sit outside it."""
    m = ACT[name]
    if name == 'J1506':
        hard = HAND['target']['slim_j1506_hard']
    elif name == 'K1406':
        # Horn arm ends flush with the horn. The other arm runs on the rear pin.
        hard = m['width_body'] + m['horn']['projection'] + ASSUME['running_gap'] + ASSUME['pin_arm']
    elif name.startswith('X16'):
        # Same root, screws and tail as the J1506 stack.
        hard = m['width'] + HAND['target']['slim_j1506_hard'] - ACT['J1506']['width']
    else:
        hard = m['width']          # mating ears fit inside the drawn envelope
    return hard, hard + 2 * ASSUME['skin_each_side']


# ---- K1406 at both bends, motion check in the bending plane --------------------
def _seg_gap(p, q, r, s, n=60):
    """Distance between two segments by dense sampling of one against the other."""
    best = 1e9
    for (a, b, c, d) in ((p, q, r, s), (r, s, p, q)):
        dx, dy = d[0] - c[0], d[1] - c[1]
        L = dx * dx + dy * dy
        for i in range(n + 1):
            x = a[0] + (b[0] - a[0]) * i / n
            y = a[1] + (b[1] - a[1]) * i / n
            t = max(0., min(1., ((x - c[0]) * dx + (y - c[1]) * dy) / L)) if L else 0.
            best = min(best, hypot(x - c[0] - t * dx, y - c[1] - t * dy))
    return best


def body_gap(digit, pip, dip):
    """Air between a K1406 in the first bone and one in the tip, side view."""
    k = ACT['K1406']
    b = HAND['lengths'][digit][1]
    u, v = radians(pip), radians(pip + dip)
    end = (b * cos(u), -b * sin(u))
    tip = (end[0] + k['axis_offset'] * cos(v), end[1] - k['axis_offset'] * sin(v))
    return _seg_gap((-k['axis_offset'], 0.), (0., 0.), end, tip) - k['depth']


def arm_half_width(bend, clear=.3, reach=13.):
    """Widest half width of a straight horn arm that misses the taller motor end.

    The arm lies below the 0.6 mm motor step, so it may not swing over it.
    Points on the arm: r along the arm, w across it. Body axis is +x.
    """
    k = ACT['K1406']
    step, half = k['motor_step_from_output_axis'] - clear, k['depth'] / 2 + clear
    th = radians(180 - bend)
    w = 0.
    while w < half:
        for i in range(131):
            r = reach * i / 130
            x, y = r * cos(th) + w * sin(th), r * sin(th) - w * cos(th)
            if x > step and abs(y) < half:
                return round(w, 2)
        w += .02
    return half


def horn_pressure(torque):
    """Peak pressure on the horn's flat in MPa, triangular contact on one half."""
    h = ACT['K1406']['horn']
    r = h['diameter'] / 2
    chord = (r * r - (h['across_flat'] - r) ** 2) ** .5
    return 3 * torque * 1000 / (h['flat_height'] * chord ** 2)


# ---- load at the fingertip -----------------------------------------------------
PLANS = {
    'J1506 everywhere': ('J1506', 'J1506'),
    'K1406 second bend + K1406 in tip': ('K1406', 'K1406'),
    'C15 second bend + K1406 in tip': ('JRM-C1524.6', 'K1406'),
    'C17 second bend + K1406 in tip': ('JRM-C1726.3', 'K1406'),
}


def ceiling(digit, plan, pose, budget=1.):
    """(newton, joint) pressing at the fingertip, adverse gravity, rated torque.

    Same rule as engineering/loads: force normal to the last bone at the skin
    tip. The first bend stays a J1506. Compact masses sit at mid body, assumed.
    """
    pip, dip = PLANS[plan]
    L = HAND['lengths'][digit]
    ang, t = [], 0.
    for q in HAND['poses'][pose][digit]:
        t += radians(q)
        ang.append(t)
    d = [(cos(x), -sin(x)) for x in ang]
    o = [(0., 0.)]
    for i in range(3):
        o.append((o[i][0] + L[i] * d[i][0], o[i][1] + L[i] * d[i][1]))
    rot = HAND['rotor_g']
    pts = [(i, m, y) for i, (m, y) in enumerate(HAND['structure_g_y'][digit])] + [(0, rot, 0.)]
    mid = lambda n: (ACT[n]['behind'] - ACT[n]['head']) / 2
    if pip == 'J1506':
        pts += [(0, 26 - rot, L[0]), (1, rot, 0.)]
    else:
        pts.append((0, ACT[pip]['mass'], L[0] - mid(pip)))
    if dip == 'J1506':
        pts += [(1, 26 - rot, L[1]), (2, rot, 0.)]
    else:
        pts.append((2, ACT[dip]['mass'], mid(dip)))
    xy = [(i, m, o[i][0] + y * d[i][0], o[i][1] + y * d[i][1]) for i, m, y in pts]
    caps = [ACT[n]['rated_torque'] * budget for n in ('J1506', pip, dip)]
    best = (1e9, '')
    for j, joint in enumerate(('mcp', 'pip', 'dip')):
        gx = sum(m * (x - o[j][0]) for i, m, x, y in xy if i >= j)
        gy = sum(m * (y - o[j][1]) for i, m, x, y in xy if i >= j)
        grav = hypot(gx, gy) * 1e-6 * G
        lever = abs((o[3][0] - o[j][0]) * d[2][0] + (o[3][1] - o[j][1]) * d[2][1]) * 1e-3
        best = min(best, (max(0., caps[j] - grav) / lever, joint))
    return best


def report():
    names = [n for n in ACT if n != 'J1506']
    out = {'width_mm': {n: dict(zip(('hard', 'covered'), (round(x, 2) for x in widths(n)))) for n in ACT}}
    out['length_margin_mm'] = {n: {p: {d: round(margin(n, d, p), 2) for d in FINGERS}
                                   for p in ('proximal', 'middle', 'tip')}
                               for n in names if not n.startswith('X16')}
    out['thumb_tip_margin_mm'] = {n: round(margin(n, 'thumb', 'tip'), 2)
                                  for n in names if not n.startswith('X16')}
    out['k1406_pair'] = {
        'min_air_between_bodies_mm': {d: round(min(body_gap(d, p, q) for p in range(0, 111, 5)
                                                   for q in range(0, 81, 5)), 2) for d in FINGERS[:3]},
        'max_horn_arm_width_mm': {j: round(2 * arm_half_width(b), 1) for j, b in HAND['bend_max'].items()},
        'horn_flat_pressure_MPa': {'rated': round(horn_pressure(.25)), 'peak': round(horn_pressure(.60))},
        'tip_width_covered_mm': round(ACT['K1406']['width_motor_end'] + 2 * ASSUME['skin_each_side'], 2),
        'tip_body_end_fraction_of_length': {d: round(ACT['K1406']['behind'] / HAND['lengths'][d][2], 2) for d in FINGERS[:3]},
    }
    out['tip_force_N'] = {pl: {po: {d: [round(ceiling(d, pl, po)[0], 2), ceiling(d, pl, po)[1]] for d in FINGERS[:3]}
                               for po in HAND['poses']} for pl in PLANS}
    out['seconds_for_110_deg'] = {n: round(110 / 6 / ACT[n]['rated_rpm'], 2) for n in ACT}
    out['added_mass_g_per_finger'] = {pl: round(sum(ACT[n]['mass'] for n in v) - 52, 1) for pl, v in PLANS.items()}
    return out


def main():
    r = report()
    print('width at the joint, hard / covered')
    for n, w in r['width_mm'].items():
        print(f"  {n:12} {w['hard']:6.2f} {w['covered']:6.2f}")
    print('spare length, index middle ring little (negative = does not fit)')
    for n, places in r['length_margin_mm'].items():
        for p, v in places.items():
            print(f'  {n:12} {p:9}' + ''.join(f'{x:8.2f}' for x in v.values()))
    print('tip force N at rated torque, adverse gravity')
    for pl, poses in r['tip_force_N'].items():
        for po, v in poses.items():
            print(f'  {pl:34}{po:9}' + ''.join(f'{x:7.2f} {j}' for x, j in v.values()))
    for k in ('thumb_tip_margin_mm', 'k1406_pair', 'seconds_for_110_deg', 'added_mass_g_per_finger'):
        print(k, json.dumps(r[k]))
    if '--write' in sys.argv:
        (HERE / 'results.json').write_text(json.dumps(r, indent=1) + '\n')


if __name__ == '__main__':
    main()
