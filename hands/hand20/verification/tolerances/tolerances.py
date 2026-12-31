"""Slim s0.2 tolerance stacks. Worst case only, no fit probabilities (mm, degrees).

    python tolerances.py --hand PATH_TO_HAND20            # numbers, about 1 s
    python tolerances.py --hand PATH_TO_HAND20 --cad      # plus exact solids, minutes

Unknown bearing play and runout are never guessed. Each moving stack reports the
tilt it can still absorb instead. Reads the CAD tree, never writes to it.
"""
import argparse
import ast
import hashlib
import importlib.util
import json
import sys
import time
from math import cos, degrees, hypot, pi, radians, sin
from pathlib import Path

HERE = Path(__file__).resolve().parent
LIMITS = json.loads((HERE / 'limits.json').read_text())
SOURCES = ('slim/profile.py', 'slim/architecture/profile.json', 'slim/architecture/stack.py',
           'slim/links.py', 'slim/fingers.py', 'slim/thumb.py', 'slim/tipshape.py',
           'slim/palm.py', 'slim/drives.py', 'handcad/drives.py')
CASES = ('open', 'held')
LIP_R, LIP_X = 6.95, 9.40        # fixed bezel edge, vendor STEP
RIM_X, REAR_X = 9.45, -9.55
EAR_R, STEP_X = 10.745, 2.65     # furthest ear point, and the child's inner step
SLEEVE_R = 12.0

# Pre-fix v1.0 dimensions retained only for negative / regression controls.
LEGACY_DIMS = {
    'cheek_tap': 2.70, 'cheek_floor': 1.80,
    'finger_slide': .12, 'finger_tongue_z': 1.30,
    'thumb_blade_z': (-2.4, .8), 'thumb_blade_end': 19.8,
    'thumb_screw_l': 5.0, 'thumb_head_seat': 2.60,
    'thumb_slot_side': .15, 'thumb_slot_below': .15, 'thumb_slot_end': 20.0, 'thumb_lead': .0,
    'tab_side': .10, 'seat_hole': 2.20, 'cuff_side': .20, 'guard_recess': .10,
}


def _ast_assigns(path: Path) -> dict:
    """Read top-level literal assignments from a CAD module without importing CadQuery."""
    tree, out = ast.parse(path.read_text()), {}
    for node in tree.body:
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        target = node.targets[0]
        try:
            val = ast.literal_eval(node.value)
        except (ValueError, SyntaxError):
            continue
        if isinstance(target, ast.Name):
            out[target.id] = val
        elif isinstance(target, ast.Tuple) and isinstance(val, tuple) and len(target.elts) == len(val):
            for elt, item in zip(target.elts, val):
                if isinstance(elt, ast.Name):
                    out[elt.id] = item
    return out


def _seat_hole_diameter(palm_path: Path) -> float:
    """Extract the M2 seat hole diameter from slim/palm.py:seat() without importing CadQuery."""
    tree = ast.parse(palm_path.read_text())
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == 'seat':
            for sub in ast.walk(node):
                if (isinstance(sub, ast.Call) and isinstance(sub.func, ast.Attribute)
                        and sub.func.attr == 'axial' and len(sub.args) >= 3):
                    try:
                        return round(2. * float(ast.literal_eval(sub.args[2])), 4)
                    except (ValueError, SyntaxError):
                        pass
    raise ValueError(f'Could not find seat M2 hole radius in {palm_path}')


def read_cad_dims(hand: Path) -> dict:
    """Read the live v1.2/v1.3 links/thumb and v1.1 palm dimensions from the CAD tree."""
    root = Path(hand).resolve()
    links = _ast_assigns(root / 'slim' / 'links.py')
    thumb = _ast_assigns(root / 'slim' / 'thumb.py')
    palm = _ast_assigns(root / 'slim' / 'palm.py')
    return {
        'cheek_tap': float(links['TAP_DEPTH']),
        'cheek_floor': float(links['FLOOR']),
        'finger_slide': float(links['SLIDE']),
        'finger_tongue_z': float(links['TONGUE_Z']),
        'thumb_blade_z': tuple(float(v) for v in thumb['_BLADE_Z']),
        'thumb_blade_end': float(thumb['_BLADE_END']),
        'thumb_screw_l': float(thumb['_SCREW_L']),
        'thumb_head_seat': float(thumb['_HEAD_SEAT']),
        'thumb_slot_side': float(thumb['_SIDE']),
        'thumb_slot_below': float(thumb['_BELOW']),
        'thumb_slot_end': float(thumb['_SLOT_END']),
        'thumb_lead': float(thumb['_LEAD']),
        'tab_side': float(palm['TAB_FIT']),
        'seat_hole': _seat_hole_diameter(root / 'slim' / 'palm.py'),
        'cuff_side': float(palm['CUFF_FIT']),
        'guard_recess': float(palm['GUARD_RECESS']),
    }


DIMS = read_cad_dims(HERE.parents[1])


class Bands(dict):
    """One value per band. `zero` gives the nominal geometry for the self-test."""

    def __init__(self, case, zero=False, **change):
        super().__init__({k: v[case] for k, v in LIMITS['bands'].items()})
        self.case, s = case, LIMITS['screws']
        self.major, self.major2 = s['M1.6']['major'][0], s['M2']['major']
        self.length = {k: s['accept'][k] if case == 'held' and k in s['accept'] else s[k]
                       for k in ('3', '4', '5')}
        if zero:
            self.update({k: 0. for k in self})
            self.length = {k: [float(k)] * 2 for k in self.length}
        self.update(change)


def use(hand):
    sys.dont_write_bytecode = True
    path = str(Path(hand).resolve())
    # Ensure importing from a requested --hand overrides any previously cached slim package.
    if sys.path[:1] != [path]:
        sys.path.insert(0, path)
    for mod in [m for m in sys.modules if m == 'slim' or m.startswith('slim.')]:
        del sys.modules[mod]
    from slim import profile
    return profile


def float_radius(I, b):
    """Furthest a root or seat can sit off its screw pattern, holes alone."""
    hole = I['clearance_diameter'] + b['hole_oversize']
    return (hole - b.major) / 2 + b['hole_position'] + b['motor_pcd']


def cup_shift(hand):
    """Worst shift left by the machined cup, from the coupon's own model."""
    folder = Path(hand).resolve() / 'qualification' / 'slim'
    spec = importlib.util.spec_from_file_location('coupon', folder / 'coupon.py')
    coupon = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(coupon)
    worst = dict(coupon.MASTER, barrel_bore=16.06, collar_bore=14.66)
    return {k: v + .015 for k, v in coupon.play(worst, 15.99, 14.57).items()}


def row(name, nominal, worst, reserve, arm=None, **extra):
    """`arm` is the lever that turns joint tilt into lost gap, mm per radian."""
    out = {'stack': name, 'nominal': round(nominal, 3), 'worst': round(worst, 3) + 0., 'reserve': reserve}
    if arm:
        out['tilt_to_reserve_deg'] = round(degrees((worst - reserve) / arm), 2)
        out['tilt_to_contact_deg'] = round(degrees(worst / arm), 2)
    if worst < -1e-9:
        out['verdict'] = 'closes'
    elif worst < 1e-9:
        out['verdict'] = 'holds' if (reserve == 0. and extra.get('allow_flush')) else 'closes'
    elif worst < reserve - 1e-9:
        out['verdict'] = 'thin'
    else:
        out['verdict'] = 'holds'
    return {**out, **extra}


def moving(I, b, shift):
    """Gaps beside one motor. The root shift comes from holes or from the cup."""
    keep, rows = LIMITS['reserve']['metal'], []
    # Land edge to fixed lip. The two-part gap needs radial AND axial loss to close.
    rad = LIP_R - I['boss_diameter'] / 2
    ax = I['root_x'][0] - LIP_X
    r = max(0., rad - shift - b['land_radius'] - b['bezel_lip_radius'])
    a = ax - b['projection_low']
    # The land passes over the rim face too, once the radial part is gone.
    face = I['root_x'][0] - RIM_X - b['projection_low']
    rows.append(row('root land to fixed bezel', hypot(rad, ax), hypot(r, a) if r else face, keep,
                    I['boss_diameter'] / 2, radial_left=round(r, 3), axial_left=round(a, 3)))
    collar = I['neck_x'][0] - RIM_X
    rows.append(row('collar over fixed rim', collar, collar - b['projection_low'] - b['link_step'] / 2,
                    keep, I['flange_diameter'] / 2))
    front = I['stator_ear_x'][1]
    ear = STEP_X - front - b['link_step'] - b['ear_front']
    rows.append(row('inner step to ear', STEP_X - front, ear, keep, EAR_R))
    seat, thick = I['seat_x'][1] - I['seat_x'][0], front - I['stator_ear_x'][0]
    past = b['ear_protrusion']
    if past is None:
        past = b.length['4'][1] - (seat - b['seat_thickness']) - (thick - b['ear_thickness'])
    rows.append(row('inner step to ear screw tip', STEP_X - front - (4 - seat - thick), ear - past, keep, 10.4,
                    tip_past_ear=round(past, 3),
                    thread_least=round(b.length['4'][0] - seat - b['seat_thickness'], 3)))
    sleeve = 8.5 - I['motor_diameter'] / 2
    rows.append(row('inner sleeve to motor barrel', sleeve, sleeve - shift - b['sleeve_radius'], keep,
                    I['root_x'][0] - STEP_X))
    lug = SLEEVE_R - I['seat_radius']
    bore = (I['bore_diameter'] + .05 - 15.99) / 2
    rows.append(row('printed cheek to seat lug', lug, lug - shift - bore - b['print'] / 2,
                    LIMITS['reserve']['print'], I['root_x'][0] + 1.75))
    return rows


def screws(I, b, dims=None):
    L, f, D = b.length, b['root_floor'], (DIMS if dims is None else dims)
    floor = I['root_x'][1] - I['root_x'][0] - I['counterbore'][1]
    deep, shallow = L['3'][1] - floor + f, L['3'][0] - floor - f
    p = min(b['print'], .2)      # a floor printed on layers, height error only
    pocket = D['finger_tongue_z'] + D['finger_slide']
    cheek_nom_eng = 4.0 - D['cheek_floor']
    cheek_max_eng = L['4'][1] - D['cheek_floor'] + p
    blade_z0, blade_z1 = D['thumb_blade_z']
    blade_t = blade_z1 - blade_z0
    thumb_roof = D['thumb_head_seat'] - blade_z1
    thumb_floor_dist = D['thumb_head_seat'] - (blade_z0 - D['thumb_slot_below'])
    thumb_btn_dist = D['thumb_head_seat'] - (blade_z0 - .25)
    thumb_eng_lo = L['5'][0] - thumb_roof - p
    thumb_eng_hi = min(blade_t, L['5'][1] - thumb_roof + p)
    return [
        row('rotor screw to 2.2 depth limit', 2.2 - (3 - floor), 2.2 - deep, 0.,
            engaged=[round(shallow, 3), round(deep, 3)]),
        row('cheek screw to end of tap', D['cheek_tap'] - cheek_nom_eng,
            D['cheek_tap'] - cheek_max_eng, .35,
            engaged_max=round(cheek_max_eng, 3), tap_1p5_chamfer=0.525),
        row('finger tip screw to pocket floor', 2 * pocket + 1.48 - 4.,
            2 * pocket + 1.48 - L['4'][1] - p, 0.),
        row('thumb tip screw to slot floor', thumb_floor_dist - D['thumb_screw_l'],
            thumb_floor_dist - L['5'][1] - p, 0.,
            engaged_in_blade=[round(thumb_eng_lo, 3), round(thumb_eng_hi, 3)]),
        row('thumb tip screw to pad button (soft)', thumb_btn_dist - D['thumb_screw_l'],
            thumb_btn_dist - L['5'][1] - p, 0., contact_class='soft'),
    ]


def fits(I, b, dims=None):
    """Printed or hole fits. Below zero means it may not go together."""
    p, keep, D = b['print'], LIMITS['reserve']['print'], (DIMS if dims is None else dims)
    metal, (lo2, hi2) = b['seat_thickness'], b.major2

    def slot(name, gap):
        return row(name, gap, gap - p - metal, keep, loosest=round(gap + p + metal, 3))
    return [
        slot('palm slot around seat tab, total', 2 * D['tab_side']),
        slot('finger tip pocket on tongue, total', 2 * D['finger_slide']),
        slot('thumb core slot on 3.2 blade, below', D['thumb_slot_below']),
        slot('thumb core slot on 9.4 blade, sides total', 2 * D['thumb_slot_side']),
        slot('thumb core slot to blade end, axial', D['thumb_slot_end'] - D['thumb_blade_end']),
        row('cuff tongue in wrist, per side', D['cuff_side'], D['cuff_side'] - p, keep),
        row('seat M2 holes to printed inserts', (D['seat_hole'] - 2.) / 2,
            (D['seat_hole'] - hi2) / 2 - b['hole_position'] - b['insert_position'], 0.),
        row('guard M2 countersink head flushness', D['guard_recess'],
            D['guard_recess'] - b['insert_position'], 0., allow_flush=True),
        row('wrist stand holes on M3', .30, (3.6 - min(p, .2) - 2.98) / 2 - b['insert_position'], 0.),
    ]


def friction(I):
    """Can clamping alone hold the zero? Hand screen, K 0.2 and friction 0.15 assumed."""
    out = {}
    for torque in (.10, .07, .05):
        load = torque / (.2 * .0016)
        out[f'{torque:.2f} N.m per screw'] = {
            k: round(n * load * .15 * I[p] / 2000, 2)
            for k, n, p in (('root', 5, 'output_pcd'), ('seat', 4, 'stator_pcd'))}
    return {**out, 'motor peak': .9,
            'units': 'N.m; 0.10 is plain SNZCXS-M1.6 max, 0.05 is nylon-patch -ALK max (unsuitable for rotors)'}


def wrist(profile):
    """Turn left by the four M3 holes of the bench stand, and its reach at a fingertip."""
    turn = (3.6 - 2.874) / 2 / hypot(18, 8)
    reach = float(profile.tips()['middle'][1]) + 25
    return {'turn_deg': round(degrees(turn), 2), 'middle_tip_mm': round(turn * reach, 1)}


def walls(I, b):
    r, hole = I['output_pcd'] / 2, I['clearance_diameter'] / 2
    loss = b['hole_position'] + b['land_radius']
    return [
        row('land outside rotor hole', I['boss_diameter'] / 2 - r - hole,
            I['boss_diameter'] / 2 - r - hole - loss - b['hole_oversize'] / 2, .40),
        row('collar outside screw recess', (I['flange_diameter'] - I['counterbore'][0]) / 2 - r,
            (I['flange_diameter'] - I['counterbore'][0]) / 2 - r - loss - b['hole_oversize'] / 2, .60),
        row('wire zone left after joint and 0.80 wire', .40, .40 - b['ear_front'] - b['ear_thickness'], .20),
    ]


def clocking(I, b):
    """Turn that the screw holes allow before the joint zero is calibrated."""
    f = (I['clearance_diameter'] + b['hole_oversize'] - b.major) / 2
    if b.case == 'held':
        f += b['hole_position']
    ear, rotor = (degrees(f / (I[k] / 2)) for k in ('stator_pcd', 'output_pcd'))
    return {'seat_deg': round(ear, 2), 'root_deg': round(rotor, 2), 'joint_deg': round(ear + rotor, 2)}


def sideways(profile, digit, q, b, tilt=0.):
    """Worst sideways travel of MCP, PIP, DIP and tip centres. Any tilt direction counts."""
    import numpy as np
    pts = profile._side_view(digit, q)
    zero = b['spread_zero_deg']
    if zero is None:
        zero = clocking(profile.CONFIG['interface'], b)['joint_deg']
    out = []
    for i, p in enumerate(pts):
        d = {'palm place': b['palm_lateral'], 'palm roll': radians(b['palm_roll_deg']) * abs(p[1]),
             'spread zero': radians(zero) * abs(p[0]),
             'link steps': b['axis_step'] * min(i, 2),
             'link parallelism': radians(b['axis_parallel_deg'])
             * sum(np.linalg.norm(p - c) for c in [(0., 0.), *pts[:min(i, 3)]]),
             'bearing tilt': radians(tilt) * sum(np.linalg.norm(p - c) for c in [(0., 0.), *pts[:min(i, 3)]])}
        out.append(d)
    return out


def neighbours(profile, pose, b, tilt=0.):
    """Nominal guaranteed gap, and the gap with both fingers leaning together."""
    import numpy as np
    q = profile.pose(pose)
    nominal, outlines, parts = profile.finger_gaps(q), {}, {}
    t = np.radians(np.arange(-60., 60.1, .5))
    fan = np.column_stack((np.cos(t), -np.sin(t)))
    for f in profile.FINGERS:
        parts[f] = sideways(profile, f, q, b, tilt)
        # _outline rows: hinges, seats, last root, tip, spread barrel. Four corners each.
        at = [2, 2, 2, 3, 0]
        far = max(range(3), key=lambda i: sum(parts[f][i].values()))
        at[0] = at[1] = far
        s = np.repeat([sum(parts[f][i].values()) for i in at], 4)
        s[16:] = b['palm_lateral']
        x = profile.frames(q)[f'{f}_spread'][:2, 0]
        outlines[f] = profile._outline(f, q), s[:, None] * x
    out = {}
    for (a, c), g in nominal.items():
        (A, da), (C, dc) = outlines[a], outlines[c]
        A, C = A + da, C - dc
        w = float(((C @ fan.T).min(0) - (A @ fan.T).max(0)).max())
        out[f'{a}-{c}'] = {'nominal': round(g, 3), 'worst': round(w, 3)}
    lead = {k: round(float(v), 3) for k, v in sorted(parts['middle'][3].items(), key=lambda kv: -kv[1]) if v}
    return out, lead


def curl(profile, b):
    """Lost clearance between a curled finger and its own spread motor."""
    zero = b['bend_zero_deg']
    if zero is None:
        zero = clocking(profile.CONFIG['interface'], b)['joint_deg']
    out = {}
    for f in profile.FINGERS:
        q = profile.feasible_pose({f'{f}_mcp': 95, f'{f}_pip': 110, f'{f}_dip': 80})
        g = profile.curl_gaps(q)[f]
        worst = min(profile.curl_gaps({**q, **{f'{f}_{s}': q[f'{f}_{s}'] + k * zero
                                               for s, k in zip(('mcp', 'pip', 'dip'), (i, j, m))}})[f]
                    for i in (-1, 1) for j in (-1, 1) for m in (-1, 1))
        out[f] = {'nominal': round(g, 3), 'worst': round(worst, 3), 'zero_error_deg': round(zero, 2)}
    return out


def thumb_wander(profile, b, pose='fist'):
    """Worst thumb tip travel in any direction, zero and parallelism errors at all four axes."""
    import numpy as np
    zero = b['bend_zero_deg']
    if zero is None:
        zero = clocking(profile.CONFIG['interface'], b)['joint_deg']
    rows = profile.landmarks(pose)['thumb']
    levers = np.linalg.norm(rows[:-1] - rows[-1], axis=1)
    turn = radians(zero) + radians(b['axis_parallel_deg'])
    return {'pose': pose, 'tip_mm': round(float(levers.sum()) * turn, 2),
            'mm_per_deg': round(float(levers.sum()) * radians(1.), 2)}


def pinch_play(profile, b):
    """Angular play and tip-to-tip positional uncertainty at every pinch pose."""
    import numpy as np
    I = profile.CONFIG['interface']
    clk = clocking(I, b)['joint_deg']
    bend_zero = clk if b['bend_zero_deg'] is None else b['bend_zero_deg']
    spread_zero = clk if b['spread_zero_deg'] is None else b['spread_zero_deg']
    par = b['axis_parallel_deg']
    out = {}
    for name in ('pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little'):
        if name not in profile.CONFIG['poses']:
            continue
        finger = name.split('_')[1]
        lm = profile.landmarks(name)
        t_rows, f_rows = lm['thumb'], lm[finger]
        t_levers = np.linalg.norm(t_rows[:-1] - t_rows[-1], axis=1)
        f_levers = np.linalg.norm(f_rows[:-1] - f_rows[-1], axis=1)
        t_mm = float(t_levers.sum()) * radians(bend_zero + par)
        f_mm = (float(f_levers[0]) * radians(spread_zero + par)
                + float(f_levers[1:].sum()) * radians(bend_zero + par))
        t_deg = float(t_levers.sum()) * radians(1.)
        f_deg = float(f_levers.sum()) * radians(1.)
        out[name] = {
            'nominal_skin_tip_dist_mm': round(float(np.linalg.norm(t_rows[-1] - f_rows[-1])), 2),
            'thumb_wander_mm': round(t_mm, 2),
            'finger_wander_mm': round(f_mm, 2),
            'combined_wander_mm': round(t_mm + f_mm, 2),
            'thumb_mm_per_deg': round(t_deg, 2),
            'finger_mm_per_deg': round(f_deg, 2),
            'combined_mm_per_deg': round(t_deg + f_deg, 2),
        }
    return out


def study(profile, hand):
    I, cup, dims, out = profile.CONFIG['interface'], cup_shift(hand), read_cad_dims(hand), {}
    for case in CASES:
        b = Bands(case)
        free = float_radius(I, b)
        poses = {n: neighbours(profile, n, b)[0] for n in profile.CONFIG['poses']}
        pers_pair, pers_vals = min(poses['personal'].items(), key=lambda kv: kv[1]['worst'])
        out[case] = {
            'root_shift': {'holes only': round(free, 3), **{f'cup {k}': round(v, 3) for k, v in cup.items()}},
            'moving, holes only': moving(I, b, free),
            'moving, cup, root held back': moving(I, b, min(free, cup['-Y'])),
            'screws': screws(I, b, dims), 'fits': fits(I, b, dims),
            'walls': walls(I, b), 'clocking': clocking(I, b),
            'neighbours': poses,
            'worst_personal_neighbour': {'pair': pers_pair, **pers_vals},
            'middle tip contributors': neighbours(profile, 'personal', b)[1],
            'neighbour loss per degree of bearing tilt at every joint': {
                k: round(v['worst'] - neighbours(profile, 'personal', b, 1.)[0][k]['worst'], 2)
                for k, v in poses['personal'].items()},
            'curl': curl(profile, b), 'thumb tip': thumb_wander(profile, b),
            'pinch_play': pinch_play(profile, b)}
    out['friction'], out['wrist stand'] = friction(I), wrist(profile)
    return out


# ---- exact solids ----------------------------------------------------------

def cad(profile, hand, seconds):
    """Nominal, long-screw and displaced gaps for every real root, one kernel thread."""
    from OCP.BOPAlgo import BOPAlgo_Options
    from OCP.OSD import OSD_ThreadPool
    BOPAlgo_Options.SetParallelMode_s(False)
    OSD_ThreadPool.DefaultPool_s(1).Init(1)
    import cadquery as cq
    import numpy as np
    from handcad.core import place
    from slim import drives, fingers, palm, thumb
    from slim.architecture import stack
    start, I, ax = time.time(), profile.CONFIG['interface'], stack.axial
    stator = drives.local_shapes()['stator']
    lugs = stator.intersect(ax(-1., 3., 14.).cut(ax(-2., 4., 8.02)))

    def ear_screws(length):
        s = stack._screw(length, stack.SEAT_BACK, False)
        return cq.Compound.makeCompound([s.translate((0, y, z)) for y, z in stack.EAR_YZ])
    zones = {'bezel': stator.intersect(ax(9.2, 9.6, 9.)), 'barrel': stator.intersect(ax(2.3, 9.2, 9.)),
             'ears': lugs, 'screw 4.00': ear_screws(4.), 'screw 4.24': ear_screws(4.24)}
    parts = [p for p in (*fingers.build(), *thumb.build()) if p.process in ('machine', 'print', 'cast')]
    rows, held = {}, Bands('held')
    push = {'bezel': (held['projection_low'], float_radius(I, held)), 'barrel': (0., float_radius(I, held)),
            'ears': (held['link_step'] + held['ear_front'], 0.),
            'screw 4.00': (held['link_step'] + held['ear_front'] + .05, 0.)}
    for j in profile.joints():
        inv, own = np.linalg.inv(profile.drive_frame(j.name)), {}
        turn = 1. if j.name == 'thumb_opposition' else -1.
        for p in parts:
            if p.link == j.name:
                own[p.name] = place(p.shape, inv)
        body = cq.Compound.makeCompound(list(own.values()))
        best = {}
        for a in np.linspace(*j.limits, 9):
            m = body.rotate((0, 0, 0), (1, 0, 0), float(a) * turn)
            for z, o in zones.items():
                d = m.distance(o)
                if z not in best or d < best[z][0] - 1e-6:
                    best[z] = d, float(a)
        r = {z: {'gap': round(d, 4), 'at_deg': round(a, 1)} for z, (d, a) in best.items()}
        # The held limits again as a real displacement, eight directions round the axis.
        for z, (axial, radial) in push.items():
            m, low = body.rotate((0, 0, 0), (1, 0, 0), best[z][1] * turn), 9.
            for i in range(8 if radial else 1):
                u = i * pi / 4
                low = min(low, m.translate((-axial, radial * cos(u), radial * sin(u))).distance(zones[z]))
            r[z]['displaced'] = round(low, 4)
        rows[j.name] = r
        print(f'  {j.name:18s} ' + '  '.join(f"{z} {v['gap']:.3f}" for z, v in r.items()), flush=True)
        if time.time() - start > seconds:
            raise TimeoutError(f'CAD check passed {seconds} s after {len(rows)} joints')

    # Real-solid checks for the v1.2/v1.3 thumb tip (CBSST2-5 & internal slot) and v1.1 palm.
    t_inv = np.linalg.inv(profile.drive_frame('thumb_ip'))
    t_parts = {p.name: place(p.shape, t_inv) for p in thumb.terminal()}
    bx0, bx1 = thumb._BLADE_X
    bz0, bz1 = thumb._BLADE_Z
    # Restrict floor/end sub-solids to the interior of the blade footprint so clamped roof/side walls don't mask them.
    core_floor = t_parts['thumb_ip_tip'].intersect(cq.Solid.makeBox(bx1 - bx0, 12., 10., (bx0, 13.5, bz0 - 10.)))
    core_end = t_parts['thumb_ip_tip'].intersect(cq.Solid.makeBox(bx1 - bx0, 10., bz1 - bz0 - .2, (bx0, thumb._BLADE_END + .01, bz0 + .1)))
    core_below = t_parts['thumb_ip_tip'].intersect(cq.Solid.makeBox(30., 30., 10., (-15., 0., bz0 - 10.)))
    scr_nom = cq.Compound.makeCompound([t_parts['thumb_ip_tip_screw_1'], t_parts['thumb_ip_tip_screw_2']])
    scr_510 = scr_nom.translate((0., 0., -.10))
    thumb_solid = {
        'blade_to_slot_floor_mm': round(t_parts['thumb_ip_blade'].distance(core_floor), 4),
        'blade_to_slot_end_mm': round(t_parts['thumb_ip_blade'].distance(core_end), 4),
        'screw_500_to_plastic_below_mm': round(scr_nom.distance(core_below), 4),
        'screw_510_to_plastic_below_mm': round(scr_510.distance(core_below), 4),
        'screw_500_to_pad_button_mm': round(scr_nom.distance(t_parts['thumb_ip_pad']), 4),
        'screw_510_to_pad_button_mm': round(scr_510.distance(t_parts['thumb_ip_pad']), 4),
    }
    p_parts = {p.name: p.shape for p in palm.build()}
    stators = [p.shape for p in drives.build() if p.name.endswith('_stator')]
    palm_solid = {
        'frame_to_motors_mm': round(min(p_parts['palm_frame'].distance(s) for s in stators), 4),
        'guard_to_motors_mm': round(min(p_parts['palm_guard'].distance(s) for s in stators), 4),
        'tab_fit_mm': float(palm.TAB_FIT),
        'cuff_fit_mm': float(palm.CUFF_FIT),
    }
    print(f'  thumb_tip solids: {thumb_solid}', flush=True)
    print(f'  palm solids:      {palm_solid}', flush=True)
    return rows, {'thumb_tip': thumb_solid, 'palm': palm_solid}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--hand', type=Path, default=HERE.parents[1], help='hand20 folder to read')
    p.add_argument('--profile', type=Path, default=None, help='optional profile.json overlay (read-only)')
    p.add_argument('--cad', action='store_true', help='also measure and displace the exact solids')
    p.add_argument('--seconds', type=float, default=900., help='CAD time limit')
    p.add_argument('--out', type=Path, default=HERE / 'results.json')
    a = p.parse_args()
    profile = use(a.hand)
    if a.profile is not None:
        ov = json.loads(Path(a.profile).read_text())
        profile.CONFIG['poses'].update(ov['poses'])
        profile.POSES.update({
            name: dict(zip(profile.JOINTS, (float(v) for d in profile.DIGITS for v in row[d]), strict=True))
            for name, row in ov['poses'].items()
        })
    data = {'contract': profile.CONFIG['schema'], 'physical_test': False,
            'sha256': {s: hashlib.sha256((a.hand / s).read_bytes()).hexdigest() for s in SOURCES},
            'cad_dims': read_cad_dims(a.hand),
            'cases': study(profile, a.hand)}
    for case in CASES:
        r = data['cases'][case]
        print(f'\n{case.upper()}')
        for group in ('moving, holes only', 'moving, cup, root held back', 'screws', 'fits', 'walls'):
            print(f' {group}')
            for x in r[group]:
                tilt = f"  tilt left {x['tilt_to_reserve_deg']:.2f}" if 'tilt_to_reserve_deg' in x else ''
                print(f"  {x['stack']:42s} {x['nominal']:7.3f} -> {x['worst']:7.3f}  {x['verdict']}{tilt}")
        print(' thumb tip', r['thumb tip'], ' clocking', r['clocking'], '\n curl', r['curl'], '\n lead', r['middle tip contributors'])
        print(' pinch play', r['pinch_play'])
        for n, g in r['neighbours'].items():
            print(f"  {n:13s} " + '  '.join(f"{k} {v['nominal']:.2f}->{v['worst']:.2f}" for k, v in g.items()))
        print(' per degree', r['neighbour loss per degree of bearing tilt at every joint'])
    print(data['cases']['friction'], data['cases']['wrist stand'])
    if a.cad:
        data['cad'], data['cad_features'] = cad(profile, a.hand, a.seconds)
    elif a.out.exists():
        old = json.loads(a.out.read_text())
        if 'cad' in old and old['sha256'] == data['sha256']:
            data['cad'] = old['cad']      # same sources, same solids
            if 'cad_features' in old:
                data['cad_features'] = old['cad_features']
    a.out.write_text(json.dumps(data, indent=1) + '\n')


if __name__ == '__main__':
    main()
