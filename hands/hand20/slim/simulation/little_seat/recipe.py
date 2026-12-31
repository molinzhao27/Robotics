"""R120 L8 little-finger press study with the complete approach from rest. Drives no hardware.

    python -m slim.simulation.little_seat.recipe --working <export> --plate <export> --out <new folder>

It takes no pose, speed or squeeze. The one motion it knows is `recipe.json`, and it refuses if that file, the hands,
the pads, the wires or the poses it was made from are not the ones recorded there. It uses the native approach
on both hands. That approval does not extend to the press, release or timed simulation.

Exit 0 means every check passed for the gentle nominal press. Anything else, a missing number included, is a refusal.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
from unittest import mock

import numpy as np

from slim import profile as P
from slim.simulation.little_seat import check as C

FILE = Path(__file__).with_name('recipe.json')
FILE_SHA = '38c75ed66f0a20fc85b0cb0a3511fb26edf412caa2242b3214f1500007b937eb'
APPROACH = ('rest', 'transit', 'pregrasp', 'near', 'seat')
WAY = (*APPROACH, 'loaded', 'open')
# name, where it goes, seconds, may the two pads touch
# Keep the existing four-second approach and return budgets. The simulation
# profile has no timing or contact authorization from the production path.
STEPS = (('start', 'rest', .5, False), ('to_open', 'transit', 1., False), ('approach', 'pregrasp', 2.4, False),
         ('near', 'near', .4, False), ('seat', 'seat', .2, False), ('settle', 'seat', .3, True),
         ('press', 'loaded', .5, True), ('hold', 'loaded', .7, True), ('open', 'open', .5, True), ('stay_open', 'open', .4, False),
         ('back_near', 'near', .2, False), ('back', 'pregrasp', .4, False), ('back_open', 'transit', 2.4, False),
         ('return', 'rest', 1., False), ('end', 'rest', .5, False))
CYCLES = 3


class Refused(ValueError):
    """The recipe does not apply to what it was given."""


def digest(x) -> str:
    return hashlib.sha256(json.dumps(x, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def load() -> dict:
    raw = FILE.read_bytes()
    if hashlib.sha256(raw).hexdigest() != FILE_SHA:
        raise Refused('recipe.json is not the recorded one')
    return json.loads(raw)


def identify(r: dict, working: Path, plate: Path) -> dict:
    """Read every file and pose again and compare it with the recipe. Raises on the first set of differences."""
    from slim.architecture import motion_guard as G, motion_sources
    from tools.working_hand import core as parent, motion as native
    want, got, wrong = r['identity'], {}, []
    for hand, root in (('working', working), ('plate', plate)):
        raw = (root / 'manifest.json').read_bytes()
        part = {p['name']: p for p in json.loads(raw)['parts']}
        got[f'{hand}_manifest_sha256'] = hashlib.sha256(raw).hexdigest()
        got[f'{hand}_parts_sha256'] = {n: hashlib.sha256((root / part[n]['stl']).read_bytes()).hexdigest() if n in part else None
                                       for n in want[f'{hand}_parts_sha256']}
    c = C.candidate()
    got |= dict(skeleton_sha256=G.profile_sha(), candidate_sha256=digest(c), wire_stamp=parent._wire_stamp(),
                candidate_file_sha256=hashlib.sha256((C.HERE / 'candidate.json').read_bytes()).hexdigest(),
                schedule_sha256=digest(STEPS),
                production_pinch_little_sha256=digest(P.pose('pinch_little')), waypoints_sha256=digest(r['waypoints_deg']))
    for key, rel in (('waypoint_table_sha256', 'slim/reach/results/waypoints.json'),
                     ('contact_table_sha256', 'slim/reach/results/contacts.json'),
                     ('wire_bank_sha256', 'slim/wiring/shapes.npz'),
                     ('guard_sha256', 'slim/architecture/motion_guard.py'),
                     ('planner_sha256', 'tools/working_grip/pinch_tap.py')):
        got[key] = hashlib.sha256((motion_sources.PROJECT / rel).read_bytes()).hexdigest()
    for hand, reader in (('working', native), ('plate', G)):
        entry = reader.staged_move('rest', 'contact_little')
        got[f'{hand}_path_sha256'] = G._waypoint_sha(entry)
        got[f'{hand}_method_sha256'] = entry['guard']['method_sha256']
        if (entry['guard']['meets'] != [None, 'little'] or
                [w['q_deg'] for w in entry['waypoints']] != [[r['waypoints_deg'][k][j] for j in P.JOINTS]
                                                            for k in APPROACH]):
            wrong.append(f'{hand} outside the ordered little approach')
    wrong += [k for k in want if got.get(k) != want[k]] + [k for k in got if k not in want]
    if 'candidate_sha256' in wrong or 'candidate_file_sha256' in wrong:
        raise Refused(f"not what the recipe was made for: {', '.join(wrong)}")
    q = C.poses(c)
    if (c['approach'] != list(APPROACH) or c['retreat'] != list(reversed(APPROACH))
            or q['seat'] != P.pose('pinch_little') or c['sources']['wire_stamp'] != got['wire_stamp']
            or r['order'] != [key for i, (_, key, _, _) in enumerate(STEPS) if not i or STEPS[i-1][1] != key]):
        wrong.append('candidate sequence')
    for name in APPROACH:
        if r['waypoints_deg'].get(name) != q[name]:
            wrong.append(f'waypoint {name}')
    if wrong:
        raise Refused(f"not what the recipe was made for: {', '.join(wrong)}")
    return got


def plan(b: C.Bench, seat: dict, squeeze: float) -> dict:
    """Closing and opening commands, worked out again from the pad meshes."""
    with mock.patch.dict(P.POSES, pinch_little=seat), mock.patch.object(b.T, 'OVER_TRAVEL_MM', squeeze):
        p = b.T._compute_closure_plan(b.rig, 'pinch_little', 'little_dip', b.bvh[C.CUP], b.bvh[C.PAD])
    return dict(loaded=p['q_tap_deg'], open=p['q_open_deg'])


def run(b: C.Bench, way: dict, cycles=CYCLES, shift=None) -> dict:
    """The whole motion, `cycles` times without a reset, on the full collision model of the working hand."""
    import mujoco as mj
    m, names = b.model, [j.name for j in b.rig.joints]
    shift, T = shift or {}, b.T
    rad = {k: np.deg2rad([way[k][n] + shift.get(n, 0) for n in names]) for k in WAY}
    d, dt, f = mj.MjData(m), m.opt.timestep, np.zeros(6)
    d.qpos[:] = d.ctrl[:] = rad['rest']
    mj.mj_forward(m, d)
    keys = ('t', 'cycle', 'step', 'normal', 'force', 'torque')
    out, q, hits, touch = {k: [] for k in keys}, [], {}, []
    n = 0
    for cycle in range(cycles):
        at = rad['rest']
        for si, (_, goal, seconds, _) in enumerate(STEPS):
            steps = round(seconds / dt)
            for i in range(steps):
                d.ctrl[:] = at + T._min_jerk((i + 1) / steps) * (rad[goal] - at)
                mj.mj_step(m, d)
                normal, total, near = 0., np.zeros(3), []
                for k, c in enumerate(d.contact):
                    a, e = (b.geoms.get(m.geom(int(g)).name, f'unknown shape {int(g)}') for g in (c.geom1, c.geom2))
                    mj.mj_contactForce(m, d, k, f)
                    if {a, e} != {C.CUP, C.PAD}:                                     # counted even at zero force
                        key = ' / '.join(sorted((a, e)))
                        hits[key] = max(hits.get(key, 0.), float(f[0]))
                        continue
                    w = c.frame.reshape(3, 3).T @ f[:3] * (1 if e == C.CUP else -1)
                    B = [d.body(x) for x in ('little_dip', 'thumb_ip')]
                    normal, total = normal + f[0], total + w
                    near.append((f[0], *((x.xmat.reshape(3, 3).T @ (c.pos - x.xpos) * 1e3) for x in B), B[0].xmat.reshape(3, 3).T @ w))
                n += 1
                for k, v in zip(keys, (n * dt, cycle, si, normal, np.linalg.norm(total), abs(d.actuator_force).max())):
                    out[k].append(v)
                q.append(np.rad2deg(d.qpos))
                touch.append(near)
            at = rad[goal]
    return dict({k: np.array(v) for k, v in out.items()}, q=np.array(q), hits=hits, touch=touch, names=names, planned=cycles)


def summary(b: C.Bench, r: dict) -> dict:
    """Numbers per cycle, read from the achieved motion."""
    name, rows = np.array([s[0] for s in STEPS])[r['step']], []
    lim = np.array([j.limits for j in b.rig.joints], float)
    at = lambda i: dict(zip(r['names'], map(float, r['q'][i])))
    gap = lambda i: float(b.T._pad_gap_exact(b.rig, at(i), 'little_dip', b.bvh[C.CUP], b.bvh[C.PAD]))
    free = np.isin(name, [s[0] for s in STEPS if not s[3]])
    for c in range(r['planned']):
        here = r['cycle'] == c
        hold = np.flatnonzero(here & (name == 'hold'))[-400:]
        away, end = np.flatnonzero(here & (name == 'stay_open')), np.flatnonzero(here & (name == 'end'))
        if not (len(hold) and len(away) and len(end)):
            continue
        where = C.loaded([(1.2, r['touch'][i]) for i in hold])
        rows.append(dict(cycle=c + 1, steady_N=float(r['normal'][hold].mean()), least_hold_N=float(r['normal'][hold].min()),
                         peak_normal_N=float(r['normal'][here].max()), peak_total_N=float(r['force'][here].max()),
                         little_mm=where and where['little_mm'], thumb_mm=where and where['thumb_mm'],
                         force_on_little_N=where and where['force_on_little_N'],
                         from_skirt_edge_mm=where and round(where['little_mm'][1] - b.edge, 2), stray_pad_N=float(r['normal'][here & free].max()),
                         stray_pad_touches=int(sum(bool(r['touch'][i]) for i in np.flatnonzero(here & free))),
                         open_gap_mm=min(gap(away[0]), gap(away[-1])), end_q=r['q'][end[-1]].tolist()))
    return dict(cycles=rows, planned=r['planned'], other_contacts=r['hits'], peak_torque_Nm=float(r['torque'].max()),
                past_limit_deg=float(max((lim[:, 0] - r['q']).max(), (r['q'] - lim[:, 1]).max(), 0)),
                thumb_cmc_deg=float(r['q'][:, r['names'].index('thumb_cmc')].max()))


def judge(s: dict, L: dict, squeeze: float) -> list[str]:
    """Every reason not to accept. Written so that a missing or odd number is a reason too."""
    why, need = [], lambda ok, text: None if ok is True or ok is np.True_ else why.append(text)
    try:
        need(squeeze <= L['squeeze_mm'], f"squeeze {squeeze} mm is past the {L['squeeze_mm']} mm limit")
        need(len(s['cycles']) == s['planned'] >= L['cycles'], 'not every cycle finished')
        for c in s['cycles']:
            n = f"cycle {c['cycle']}: "
            need(max(c['peak_normal_N'], c['peak_total_N']) <= L['force_N'] and np.isfinite(c['peak_total_N']),
                 f"{n}{max(c['peak_normal_N'], c['peak_total_N']):.2f} N on the little pad, limit {L['force_N']}")
            need(c['least_hold_N'] >= L['least_hold_N'], n + 'the pads did not stay pressed')
            need(c['little_mm'] is not None and c['from_skirt_edge_mm'] >= L['from_skirt_edge_mm'], n + 'pressed too near the pad edge')
            need(c['stray_pad_touches'] == 0 and c['stray_pad_N'] == 0, n + 'the pads touched outside the press')
            need(c['open_gap_mm'] >= L['open_gap_mm'], f"{n}pads only {c['open_gap_mm']:.2f} mm apart after opening")
        first = s['cycles'][0]
        for c in s['cycles'][1:]:
            need(abs(c['steady_N'] - first['steady_N']) <= L['repeat_N'], f"cycle {c['cycle']}: press not repeated")
            need(np.abs(np.subtract(c['little_mm'], first['little_mm'])).max() <= L['repeat_mm'], f"cycle {c['cycle']}: contact moved")
            need(np.abs(np.subtract(c['end_q'], first['end_q'])).max() <= L['repeat_deg'], f"cycle {c['cycle']}: did not come back to rest")
        need(s['other_contacts'] == {}, f"other contact: {', '.join(s['other_contacts'])}")
        need(s['peak_torque_Nm'] <= L['torque_Nm'], 'too much motor torque')
        need(s['past_limit_deg'] <= L['past_limit_deg'], 'a joint passed its limit')
        need(s['thumb_cmc_deg'] <= L['thumb_cmc_deg'], 'thumb base past its reserve')
    except (KeyError, IndexError, TypeError, ValueError) as e:
        why.append(f'incomplete result: {type(e).__name__} {e}')
    return why


def line(r: dict, tol: float) -> tuple[np.ndarray, float]:
    """The fewest steps of the first cycle whose straight joints-in-step legs stay within `tol` degrees of every step."""
    q = r['q'][r['cycle'] == 0]
    keep, todo, worst = {0, len(q) - 1}, [(0, len(q) - 1)], 0.
    while todo:
        a, b = todo.pop()
        if b - a < 2:
            continue
        # distance to the leg itself: timing along it does not matter to clearance
        v = q[b] - q[a]
        t = np.clip((q[a:b + 1] - q[a]) @ v / max(v @ v, 1e-12), 0, 1)
        off = abs(q[a:b + 1] - q[a] - t[:, None] * v).max(1)
        k = int(off.argmax())
        if off[k] > tol and 0 < k < b - a:
            keep.add(a + k)
            todo += [(a, a + k), (a + k, b)]
        else:
            worst = max(worst, float(off.max()))
    return np.array(sorted(keep)), worst


def clear(working: Path, plate: Path, way: dict, achieved: np.ndarray, idle_mm: float, squeeze: float) -> dict:
    """Commanded and achieved motion on both hands, wires in their moving shape.

    The press command aims `squeeze` past first touch. The hand only gets there as far as the soft pads give, which the
    tap model does not know. `clear_to_give_mm` is how much both pads together may give before anything else is too close.
    """
    out, row = {}, lambda k: np.array([way[k][j] for j in P.JOINTS])
    give = np.arange(0, squeeze + .01, .1)
    press = np.array([row('seat'), *(row('seat') + (x + idle_mm) / (squeeze + idle_mm) * (row('loaded') - row('seat')) for x in give)])
    for hand, g in C.hands(working, plate):
        legs = dict(approach=g.check([way[k] for k in APPROACH], goal_meets='little'),
                    retreat=g.check([way['open'], *(way[k] for k in reversed(APPROACH[:-1]))], start_meets='little'))
        p = C.frames(g, press)
        first = min((x['leg'] for x in p['wrong']), default=len(give))
        out[hand] = dict(accepted={k: v.accepted for k, v in legs.items()}, reasons=[x for v in legs.values() for x in v.reasons],
                         opening=C.frames(g, np.array([row('seat'), row('open')])), achieved=C.frames(g, achieved),
                         clear_to_give_mm=round(float(give[first - 1]), 2) if first else None, then=p['wrong'][:1])
    return out


def clear_reasons(c: dict, L: dict) -> list[str]:
    why = [] if set(c) == {'working', 'plate'} else ['both hands were not checked']
    for hand, r in c.items():
        why += [f'{hand}: {k} not clear' for k in ('approach', 'retreat') if r['accepted'].get(k) is not True]
        why += [f'{hand}: {k} motion not clear' for k in ('opening', 'achieved') if r[k]['wrong'] or r[k]['frames'] < 2 or r[k]['left_out'] != 1]
        if r['clear_to_give_mm'] is None or not r['clear_to_give_mm'] >= L['pad_give_mm']:
            why.append(f"{hand}: other parts come too close before the pads give {L['pad_give_mm']} mm")
    return why


def controls(b: C.Bench, way: dict, L: dict) -> dict:
    """Runs that must be refused, each for its own reason."""
    side = {j.name: j.limits for j in P.joints()}['ring_spread'][1]                  # as far toward the little finger as it goes
    bad = dict(squeeze_3p0mm=(way | dict(loaded=plan(b, way['seat'], 3.)['loaded']), 3., 'past the'),
               force_alone_3p0mm=(way | dict(loaded=plan(b, way['seat'], 3.)['loaded']), L['squeeze_mm'], ' N on the little pad'),
               never_opens=(way | dict(open=way['loaded']), 1.5, 'after opening'),
               never_presses=(way | dict(loaded=way['open']), 1.5, 'did not stay pressed'),
               ring_finger_in_the_way=({k: v | ({} if k == 'rest' else dict(ring_spread=side)) for k, v in way.items()}, 1.5, 'other contact'))
    out = {}
    for name, (w, squeeze, expect) in bad.items():
        s = summary(b, run(b, w, L['cycles']))
        why = judge(s, L, squeeze)
        out[name] = dict(refused=bool(why), for_the_right_reason=any(expect in x for x in why), reasons=why[:6],
                         peak_N=round(max(c['peak_total_N'] for c in s['cycles']), 3))
    return out


def compare(b: C.Bench, L: dict) -> list[dict]:
    """Short tap controls at the one R120 L8 endpoint. A clean solver run is not enough."""
    q, rows = C.poses(), []
    for mm in C.SQUEEZES_MM:
        r = b.tap(q['seat'], mm)
        over = [x for x, bad in ((f"squeeze past {L['squeeze_mm']} mm", mm > L['squeeze_mm']), (f"force past {L['force_N']} N", r['peak_intended_fn_N'] > L['force_N']),
                                 ('too near the pad edge', not r['loaded'] or r['from_skirt_edge_mm'] < L['from_skirt_edge_mm'])) if bad]
        rows.append(dict(seat='R120 L8 little seat', solver_clean=C.held(r), within_recipe_limits=not over and C.held(r), outside=over, **r))
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k in ('working', 'plate', 'out'):
        ap.add_argument(f'--{k}', type=Path, required=True)
    a = ap.parse_args(argv)
    try:
        r = load()
        ident = identify(r, a.working, a.plate)
        a.out.mkdir(parents=True, exist_ok=False)
        L, way, b = r['limits'], r['waypoints_deg'], C.Bench(a.working / 'manifest.json')
        fresh = plan(b, way['seat'], r['nominal_squeeze_mm'])
        if any(abs(fresh[k][j] - way[k][j]) > 1e-3 for k in fresh for j in P.JOINTS):
            raise Refused('press and open commands do not follow from the pad meshes')
    except (OSError, ValueError, KeyError) as e:
        print(f'REFUSED: {e}')
        return 2
    raw = run(b, way)
    s = summary(b, raw)
    k, stray = line(raw, L['between_samples_deg'])
    show = [i for i in range(int((raw['cycle'] == 0).sum())) if i % 33 == 0]
    idle = float(b.T._pad_gap_exact(b.rig, way['seat'], 'little_dip', b.bvh[C.CUP], b.bvh[C.PAD]))
    errors = {}
    for deg in (.5, 1.):
        for j in ('little_spread', 'little_mcp', 'little_pip', 'little_dip', 'thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip'):
            for sign in (-1, 1):
                e = summary(b, run(b, way, 1, {j: sign * deg}))
                why = judge(e | dict(planned=1), L | dict(cycles=1), r['nominal_squeeze_mm'])
                errors[f'{j} {sign * deg:+.1f} deg'] = dict(accepted=not why, reasons=why, peak_N=round(max(c['peak_total_N'] for c in e['cycles']), 3))
    near = clear(a.working, a.plate, way, raw['q'][k][:, [raw['names'].index(j) for j in P.JOINTS]], idle, r['nominal_squeeze_mm'])
    bad = controls(b, way, L)
    why = judge(s, L, r['nominal_squeeze_mm']) + clear_reasons(near, L)
    why += [f'control {n} was not refused as it should be' for n, c in bad.items() if not (c['refused'] and c['for_the_right_reason'])]
    if not stray <= L['between_samples_deg']:
        why.append('checked legs miss part of the motion')
    result = dict(recipe=r['name'], accepted=not why, reasons=why, meaning=r['meaning'], identity=ident, limits=L, nominal=s, clearance=near,
                  off_the_checked_legs_deg=round(stray, 4), joint_errors=errors, must_be_refused=bad)
    put = lambda f, x: (a.out / f).write_text(json.dumps(x, indent=1, default=float) + '\n')
    put('result.json', result)
    put('comparison.json', dict(limits=L, rows=compare(b, L)))
    if not why:                                                                     # no trajectory of a refused run
        put('trajectory.json', dict(recipe=r['name'], status=r['status'], meaning=r['meaning'], motor_approval=False, identity=ident, waypoints_deg=way,
                                    steps=[dict(name=n, to=g, seconds=t, pads_may_touch=p) for n, g, t, p in STEPS], joint_names=raw['names'],
                                    frames=[dict(t_s=round(float(raw['t'][i]), 3), step=STEPS[raw['step'][i]][0], q_deg=raw['q'][i].round(4).tolist(),
                                                 pad_N=round(float(raw['normal'][i]), 4)) for i in show]))
    print('ACCEPTED for offline planning' if not why else 'REFUSED', *why, sep='\n  ')
    return int(bool(why))


if __name__ == '__main__':
    sys.exit(main())
