"""Re-open the selected geometry, retained projects and unpowered hand. Never slice.

The two new projects can be checked once supplied. Without them, fit checks use
the eight exact slicer input STLs alongside the meshes extracted from the five
retained 3MF projects. Reference geometry is read only. All distances are mm.
"""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np
import trimesh

from . import build, compare_3mf as plates, target

build._ensure_paths(build.HAND20)
import cad as C
import check as Q
import export as E
import frames as K
import true_cuff_cad as TC
from qualification.passive_guide.source import check_inputs, named_solids
from slim import profile as P

EPS = .001  # cubic millimetres
OLD_CROSS = 'trial11-nowaste-plate4-thumb_PETG_L0.20.3mf'
OLD_TIPS = 'mock212-tips-full-x5_PETG_L0.16.3mf'
OLD_SHORT = 'mock212-tips-short-alt-x5_PETG_L0.16.3mf'
WITNESS = 'HAND20_R120_L8_NEUTRAL'
STEP_SHA = '0febdece51c3c6b12e24ea10410f43aae3e6113ed990a2c5782cf61840da1f55'
WITNESS_REPORT_SHA = 'cb149d90f0b69248b28f0eccf671198932305b12ac9a18df5e15adee588c6dea'
PAD_SHA = '1937739ee344f8e72c989a6ff03410dccaae9b67ee3eb6094a8c231afcec0046'
ROUND_OK_SHA = 'd459883dee7a8f7fd82655151aed9b6d3086a0cd737e59e3b924d80486f99f54'
THUMB = ('thumb_1_base', 'thumb_2_cross', 'thumb_3_proximal', 'passive_thumb_tip')
JOINTS = ('thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip')


def digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def dump(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + '\n')


def witness(ref, live, original_tip, selected_tip):
    report = ref / 'proof' / 'r120l8' / f'{WITNESS}_readback.json'
    pad = report.with_name('pad_witnesses.json')
    require(digest(report) == WITNESS_REPORT_SHA and digest(pad) == PAD_SHA, 'selected pad or STEP record changed')
    w = json.loads(report.read_text())
    sig = digest(ref / 'geometry' / f'{WITNESS}.step')
    require(sig == w['step_sha256'] == STEP_SHA and w['components'] == len(w['rows']) == 416
            and w['units'] == 'mm' and not any(w['pose_deg'].values()), 'wrong neutral witness')
    frames = P.frames()
    require(set(frames) == set(w['world_from_body']) and len(frames) == 21
            and set(w['driver_centers_mm']) == set(frames) - {'palm'}, 'incomplete witness')
    errors = {n: float(np.max(np.abs(v - w['world_from_body'][n]))) for n, v in frames.items()}
    centers = {n: float(np.linalg.norm(frames[n][:3, 3] - p)) for n, p in w['driver_centers_mm'].items()}
    require(max(errors.values()) < 1.e-7 and max(centers.values()) < 1.e-7, 'neutral registration drift')
    pads = json.loads(pad.read_text())
    samples = np.array([pads[d]['thumb_local_mm'] for d in K.FINGERS])
    tips = {}
    for name, shape in [('sculpted', selected_tip), ('withdrawn_capsule', original_tip)]:
        _, dist, _ = trimesh.proximity.closest_point(shape, samples)
        tips[name] = dict(axis_to_apex_mm=round(float(shape.bounds[1, 1]), 4),
                          overall_length_mm=round(float(shape.extents[1]), 4),
                          distance_mm=dict(zip(K.FINGERS, dist.round(6).tolist())),
                          mean_mm=float(dist.mean()), rms_mm=float(np.sqrt(np.mean(dist**2))))
    require(tips['sculpted']['rms_mm'] < tips['withdrawn_capsule']['rms_mm'] and
            abs(tips['sculpted']['axis_to_apex_mm'] - P.lengths('thumb')[2]) < .001, 'wrong tip')
    return dict(witness=WITNESS, step_sha256=sig, witness_readback_sha256=digest(report),
                components=w['components'], witness_profile_sha256=w['profile_sha256'],
                live=live['source'], frame_max_abs_error=errors, driver_center_error_mm=centers,
                pad_witnesses_sha256=digest(pad), thumb_tip_selection=tips,
                method='Unsigned distance from four powered pad witnesses in the IP frame to each rigid surface. '
                       'Same neutral frames and joint centres. No powered solids or compliance in the mock-up.')


def accessory_meshes():
    stand = C.piece('stand')
    meshes = {'stand': plates.centred(E.mesh(stand.shape).apply_transform(stand.down))}
    for n, (shape, down, _) in TC.print_parts().items():
        if 'coupon' in n:
            meshes[n] = plates.centred(E.mesh(shape).apply_transform(down))
    return meshes


def project_evidence(kit, expected, old, new):
    """Compare old projects independently and register actual retained objects."""
    expected = {**expected, **accessory_meshes()}
    inventory = {**plates.PLATE_PARTS, **plates.OPTIONAL, OLD_CROSS: plates.LINKS,
                 OLD_TIPS: tuple(f'{d}_4_tip' for d in K.DIGITS),
                 OLD_SHORT: tuple(f'{d}_4_short' for d in K.DIGITS)}
    plan = plates.checked_plan(kit)
    actual, records, discarded = {}, {}, {}
    for filename, required in inventory.items():
        replacement = filename in plan
        retired = filename in (OLD_CROSS, OLD_TIPS, OLD_SHORT)
        if replacement and not new:
            for name in required:
                actual[name] = expected[name]
            continue
        path = (new if replacement else old) / filename
        meshes = plates.read_plate(path)
        require(set(meshes) == set(required), f'{filename} part inventory')
        action = ('withdraw' if retired else 'replacement' if replacement else
                  'retain optional' if filename in plates.OPTIONAL else 'retain')
        rows = []
        for name in required:
            part = meshes[name]
            if not retired and filename not in plates.OPTIONAL:
                require(name not in actual, f'duplicate part {name}')
                actual[name] = plates.centred(part)
            if retired:
                discarded[name] = plates.centred(part)
            if filename == OLD_SHORT:
                rows.append(dict(name=name, status='alternate length excluded', size_mm=part.extents.round(5).tolist()))
                continue
            current = f"passive_{name.split('_')[0]}_tip" if filename == OLD_TIPS else name
            row = plates.measure(current, expected[current], part, allow_lettering=not replacement)
            if replacement:
                delta = plates.placement_error(part, plan[filename][name])
                row['placement_error_mm'] = round(float(delta), 6)
                require(delta < .001, f'{name} placement changed')
            must_match = not (retired and name in ('thumb_2_cross', 'thumb_4_tip'))
            require(row['match_ok'] == must_match, f'{name} unexpected comparison in {filename}: {row}')
            rows.append(dict(project_object=name, **row))
        records[filename] = dict(sha256=digest(path), action=action, parts=rows)
    require(len(actual) == 24, 'expected one hand and one gauge')
    # Only an old mesh registering to the real capsule is valid for the contact comparison.
    old_print = trimesh.load(old / 'stl' / 'thumb_4_tip.stl')
    capsule = plates.measure('thumb_4_tip', old_print, discarded['thumb_4_tip'])
    require(capsule['match_ok'], 'withdrawn capsule does not match the original printed part')
    # The old T4 was dorsal-down with Y along the digit. Its datum planes
    # were the same IP reach and dorsal inradius. Verify with its own bore.
    tf = np.array(C.DORSAL_DOWN, copy=True)
    tf[:3, 3] = [0, old_print.bounds[1, 1] - P.lengths('thumb')[2], C.RI]
    old_local = discarded['thumb_4_tip'].apply_transform(np.linalg.inv(tf))
    bore = np.linalg.norm(old_local.vertices[:, 1:], axis=1)
    require(np.count_nonzero(abs(bore - C.FIT['hole'] / 2) < .0001) >= 24, 'T4 bore registration')
    capsule['stl_sha256'] = digest(old / 'stl' / 'thumb_4_tip.stl')
    return actual, old_local, dict(
        schema='hand20.passive_kit.transfer.v1', units='mm',
        basis='5 retained projects + ' + ('2 replacement projects' if new else '8 replacement STL inputs'),
        comparison='No axis rotations or best fit. Centre XY. Boolean symmetric difference, excluding the '
                   'reported shallow label boxes only on reused items. Quantization allowance = surface area '
                   'times 0.0001 mm. Shape transfer does not assert identical engraving or identical bytes.',
        projects=records, withdrawn_capsule_identity=capsule)


def unprint(kit, manifest):
    printed = {}
    for r in manifest['parts']:
        f = kit / r['stl']
        require(digest(f) == r['stl_sha256'], f'{f.name} changed')
        m = trimesh.load(f, force='mesh')
        require(m.is_volume and m.body_count == 1 and abs(m.bounds[0, 2]) < .0001, f'{f.name} bad mesh')
        printed[r['name']] = m
    return printed


def local_meshes(printed, manifest):
    return {r['name']: (r['slim_link'], printed[r['name']].copy().apply_transform(np.linalg.inv(r['print_from_local'])))
            for r in manifest['parts'] if r['role'] == 'hand_23'}


def hardware(kit, manifest):
    """Recover real STEP fasteners in their holding links. Captured nuts follow the base tabs."""
    hw = manifest['assemblies']['assembly_with_hardware_step']
    path = kit / hw['file']
    require(digest(path) == hw['sha256'], 'assembly STEP changed')
    solids = named_solids(path)
    require(len(solids) == 82 and set(solids) == set(hw['fastener_tags']) |
            {r['name'] for r in manifest['parts'] if r['role'] == 'hand_23'}, 'named STEP inventory')
    inv = {k: np.linalg.inv(t) for k, t in P.frames().items()}
    out = {}
    for s in C.screws():
        if s.name.startswith('stand'):
            continue
        tags = {s.name: s.link, s.name.replace('screw', 'nut'): s.nut_link or s.link}
        if s.washer:
            tags[s.name.replace('screw', 'head_washer')] = s.link
        for n, link in tags.items():
            m = E.mesh(solids[n]).apply_transform(inv[link])
            require(m.is_volume and m.body_count == 1, f'{n} hardware not closed')
            out[n] = (link, m)
    require(len(out) == 59, 'fastener inventory')
    return out


def solids(local):
    return {n: (link, Q.solid(m.vertices, m.faces)) for n, (link, m) in local.items()}


def collisions(world, pairs=None):
    """Include overlap within the same link, e.g. both wrist halves vs palm."""
    if pairs is None:
        pairs = itertools.combinations(world, 2)
    out = {}
    for a, b in pairs:
        volume = Q.overlap(world[a][1], world[b][1])
        if volume > EPS:
            out[f'{a} x {b}'] = round(float(volume), 6)
    return out


def neutral(parts):
    w = Q.world({}, parts)
    hits = collisions(w)
    require(len(w) == 82 and not hits, f'neutral check: {hits}')
    gap = {b: float(w['thumb_2_cross'][1].min_gap(w[b][1], 80.)) for b in ('palm', *THUMB) if b != THUMB[1]}
    return dict(solids=len(w), checked_pairs=len(w) * (len(w) - 1) // 2,
                interference_mm3=hits, t2_clearance_mm=gap)


def held_axes():
    """Check screw lines relative to the actual tilted and rolled pivots."""
    frames = P.frames()
    result = {}
    for s in C.screws():
        if not s.joint:
            continue
        T = frames[s.link] @ s.T
        j = K.JOINTS[s.joint]
        axis = frames[s.joint][:3, :3] @ j['axis']
        e = float(np.linalg.norm(np.cross(axis, T[:3, 2])))
        offset = float(np.linalg.norm(np.cross(axis, T[:3, 3] - frames[s.joint][:3, 3])))
        require(e < 1.e-8 and offset < 1.e-8, f'{s.name} axis')
        result[s.name] = dict(axis_sine=e, line_error_mm=offset,
                              screw_head_to_tip=T[:3, 2].round(9).tolist(),
                              thread_past_nut_mm=round(s.length - s.washer - s.nut - 4, 4))
    return result


def pairs_across(w, moving):
    """Vectorized box cull. Report all cross-boundary candidate pairs."""
    x, y = [n for n in w if n in moving], [n for n in w if n not in moving]
    boxes = lambda names: np.array([w[n][1].bounding_box() for n in names]).reshape(-1, 2, 3)
    a, b = boxes(x)[:, None], boxes(y)[None, :]
    both = ((a[:, :, 0] <= b[:, :, 1]) & (a[:, :, 1] >= b[:, :, 0])).all(axis=2)
    return [(x[i], y[j]) for i, j in zip(*np.where(both))]


def sweep(parts, joint):
    """Step one joint at a time, including the actual washers, nuts and screw shanks."""
    idx = JOINTS.index(joint)
    a, b = ('palm', *THUMB)[idx:idx+2]
    lo, hi = K.JOINTS[joint]['limits']
    moving = {n for n, (link, _) in parts.items() if link in JOINTS[idx:]}
    w = Q.world({}, parts)
    moving_parts = {n: parts[n] for n in moving}
    internal, outside = {}, {}
    for angle in range(lo, hi + 1):
        w.update(Q.world({joint: angle}, moving_parts))
        for pair, value in collisions(w, pairs_across(w, moving)).items():
            group = internal if all(n == 'palm' or 'thumb' in n for n in pair.split(' x ')) else outside
            group.setdefault(str(angle), {})[pair] = value
    past = {}
    for q in [lo - 3, hi + 3]:
        ends = Q.world({joint: q}, {a: parts[a], b: parts[b]})
        past[str(q)] = round(float(Q.overlap(ends[a][1], ends[b][1])), 6)
    require(not internal and min(past.values()) >= .5, f'{joint} thumb hardware or stop error {internal}, {past}')
    return dict(limits_deg=[lo, hi], step_deg=1, samples=hi - lo + 1,
                within_thumb_or_palm_mm3=internal, first_other_digit_hit_deg=min(map(int, outside), default=None),
                other_contact_mm3=outside, past_limits_3deg_overlap_mm3=past)


def grid(parts):
    """Straight MCP/IP. Check actual palm vs each moving link beyond T1, across opposition and CMC."""
    palm = parts['palm'][1]
    out = {}
    angles = lambda j: np.arange(K.JOINTS[j]['limits'][0], K.JOINTS[j]['limits'][1] + .01, 2.5)
    for name in THUMB[1:]:
        link, solid = parts[name]
        least, worst, count, hits = 1.e3, None, 0, []
        for o, c in itertools.product(angles('thumb_opposition'), angles('thumb_cmc')):
            pose = {'thumb_opposition': float(o), 'thumb_cmc': float(c)}
            count += 1
            m = Q.moved(solid, P.frames(pose)[link])
            if Q.boxgap(m, palm) > least:
                continue
            g = float(m.min_gap(palm, least + .001))
            if g < least:
                least, worst = g, pose
            if g < .001 and Q.overlap(m, palm) > EPS:
                hits.append(pose)
        require(not hits and least > 0, f'{name} palm grid collision')
        out[name] = dict(samples=count, step_deg=2.5, minimum_mm=least, at_deg=worst, collisions=hits)
    return out


def approach(parts):
    """Slide each chain, including captive nut and three hinge stacks, onto its own seat."""
    out = {}
    full = Q.world({}, parts)
    for digit in K.DIGITS:
        pivot = 'thumb_opposition' if digit == 'thumb' else f'{digit}_spread'
        axis = P.frames()[pivot][:3, 2]
        world = {n: p for n, p in full.items() if n != pivot + '_screw'}
        mine = [n for n in world if n.startswith(digit + '_') or n == f'passive_{digit}_tip']
        require(len(mine) == 14, f'{digit} insertion inventory')
        bad = {}
        travel = np.r_[np.arange(0, 4, .25), np.arange(4, 40)]
        for d in travel:
            for n in mine:
                world[n] = full[n][0], full[n][1].translate(tuple(-axis * d))
            overlaps = collisions(world, pairs_across(world, mine))
            if overlaps:
                bad[str(d)] = overlaps
        require(not bad, f'{digit} insertion {bad}')
        out[digit] = dict(from_mm=39, to_mm=0, samples=len(travel), moving_parts=len(mine),
                          toward_seat=axis.round(9).tolist(), others_mounted=True, interference_mm3=bad)
    return out


def fastener_paths(parts):
    """Check access along the head/washer axis and through the nut pocket.

    For bench hinges, test against the complete straight digit including the
    other flexion hardware. Fit each opposed base nut off the palm before docking.
    """
    full = Q.world({}, parts)
    frames = P.frames()
    out = {}
    for s in C.screws():
        if s.joint not in JOINTS:
            continue
        T = frames[s.link] @ s.T
        bench = s.joint != 'thumb_opposition'
        own = {s.name, s.name.replace('screw', 'nut'), s.name.replace('screw', 'head_washer')}
        obstacles = {n: v for n, v in full.items() if n not in own and
                     (not bench or ('thumb' in n and n != 'thumb_opposition_screw'))}
        key = Q.pierce(-60, 0, 3. if bench else 2.75, T)
        drop_mesh = E.mesh(C.hexagon(5.5, s.nut, s.nut + 24.))
        drop = Q.moved(Q.solid(drop_mesh.vertices, drop_mesh.faces), T)
        blocked = [n for n, (_, m) in obstacles.items() if Q.overlap(m, key) > EPS]
        nuts = [n for n, (_, m) in obstacles.items() if 'thumb' in n and Q.overlap(m, drop) > EPS]

        def bearing(z):
            zone = Q.pierce(z, z + .3, 2.7, T) - Q.pierce(z - 1, z + 1, C.FIT['hole'] / 2 + .05, T)
            return round(sum(Q.overlap(full[n][1], zone) for n in ('palm', *THUMB)) / zone.volume(), 5)
        h, k = bearing(0), bearing(s.nut - .3)
        require(not blocked and not nuts and min(h, k) > .95, f'{s.name} access {blocked} {nuts} bearing {h} {k}')
        out[s.joint] = dict(head_or_washer_entry_blocked=blocked, nut_entry_blocked=nuts,
                            head_bearing_fraction=h, nut_bearing_fraction=k, head_on_bench=bench)
    return out


def pose_tests(parts, round_ok):
    out = {}
    for name, angles in P.POSES.items():
        w = Q.world(angles, parts)
        out[name] = dict(interference_mm3=collisions(w))
        if name == 'pinch' or name.startswith('pinch_'):
            d = 'index' if name == 'pinch' else name.partition('_')[2]
            gap = w[f'passive_{d}_tip'][1].min_gap(w[THUMB[-1]][1], 100.)
            out[name]['rigid_tip_gap_mm'] = float(gap)
    other = None
    if round_ok:
        require(digest(round_ok) == ROUND_OK_SHA, 'viewer register changed')
        q = json.loads(round_ok.read_text())['joint_degrees']
        require(set(q) == set(P.frames()) - {'palm'}, 'wrong Round OK register')
        P.pose(q)
        other = dict(source_sha256=digest(round_ok), use='viewer inspection only',
                     interference_mm3=collisions(Q.world(q, parts)))
    require(len(out) == 12 and not any(v['interference_mm3'] for v in out.values()), 'named endpoint clash')
    require(out['pinch_index'] == out['pinch'] and P.POSES['pinch_index'] == P.POSES['pinch'], 'pinch alias changed')
    return dict(named=out, round_ok=other)


def manual_routes(parts):
    """Two-stage positioning samples for passive parts, including the 59 fasteners.

    Every same-link transform stays fixed after the 3,321 neutral pair check.
    Recheck all inter-link pairs that can change within each moving stage.
    """
    def route(goal, thumb_first):
        stats = []
        first, second = [{j: v for j, v in goal.items() if (j in JOINTS) == thumb} for thumb in
                         (thumb_first, not thumb_first)]
        done = {}
        for stage, step in enumerate((first, second)):
            stage_is_thumb = thumb_first == (stage == 0)
            active = {n for n, (link, _) in parts.items() if link != 'palm' and (link in JOINTS) == stage_is_thumb}
            changing = np.array([(i, j) for (i, a), (j, b) in itertools.combinations(enumerate(parts), 2)
                                 if parts[a][0] != parts[b][0] and (a in active or b in active)])
            i, j = changing.T
            names = list(parts)
            # The previous endpoint is the start of this stage, including neutral.
            for percent in range(5, 101, 5):
                q = {**done, **{j: v * percent / 100. for j, v in step.items()}}
                w = Q.world(q, parts)
                boxes = np.asarray([m.bounding_box() for _, m in w.values()]).reshape(-1, 2, 3)
                overlap = (np.maximum(boxes[i, 0], boxes[j, 0]) <= np.minimum(boxes[i, 1], boxes[j, 1])).all(1)
                hit = collisions(w, ((names[a], names[b]) for a, b in changing[overlap]))
                if hit:
                    return dict(clear=False, first_contact_stage='thumb' if stage_is_thumb else 'fingers',
                                stage_percent=percent, overlap_mm3=hit)
            done.update(step)
            stats.append(len(changing))
        return dict(clear=True, moving_pairs_by_stage=stats)

    result = {}
    for name, goal in P.POSES.items():
        if name in ('neutral', 'pinch'):
            continue
        first = route(goal, True)
        print(name, 'passive thumb first', first)
        require(first['clear'], f'{name} thumb-first staging contact {first}')
        result[name] = dict(thumb_first=first)
        if name in ('fist', 'pinch_index'):
            result[name]['fingers_first_control'] = route(goal, False)
    return dict(use='Unpowered hand posing only. Stop at first touch. Never use for motor control.',
                solids=len(parts), start='neutral', alias=dict(pinch='pinch_index'),
                stage_step_percent=5, samples_per_clear_route_including_neutral=41, routes=result)


def mesh_layers(stls):
    results = {}
    for name in (*plates.LINKS, *plates.FULL):
        thickness = .16 if name in plates.FULL else .2
        _, report = Q.print_mesh_check(name, stls[name], layer=thickness, first_layer=.20)
        require(not report['islands'] and report['bed_area_mm2'] >= 40., f'{name} print support error {report}')
        results[name] = dict(layer_mm=thickness, first_layer_mm=.2, **report)
    return results


def run(kit, old, ref, out, new=None, round_ok=None):
    out.mkdir(exist_ok=True, parents=True)
    m = check_inputs(kit)
    with build._use_live_mockup_frames(build.HAND20, K) as live:
        require(m['target']['geometry_sha256'] == target.registration(live, K)['geometry_sha256']
                and m['profile_sha256'] == live['source']['sha256']
                and m['skeleton_sha256'] == live['source']['skeleton_sha256'], 'rebuild from the active R120 L8 profile')
        printed = unprint(kit, m)
        bodies, capsule, evidence = project_evidence(kit, printed, old, new)
        mixed = local_meshes(bodies, m)
        dump(out / 'transfer.json', evidence)
        registration = witness(ref, live, capsule, mixed[THUMB[-1]][1])
        registration['screw_axes'] = held_axes()
        dump(out / 'registration.json', registration)
        print('Registered 21 frames, 20 centres and screw axes. Reopened project inventories.')
        hw = hardware(kit, m)
        parts = solids({**mixed, **hw})
        fit = dict(schema='hand20.passive_kit.verify.v1', basis=evidence['basis'],
                   manifest_sha256=digest(kit / 'manifest.json'), interference_threshold_mm3=EPS,
                   all_new_stls=neutral(solids({**local_meshes(printed, m), **hw})),
                   retained_projects=neutral(parts), fastener_access=fastener_paths(parts),
                   insertions=approach(parts), poses=pose_tests(parts, round_ok))
        print('Checked all neutral pairs, insertion and tool access. Named endpoints:', fit['poses'])
        fit['manual_approaches'] = manual_routes(parts)
        fit['single_thumb_joints'] = {j: sweep(parts, j) for j in JOINTS}
        print('Hinge and stop checks complete.')
        fit['palm_grid'] = grid(parts)
        print('Palm grid:', fit['palm_grid'])
        fit['print_mesh_screen'] = mesh_layers(printed)
        dump(out / 'fit.json', fit)
        print('Layer screens complete.')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--kit', type=Path, required=True)
    cli.add_argument('--old', type=Path, required=True, help='Previous passive project directory, including withdrawn files')
    cli.add_argument('--reference', type=Path, required=True, help='Selected witness root with geometry and proof subfolders')
    cli.add_argument('--out', type=Path, required=True)
    cli.add_argument('--replacements', type=Path, help='Reviewed Plate 4 and full x5 3MF directory')
    cli.add_argument('--round-ok', type=Path, help='Optional viewer-only register')
    a = cli.parse_args()
    run(a.kit, a.old, a.reference, a.out, a.replacements, a.round_ok)
